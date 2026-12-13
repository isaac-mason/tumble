#include "tumble/physics/contacts.h"

#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/islands.h"
#include "tumble/util/mem.h"

TUMBLE_NAMESPACE_BEGIN

namespace contacts {

/** a queued removal: [body_id_a, body_id_b, sub_shape_id_a, sub_shape_id_b, began] */
static constexpr uint32_t PENDING_REMOVED_STRIDE = 5;

Contacts create() {
    Contacts contacts = {};
    contacts.frame_stamp = 0;
    return contacts;
}

static void push_removed_event(collections::Array<ContactEndEvent> &ends, WorldEvents &events, BodyId body_id_a, BodyId body_id_b,
                               SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b, bool began) {
    if (began) ends.push({body_id_a, body_id_b, sub_shape_id_a, sub_shape_id_b});
    ContactListener *listener = events.listener;
    if (listener == nullptr || listener->on_contact_removed == nullptr) return;
    listener->on_contact_removed(*listener, {body_id_a, body_id_b, sub_shape_id_a, sub_shape_id_b});
}

static void queue_removed_event(Contacts &contacts, const Contacts::Contact &contact, const Manifold &manifold) {
    contacts.pending_contact_removed.reserve(contacts.pending_contact_removed.length + PENDING_REMOVED_STRIDE);
    collections::Array<uint32_t> &pending = contacts.pending_contact_removed;
    pending.push(contact.body_id_a);
    pending.push(contact.body_id_b);
    pending.push(manifold.sub_shape_id_a);
    pending.push(manifold.sub_shape_id_b);
    pending.push(manifold.began ? 1u : 0u);
}

void begin_step(Contacts &contacts) {
    if (++contacts.frame_stamp != 0) return;
    contacts.frame_stamp = 1;
    for (uint32_t i = 0; i < contacts.contacts.length; i++) {
        Contacts::Contact &contact = contacts.contacts[i];
        if (contact.body_index[0] == INVALID_CONTACT_KEY) continue;
        contact.collided_frame = 0;
        Manifold *records = manifolds_of(contacts, contact);
        for (uint32_t j = 0; j < contact.manifold_count; j++) records[j].last_processed_frame = 0;
    }
}

void flush_pending_contact_removed(Contacts &contacts, WorldEvents &events) {
    collections::Array<uint32_t> &pending = contacts.pending_contact_removed;
    if (pending.length == 0) return;

    for (uint32_t i = 0; i < pending.length; i += PENDING_REMOVED_STRIDE) {
        push_removed_event(events.contact_ends, events, pending[i], pending[i + 1], pending[i + 2], pending[i + 3], pending[i + 4] != 0);
    }
    pending.length = 0;
}

/** the edge an edge key names: its contact's links on its side */
static Contacts::Edge &edge_of(Contacts &contacts, int32_t key) { return contacts.contacts[(uint32_t)edge_contact(key)].edges[edge_side(key)]; }

/** link a contact's edge at the head of the body's intrusive pair list */
static void link_edge(Contacts &contacts, int32_t contact_index, int32_t side, RigidBody &body) {
    Contacts::Edge &edge = contacts.contacts[(uint32_t)contact_index].edges[side];
    edge.prev = INVALID_CONTACT_KEY;
    edge.next = body.head_pair_key;

    if (body.head_pair_key != INVALID_CONTACT_KEY) {
        edge_of(contacts, body.head_pair_key).prev = edge_key(contact_index, side);
    }

    body.head_pair_key = edge_key(contact_index, side);
    body.pair_count++;
}

/** unlink a contact's edge from its body's pair list, updating neighbours and the body's head */
static void unlink_edge(Contacts &contacts, Bodies &bodies, int32_t contact_index, int32_t side) {
    Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];
    Contacts::Edge &edge = contact.edges[side];
    const int32_t prev_key = edge.prev;
    const int32_t next_key = edge.next;

    RigidBody &body = *bodies.pool[(uint32_t)contact.body_index[side]];
    body.pair_count--;
    if (prev_key == INVALID_CONTACT_KEY) {
        body.head_pair_key = next_key;
    } else {
        edge_of(contacts, prev_key).next = next_key;
    }

    if (next_key != INVALID_CONTACT_KEY) {
        edge_of(contacts, next_key).prev = prev_key;
    }

    edge.prev = INVALID_CONTACT_KEY;
    edge.next = INVALID_CONTACT_KEY;
}

struct AllocatorLock {
    uint32_t &word;

    explicit AllocatorLock(uint32_t &word) : word(word) {
        while (__atomic_exchange_n(&word, 1u, __ATOMIC_ACQUIRE) != 0) {
            while (__atomic_load_n(&word, __ATOMIC_RELAXED) != 0) {
            }
        }
    }
    ~AllocatorLock() { __atomic_store_n(&word, 0u, __ATOMIC_RELEASE); }
    AllocatorLock(const AllocatorLock &) = delete;
    AllocatorLock &operator=(const AllocatorLock &) = delete;
};

static uint32_t manifold_chunk_shift(uint32_t manifold_class) {
    return manifold_class > MANIFOLD_CHUNK_SHIFT ? manifold_class : MANIFOLD_CHUNK_SHIFT;
}

static uint32_t acquire_block(Contacts &contacts, uint32_t manifold_class) {
    const AllocatorLock lock(contacts.allocator_lock);
    collections::Array<uint32_t> &free_blocks = contacts.free_manifold_blocks[manifold_class];
    if (free_blocks.length > 0) {
        const uint32_t block = free_blocks[free_blocks.length - 1];
        free_blocks.length--;
        return block;
    }
    collections::Chunks<Manifold> &records = contacts.manifold_blocks[manifold_class];
    if (records.chunk_shift == 0) records.configure(manifold_chunk_shift(manifold_class));
    const uint32_t block = contacts.manifold_block_count[manifold_class]++;
    records.reach(((size_t)(block + 1) << manifold_class) - 1);
    free_blocks.reserve(block + 1);
    return block;
}

static void release_block(Contacts &contacts, uint32_t manifold_class, uint32_t block) {
    const AllocatorLock lock(contacts.allocator_lock);
    contacts.free_manifold_blocks[manifold_class].push(block);
}

static PairEvent make_pair_event(const RigidBody &more_active, const RigidBody &less_active, int32_t contact_index) {
    const bool swap = more_active.motion_type > less_active.motion_type ||
                      (more_active.motion_type == less_active.motion_type && less_active.id < more_active.id);
    const RigidBody &a = swap ? less_active : more_active;
    const RigidBody &b = swap ? more_active : less_active;
    return {a.index, b.index, a.id, b.id, a.user_data, b.user_data, contact_index};
}

bool rejects_cast_pair(const Contacts &contacts, ContactListener &listener, const RigidBody &a, const RigidBody &b) {
    const int32_t index = find_contact(contacts, a, b);
    if (index != INVALID_CONTACT_KEY) {
        const Contacts::Contact &contact = contacts.contacts[(uint32_t)index];
        if (contact.collided_frame == contacts.frame_stamp) return contact.pair_rejected;
    }
    return !listener.on_body_pair_validate(listener, make_pair_event(a, b, INVALID_CONTACT_KEY));
}

bool rejects_pair(Contacts &contacts, const WorldEvents &events, const RigidBody &body_a, const RigidBody &body_b, int32_t contact_index) {
    Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];
    if (contact.collided_frame != contacts.frame_stamp) {
        contact.collided_frame = contacts.frame_stamp;
        ContactListener *listener = events.listener;
        contact.pair_rejected = listener && listener->on_body_pair_validate &&
                                !listener->on_body_pair_validate(*listener, make_pair_event(body_a, body_b, contact_index));
    }
    return contact.pair_rejected;
}

int32_t create_contact(Contacts &contacts, RigidBody &body_a_in, RigidBody &body_b_in) {
    RigidBody &body_a = body_a_in.id <= body_b_in.id ? body_a_in : body_b_in;
    RigidBody &body_b = &body_a == &body_a_in ? body_b_in : body_a_in;

    int32_t index;
    if (contacts.free_indices.length > 0) {
        index = contacts.free_indices[contacts.free_indices.length - 1];
        contacts.free_indices.length--;
    } else {
        index = (int32_t)contacts.contacts.length;
        contacts.contacts.reserve(contacts.contacts.length + 1);
        contacts.free_indices.reserve(contacts.contacts.capacity);
        contacts.contacts.push({});
        contacts.row_ranges.push({});
        contacts.contact_bodies.reserve(contacts.contacts.capacity);
        contacts.contact_bodies.push(FREE_CONTACT_BODIES);
        if ((index & 31) == 0) contacts.awake_contacts.push(0);
        contacts.contact_has_manifolds.reserve(contacts.contacts.capacity);
        contacts.contact_has_manifolds.push(0);
        contacts.contact_islands.reserve(contacts.contacts.capacity);
        contacts.contact_islands.push({});
    }
    Contacts::Contact &contact = contacts.contacts[(uint32_t)index];
    contact = {};
    contact.body_index[0] = (int32_t)body_a.index;
    contact.body_index[1] = (int32_t)body_b.index;
    contact.body_id_a = body_a.id;
    contact.body_id_b = body_b.id;
    contact.colour = NO_COLOUR;
    contact.leaf_cache_index = -1;
    contact.manifold_class = 0;
    contact.manifold_block = acquire_block(contacts, 0);

    link_edge(contacts, index, 0, body_a);
    link_edge(contacts, index, 1, body_b);
    contacts.pair_contacts.set(pair_key(body_a.index, body_b.index), index);
    contacts.contact_bodies[(uint32_t)index] = (uint64_t)body_a.index | ((uint64_t)body_b.index << 32);
    contacts.contact_has_manifolds[(uint32_t)index] = 0;
    contacts.contact_islands[(uint32_t)index] = {};
    contacts.awake_contacts[(uint32_t)index / 32] |= 1u << (index & 31);
    contacts.contact_count++;
    return index;
}

int32_t find_contact(const Contacts &contacts, const RigidBody &body_a, const RigidBody &body_b) {
    return find_contact(contacts, body_a.index, body_b.index);
}

void destroy_contact(Contacts &contacts, Bodies &bodies, Islands &islands, int32_t contact_index, WorldEvents &events, bool queue_events) {
    Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];
    islands::unlink_contact(islands, contacts, contact_index);
    clear_manifolds(events.contact_ends, contacts, contact, events, queue_events);

    unlink_edge(contacts, bodies, contact_index, 0);
    unlink_edge(contacts, bodies, contact_index, 1);

    release_block(contacts, contact.manifold_class, contact.manifold_block);
    if (contact.leaf_cache_index != -1) {
        contacts.leaf_caches[(uint32_t)contact.leaf_cache_index].valid = false;
        contacts.free_leaf_caches.push(contact.leaf_cache_index);
        contact.leaf_cache_index = -1;
    }
    contacts.pair_contacts.remove(pair_key((uint32_t)contact.body_index[0], (uint32_t)contact.body_index[1]));
    contact.body_index[0] = INVALID_CONTACT_KEY;
    contacts.contact_bodies[(uint32_t)contact_index] = FREE_CONTACT_BODIES;
    contacts.free_indices.push(contact_index);
    contacts.awake_contacts[(uint32_t)contact_index / 32] &= ~(1u << (contact_index & 31));
    contacts.contact_count--;
}

void remove_contact(Contacts &contacts, Bodies &bodies, Islands &islands, const RigidBody &body_a, const RigidBody &body_b, WorldEvents &events) {
    const int32_t index = find_contact(contacts, body_a, body_b);
    if (index != INVALID_CONTACT_KEY) destroy_contact(contacts, bodies, islands, index, events, true);
}

void purge_body_contacts(Contacts &contacts, Bodies &bodies, Islands &islands, RigidBody &body, WorldEvents &events) {
    int32_t key = body.head_pair_key;
    while (key != INVALID_CONTACT_KEY) {
        const int32_t index = edge_contact(key);
        const int32_t side = edge_side(key);

        // the next key before destroying: the unlink clears this contact's edges
        key = contacts.contacts[(uint32_t)index].edges[side].next;

        destroy_contact(contacts, bodies, islands, index, events, true);
    }
}

void clear_impulses(Manifold &manifold) {
    for (uint32_t i = 0; i < manifold.point_count; i++) manifold.points[i].normal_impulse = 0.0f;
    manifold.friction_impulse_1 = 0.0f;
    manifold.friction_impulse_2 = 0.0f;
    manifold.twist_impulse = 0.0f;
}

Manifold *find_manifold(Contacts &contacts, Contacts::Contact &contact, SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b) {
    Manifold *records = manifolds_of(contacts, contact);
    for (uint32_t i = 0; i < contact.manifold_count; i++) {
        if (records[i].sub_shape_id_a == sub_shape_id_a && records[i].sub_shape_id_b == sub_shape_id_b) return &records[i];
    }
    return nullptr;
}

Manifold *add_manifold(Contacts &contacts, Contacts::Contact &contact, SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b) {
    if (contact.manifold_count == ((uint32_t)1 << contact.manifold_class)) {
        const uint32_t manifold_class = contact.manifold_class + 1;
        TUMBLE_ASSERT(manifold_class < MANIFOLD_CLASS_COUNT);
        const uint32_t block = acquire_block(contacts, manifold_class);
        util::copy(manifolds_in_block(contacts, manifold_class, block), manifolds_of(contacts, contact),
                   contact.manifold_count * sizeof(Manifold));
        release_block(contacts, contact.manifold_class, contact.manifold_block);
        contact.manifold_class = manifold_class;
        contact.manifold_block = block;
    }
    contacts.contact_has_manifolds[(uint32_t)(&contact - contacts.contacts.data)] = 1;
    Manifold &manifold = manifolds_of(contacts, contact)[contact.manifold_count++];
    manifold = {};
    manifold.sub_shape_id_a = sub_shape_id_a;
    manifold.sub_shape_id_b = sub_shape_id_b;
    return &manifold;
}

void clear_manifolds(collections::Array<ContactEndEvent> &ends, Contacts &contacts, Contacts::Contact &contact, WorldEvents &events, bool queue_events) {
    const Manifold *records = manifolds_of(contacts, contact);
    for (uint32_t i = 0; i < contact.manifold_count; i++) {
        if (!records[i].accepted) continue;
        if (queue_events) {
            queue_removed_event(contacts, contact, records[i]);
        } else {
            push_removed_event(ends, events, contact.body_id_a, contact.body_id_b, records[i].sub_shape_id_a, records[i].sub_shape_id_b, records[i].began);
        }
    }
    contact.manifold_count = 0;
    contacts.contact_has_manifolds[(uint32_t)(&contact - contacts.contacts.data)] = 0;
}

void remove_stale_manifolds(collections::Array<ContactEndEvent> &ends, Contacts &contacts, Contacts::Contact &contact, WorldEvents &events) {
    Manifold *records = manifolds_of(contacts, contact);
    uint32_t kept = 0;
    for (uint32_t i = 0; i < contact.manifold_count; i++) {
        if (records[i].last_processed_frame != contacts.frame_stamp) {
            if (records[i].accepted) {
                push_removed_event(ends, events, contact.body_id_a, contact.body_id_b, records[i].sub_shape_id_a, records[i].sub_shape_id_b, records[i].began);
            }
            continue;
        }
        if (kept != i) records[kept] = records[i];
        kept++;
    }
    contact.manifold_count = kept;
    contacts.contact_has_manifolds[(uint32_t)(&contact - contacts.contacts.data)] = kept != 0;
}

/** cos(5 degrees) squared: a body's rotation dot past which it has turned 10 degrees */
constexpr float RECYCLE_MIN_TURN_DOT_SQ = 0.99240388f;

static void relative_pose(Vec3f &out_position, Quatf &out_rotation, const BodySim &sim_a, const BodySim &sim_b) {
    const Quatf inverse_a = quatf::conjugate(sim_a.quaternion);
    out_rotation = quatf::multiply(inverse_a, sim_b.quaternion);
    out_position = vec3f::transform_quat(vec3f::subtract(sim_b.position, sim_a.position), inverse_a);
}

bool can_recycle(const Contacts::PoseCache &cache, const Bodies &bodies, const RigidBody &body_a, const RigidBody &body_b,
                 float recycle_distance) {
    if (!cache.valid || recycle_distance <= 0.0f) return false;

    const BodySim &sim_a = bodies::sim(bodies, body_a);
    const BodySim &sim_b = bodies::sim(bodies, body_b);
    const float turn_a = quatf::dot(sim_a.quaternion, quatf::load(cache.rotation_a));
    const float turn_b = quatf::dot(sim_b.quaternion, quatf::load(cache.rotation_b));
    if (scalar::min(turn_a * turn_a, turn_b * turn_b) <= RECYCLE_MIN_TURN_DOT_SQ) return false;

    Vec3f position;
    Quatf rotation;
    relative_pose(position, rotation, sim_a, sim_b);
    const float distance_squared = vec3f::squared_distance(position, vec3f::load(cache.relative_position));
    if (distance_squared >= recycle_distance * recycle_distance) return false;

    const float slack = recycle_distance - scalar::sqrt(distance_squared);
    const Quatf turn = quatf::multiply(quatf::conjugate(quatf::load(cache.relative_rotation)), rotation);
    const Vec3f axis = vec3f::abs(quatf::xyz(turn));
    const Vec3f extent = vec3f::max(body_a.motion_type == MotionType::STATIC ? vec3f::zero() : sim_a.max_extent,
                                    body_b.motion_type == MotionType::STATIC ? vec3f::zero() : sim_b.max_extent);
    const Vec3f arc = vec3f::make(vec3f::y(axis) * vec3f::z(extent) + vec3f::z(axis) * vec3f::y(extent),
                                  vec3f::z(axis) * vec3f::x(extent) + vec3f::x(axis) * vec3f::z(extent),
                                  vec3f::x(axis) * vec3f::y(extent) + vec3f::y(axis) * vec3f::x(extent));
    return 4.0f * vec3f::squared_length(arc) < slack * slack;
}

void set_cache(Contacts &contacts, const Bodies &bodies, int32_t contact_index, const RigidBody &body_a, const RigidBody &body_b, bool touching) {
    Contacts::PoseCache &cache = contacts.contacts[(uint32_t)contact_index].pose_cache;
    cache.valid = true;
    cache.touching = touching;
    Vec3f position;
    Quatf rotation;
    const BodySim &sim_a = bodies::sim(bodies, body_a);
    const BodySim &sim_b = bodies::sim(bodies, body_b);
    relative_pose(position, rotation, sim_a, sim_b);
    vec3f::store(cache.relative_position, position);
    quatf::store(cache.relative_rotation, rotation);
    quatf::store(cache.rotation_a, sim_a.quaternion);
    quatf::store(cache.rotation_b, sim_b.quaternion);
}

ConvexPairCache &get_convex_cache(Contacts &contacts, int32_t contact_index, const RigidBody &body_a, const RigidBody &body_b) {
    Contacts::SimplexCache &cache = contacts.contacts[(uint32_t)contact_index].simplex_cache;
    if (cache.shape_a != body_a.shape || cache.shape_b != body_b.shape || cache.body_index_a != body_a.index) {
        cache.shape_a = body_a.shape;
        cache.shape_b = body_b.shape;
        cache.body_index_a = body_a.index;
        cache.convex = convex_manifold::create_pair_cache();
    }
    return cache.convex;
}

LeafCache &get_leaf_cache(Contacts &contacts, int32_t contact_index) {
    int32_t &index = contacts.contacts[(uint32_t)contact_index].leaf_cache_index;
    if (index == -1) {
        const AllocatorLock lock(contacts.allocator_lock);
        if (contacts.free_leaf_caches.length > 0) {
            index = contacts.free_leaf_caches[contacts.free_leaf_caches.length - 1];
            contacts.free_leaf_caches.pop();
        } else {
            if (contacts.leaf_caches.chunk_shift == 0) contacts.leaf_caches.configure(LEAF_CACHE_CHUNK_SHIFT);
            index = (int32_t)contacts.leaf_cache_count++;
            contacts.leaf_caches.reach((uint32_t)index);
        }
    }
    return contacts.leaf_caches[(uint32_t)index];
}

void reserve_for_pairs(Contacts &contacts, uint32_t pair_count) {
    if (pair_count == 0) return;
    for (uint32_t manifold_class = 1; manifold_class < MANIFOLD_CLASS_COUNT; manifold_class++) {
        collections::Chunks<Manifold> &records = contacts.manifold_blocks[manifold_class];
        if (records.chunk_shift == 0) records.configure(manifold_chunk_shift(manifold_class));
        const size_t blocks = (size_t)contacts.manifold_block_count[manifold_class] + pair_count;
        records.reserve_table((blocks << manifold_class) - 1);
    }
    if (contacts.leaf_caches.chunk_shift == 0) contacts.leaf_caches.configure(LEAF_CACHE_CHUNK_SHIFT);
    contacts.leaf_caches.reserve_table((size_t)contacts.leaf_cache_count + pair_count - 1);
}

void invalidate_body_cache(Contacts &contacts, const RigidBody &body) {
    int32_t key = body.head_pair_key;
    while (key != INVALID_CONTACT_KEY) {
        Contacts::Contact &contact = contacts.contacts[(uint32_t)edge_contact(key)];
        contact.pose_cache.valid = false;
        contact.simplex_cache.shape_a = nullptr;
        if (contact.leaf_cache_index != -1) contacts.leaf_caches[(uint32_t)contact.leaf_cache_index].valid = false;
        key = contact.edges[edge_side(key)].next;
    }
}

void invalidate_recycling(Contacts &contacts, const RigidBody &body) {
    int32_t key = body.head_pair_key;
    while (key != INVALID_CONTACT_KEY) {
        Contacts::Contact &contact = contacts.contacts[(uint32_t)edge_contact(key)];
        contact.pose_cache.valid = false;
        key = contact.edges[edge_side(key)].next;
    }
}

void invalidate_all_recycling(Contacts &contacts) {
    for (uint32_t i = 0; i < contacts.contacts.length; i++) contacts.contacts[i].pose_cache.valid = false;
}

}  // namespace contacts

TUMBLE_NAMESPACE_END
