#include "tumble/physics/pairs.h"

#include "tumble/math/aabox.h"
#include "tumble/math/scalar.h"
#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/filter.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace pairs {


Pairs create() {
    Pairs pairs = {};
    pairs.record_count = 0;
    return pairs;
}

void mark_moved(Pairs &pairs, RigidBody &body) {
    if (body.in_move_set) return;
    pairs.moved.push(body.index);
    body.in_move_set = true;
}

/** the edge an edge key names: its record's links on its side */
static Pairs::Edge &edge_of(Pairs &pairs, int32_t key) { return pairs.records[(uint32_t)get_pair_edge_record(key)].edges[get_pair_edge_side(key)]; }

// whether two bodies can ever collide given their motion types, sensor roles, and the kinematic-vs-non-dynamic opt-in
// (independent of position, layer and group). two non-dynamic bodies (static-static, static-kinematic without opt-in,
// ...) never can. shared by pair discovery (skip creating a dead record) and emission (skip reporting) so the two can't
// drift.
static bool bodies_can_collide(const RigidBody &a, const RigidBody &b) {
    return a.collide_kinematic_vs_non_dynamic || b.collide_kinematic_vs_non_dynamic || a.motion_type == MotionType::DYNAMIC ||
           b.motion_type == MotionType::DYNAMIC || (a.motion_type == MotionType::KINEMATIC && b.sensor) || (b.motion_type == MotionType::KINEMATIC && a.sensor);
}

/**
 * the emission predicate for the sweep: whether a persistent record emits an (active_body, other_body) narrowphase
 * pair this step. layers, groups, the shared bodies_can_collide gate, and the active_index dedup.
 */
static bool should_report_pair(const Layers &layers, const RigidBody &active_body, const RigidBody &other_body) {
    // self-collision + deduplication: report only when the active body's place in the awake set is before the other's.
    // sleeping and static bodies have INACTIVE_BODY_INDEX (the max value), so an active body always reports pairs with
    // them; two active bodies report exactly once. bodies are woken only after the pair loop, so the awake set is frozen
    // while querying.
    if (bodies::active_index(active_body) >= bodies::active_index(other_body)) return false;

    // motion type / sensor gate
    if (!bodies_can_collide(active_body, other_body)) return false;

    // object layer pair table
    if (!layers::object_layer_collides_with_object_layer(layers, active_body.object_layer, other_body.object_layer)) return false;

    // collision group / mask
    if (!filter::should_pair_collide(active_body.collision_groups, active_body.collision_mask, other_body.collision_groups,
                                     other_body.collision_mask)) {
        return false;
    }

    return true;
}

/** the sweep's keep test: body a's fat leaf grown by the speculative distance against body b's */
static bool fat_leaves_overlap(const Broadphase &broadphase, const RigidBody &body_a, const RigidBody &body_b,
                               float speculative_contact_distance) {
    const AABox fat_a = broadphase::read_fat_bounds(broadphase, body_a);
    const AABox fat_b = broadphase::read_fat_bounds(broadphase, body_b);
    // mirrors the discovery reach (fat + speculative distance vs fat) so a just-discovered pair always survives the
    // same-step sweep, whatever the relative sizes of the expansion margin and the speculative distance
    return aabox::intersects(aabox::expand_by_margin(fat_a, speculative_contact_distance), fat_b);
}

/** the emission's tight test: the more active body's box grown by the speculative distance against the other's */
static bool overlaps_for_narrowphase(const Bodies &bodies, const RigidBody &more_active, const RigidBody &less_active,
                                     float speculative_contact_distance) {
    return aabox::intersects(aabox::expand_by_margin(bodies::sim(bodies, more_active).aabb, speculative_contact_distance),
                             bodies::sim(bodies, less_active).aabb);
}

/** link a record's edge at the head of the body's intrusive pair list */
static void link_pair_edge(Pairs &pairs, int32_t record, int32_t side, RigidBody &body) {
    Pairs::Edge &edge = pairs.records[(uint32_t)record].edges[side];
    edge.prev = INVALID_PAIR_KEY;
    edge.next = body.head_pair_key;

    if (body.head_pair_key != INVALID_PAIR_KEY) {
        edge_of(pairs, body.head_pair_key).prev = pair_edge_key(record, side);
    }

    body.head_pair_key = pair_edge_key(record, side);
    body.pair_count++;
}

/** unlink a record's edge from its body's pair list, updating neighbours and the body's head */
static void unlink_pair_edge(Pairs &pairs, Bodies &bodies, int32_t record, int32_t side) {
    Pairs::Record &pair_record = pairs.records[(uint32_t)record];
    Pairs::Edge &edge = pair_record.edges[side];
    const int32_t prev_key = edge.prev;
    const int32_t next_key = edge.next;

    RigidBody &body = *bodies.pool[(uint32_t)pair_record.body_index[side]];
    body.pair_count--;
    if (prev_key == INVALID_PAIR_KEY) {
        // this edge was the head: update the body's head pointer
        body.head_pair_key = next_key;
    } else {
        edge_of(pairs, prev_key).next = next_key;
    }

    if (next_key != INVALID_PAIR_KEY) {
        edge_of(pairs, next_key).prev = prev_key;
    }

    edge.prev = INVALID_PAIR_KEY;
    edge.next = INVALID_PAIR_KEY;
}

/** room for `needed`, at least doubling when it has to grow */
template <typename T>
static void reserve_doubling(collections::Array<T> &vec, uint32_t needed) {
    if (needed <= vec.capacity) return;
    vec.reserve(needed > vec.capacity * 2 ? needed : vec.capacity * 2);
}

/** a new record slot at the end of every per-record array */
static void grow_record_slots(Pairs &pairs) {
    const uint32_t record_slots = pairs.records.length + 1;
    reserve_doubling(pairs.records, record_slots);
    reserve_doubling(pairs.pose_cache, record_slots);
    reserve_doubling(pairs.simplex_cache, record_slots);
    reserve_doubling(pairs.mesh_cache_index, record_slots);
    reserve_doubling(pairs.first_contact, record_slots);
    reserve_doubling(pairs.sweep_stamps, record_slots);
    pairs.records.push({{INVALID_PAIR_KEY, INVALID_PAIR_KEY}, {{INVALID_PAIR_KEY, INVALID_PAIR_KEY}, {INVALID_PAIR_KEY, INVALID_PAIR_KEY}}});
    pairs.pose_cache.push({});
    pairs.simplex_cache.push({});
    pairs.mesh_cache_index.push(-1);
    pairs.first_contact.push(contacts::INVALID_CONTACT_KEY);
    pairs.sweep_stamps.push(0);
}

int32_t add_pair_record(Pairs &pairs, RigidBody &body_a, RigidBody &body_b) {
    int32_t record;
    if (pairs.free_records.length > 0) {
        record = pairs.free_records[pairs.free_records.length - 1];
        pairs.free_records.length--;
    } else {
        record = (int32_t)pairs.records.length;
        grow_record_slots(pairs);
    }

    pairs.records[(uint32_t)record].body_index[0] = (int32_t)body_a.index;
    pairs.records[(uint32_t)record].body_index[1] = (int32_t)body_b.index;

    // link each edge at the head of its body's pair list
    link_pair_edge(pairs, record, 0, body_a);
    link_pair_edge(pairs, record, 1, body_b);

    // a fresh record has no last-narrowphase pose and no contacts yet
    pairs.pose_cache[(uint32_t)record].valid = false;
    pairs.simplex_cache[(uint32_t)record].shape_a = nullptr;
    pairs.first_contact[(uint32_t)record] = contacts::INVALID_CONTACT_KEY;
    pairs.sweep_stamps[(uint32_t)record] = 0;
    pairs.record_count++;

    return record;
}

/**
 * destroys the record: its contact chain first (so a live contact always has a live record listing it), then both
 * edges unlinked from their bodies' lists and the slot back on the freelist. record indices are stable. the chain's
 * removals are reported to `events` now, or queued for the next step's flush when `queue_events` is set (body removal).
 */
static void remove_pair_record_at(Pairs &pairs, Contacts &contacts, Bodies &bodies, int32_t record,
                                  WorldEvents &events, bool queue_events) {
    contacts::destroy_pair_chain(contacts, pairs, record, events, queue_events);

    unlink_pair_edge(pairs, bodies, record, 0);
    unlink_pair_edge(pairs, bodies, record, 1);

    // body_index[0] == INVALID_PAIR_KEY marks a free slot
    pairs.records[(uint32_t)record].body_index[0] = INVALID_PAIR_KEY;
    pairs.free_records.push(record);
    int32_t &mesh_cache = pairs.mesh_cache_index[(uint32_t)record];
    if (mesh_cache != -1) {
        pairs.mesh_caches[(uint32_t)mesh_cache].valid = false;
        pairs.free_mesh_caches.push(mesh_cache);
        mesh_cache = -1;
    }
    pairs.record_count--;
}

/** cos(5 degrees) squared: a body's rotation dot past which it has turned 10 degrees */
constexpr float RECYCLE_MIN_TURN_DOT_SQ = 0.99240388f;

static void relative_pose(Vec3f &out_position, Quatf &out_rotation, const BodySim &sim_a, const BodySim &sim_b) {
    const Quatf inverse_a = quatf::conjugate(sim_a.quaternion);
    out_rotation = quatf::multiply(inverse_a, sim_b.quaternion);
    out_position = vec3f::transform_quat(vec3f::subtract(sim_b.position, sim_a.position), inverse_a);
}

bool can_recycle(const Pairs::PoseCache &cache, const Bodies &bodies, const RigidBody &body_a, const RigidBody &body_b,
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

void set_cache(Pairs &pairs, const Bodies &bodies, int32_t record, const RigidBody &body_a, const RigidBody &body_b, bool touching) {
    Pairs::PoseCache &cache = pairs.pose_cache[(uint32_t)record];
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

ConvexPairCache &get_convex_cache(Pairs &pairs, int32_t record, const RigidBody &body_a, const RigidBody &body_b) {
    Pairs::SimplexCache &cache = pairs.simplex_cache[(uint32_t)record];
    if (cache.shape_a != body_a.shape || cache.shape_b != body_b.shape || cache.body_index_a != body_a.index) {
        cache.shape_a = body_a.shape;
        cache.shape_b = body_b.shape;
        cache.body_index_a = body_a.index;
        cache.convex = convex_manifold::create_pair_cache();
    }
    return cache.convex;
}

MeshContactCache &get_mesh_cache(Pairs &pairs, int32_t record) {
    int32_t &index = pairs.mesh_cache_index[(uint32_t)record];
    if (index == -1) {
        if (pairs.free_mesh_caches.length > 0) {
            index = pairs.free_mesh_caches[pairs.free_mesh_caches.length - 1];
            pairs.free_mesh_caches.pop();
        } else {
            index = (int32_t)pairs.mesh_caches.length;
            pairs.mesh_caches.push({});
        }
    }
    return pairs.mesh_caches[(uint32_t)index];
}

int32_t find_pair_record(const Pairs &pairs, const RigidBody &body_a, const RigidBody &body_b) {
    const bool walk_a = body_a.pair_count <= body_b.pair_count;
    const RigidBody &walked = walk_a ? body_a : body_b;
    const int32_t other_index = (int32_t)(walk_a ? body_b : body_a).index;
    int32_t edge_key = walked.head_pair_key;
    while (edge_key != INVALID_PAIR_KEY) {
        const int32_t record = get_pair_edge_record(edge_key);
        const int32_t side = get_pair_edge_side(edge_key);
        const Pairs::Record &pair_record = pairs.records[(uint32_t)record];
        if (pair_record.body_index[1 - side] == other_index) return record;
        edge_key = pair_record.edges[side].next;
    }
    return INVALID_PAIR_KEY;
}

void invalidate_body_cache(Pairs &pairs, const RigidBody &body) {
    int32_t edge_key = body.head_pair_key;
    while (edge_key != INVALID_PAIR_KEY) {
        const int32_t record = get_pair_edge_record(edge_key);
        pairs.pose_cache[(uint32_t)record].valid = false;
        pairs.simplex_cache[(uint32_t)record].shape_a = nullptr;
        if (pairs.mesh_cache_index[(uint32_t)record] != -1) pairs.mesh_caches[(uint32_t)pairs.mesh_cache_index[(uint32_t)record]].valid = false;
        edge_key = pairs.records[(uint32_t)record].edges[get_pair_edge_side(edge_key)].next;
    }
}

void invalidate_recycling(Pairs &pairs, const RigidBody &body) {
    int32_t edge_key = body.head_pair_key;
    while (edge_key != INVALID_PAIR_KEY) {
        const int32_t record = get_pair_edge_record(edge_key);
        pairs.pose_cache[(uint32_t)record].valid = false;
        edge_key = pairs.records[(uint32_t)record].edges[get_pair_edge_side(edge_key)].next;
    }
}

void invalidate_all_recycling(Pairs &pairs) {
    for (uint32_t i = 0; i < pairs.pose_cache.length; i++) pairs.pose_cache[i].valid = false;
}

void remove_pair(Pairs &pairs, Contacts &contacts, Bodies &bodies, const RigidBody &body_a, const RigidBody &body_b, WorldEvents &events) {
    const int32_t record = find_pair_record(pairs, body_a, body_b);
    if (record != INVALID_PAIR_KEY) remove_pair_record_at(pairs, contacts, bodies, record, events, true);
}

void purge_body_pairs(Pairs &pairs, Contacts &contacts, Bodies &bodies, RigidBody &body, WorldEvents &events) {
    int32_t edge_key = body.head_pair_key;
    while (edge_key != INVALID_PAIR_KEY) {
        const int32_t record = get_pair_edge_record(edge_key);
        const int32_t side = get_pair_edge_side(edge_key);

        // save the next key before destroying (the unlink clears this record's edges)
        edge_key = pairs.records[(uint32_t)record].edges[side].next;

        remove_pair_record_at(pairs, contacts, bodies, record, events, true);
    }
}

static void stamp_pair_partners(Pairs &pairs, Bodies &bodies, const RigidBody &body) {
    if (++pairs.pair_discovery_stamp == 0) {
        // Clear marks from the previous cycle before reusing stamp 1. New bodies start unmarked at 0.
        for (uint32_t i = 0; i < bodies.pool.length; ++i) {
            if (bodies.sequences[i] != bodies::SLOT_FREE) bodies.pool[i]->pair_discovery_stamp = 0;
        }
        pairs.pair_discovery_stamp = 1;
    }
    int32_t edge_key = body.head_pair_key;
    while (edge_key != INVALID_PAIR_KEY) {
        const int32_t side = get_pair_edge_side(edge_key);
        const Pairs::Record &pair_record = pairs.records[(uint32_t)get_pair_edge_record(edge_key)];
        bodies.pool[(uint32_t)pair_record.body_index[1 - side]]->pair_discovery_stamp = pairs.pair_discovery_stamp;
        edge_key = pair_record.edges[side].next;
    }
}

static void add_found_pairs(Pairs &pairs, const Layers &layers, Bodies &bodies, const Constraints &constraints) {
    collections::Array<uint32_t> &found = pairs.found_pairs;
    collections::Array<uint64_t> &keys = pairs.new_pair_keys;
    keys.length = 0;
    for (uint32_t i = 0; i < found.length; i += 2) {
        const RigidBody &body = *bodies.pool[found[i]];
        const RigidBody &other = *bodies.pool[found[i + 1]];
        if (!bodies_can_collide(body, other)) continue;
        if (!layers::object_layer_collides_with_object_layer(layers, body.object_layer, other.object_layer)) continue;
        keys.push(body.index < other.index ? ((uint64_t)body.index << 32) | other.index : ((uint64_t)other.index << 32) | body.index);
    }
    const uint32_t count = keys.length;
    if (count == 0) return;
    uint64_t *sorted = keys.data;
    if (count <= 32) {
        sort::insertion_sort(keys.data, keys.data + count, [](uint64_t a, uint64_t b) { return a < b; });
    } else {
        collections::Array<uint64_t> &scratch = pairs.new_pair_scratch;
        scratch.reserve(count);
        sorted = sort::radix_sort(keys.data, scratch.data, count);
    }
    // Sorted keys group each body's candidates and keep new records in deterministic order.
    uint32_t i = 0;
    while (i < count) {
        const uint32_t body_index = (uint32_t)(sorted[i] >> 32);
        RigidBody &body = *bodies.pool[body_index];
        uint32_t end = i + 1;
        while (end < count && (sorted[end] >> 32) == body_index) ++end;
        const bool stamped = end - i > 1;
        if (stamped) stamp_pair_partners(pairs, bodies, body);
        for (; i < end; ++i) {
            if (i > 0 && sorted[i] == sorted[i - 1]) continue;
            RigidBody &other = *bodies.pool[(uint32_t)sorted[i]];
            if (stamped ? other.pair_discovery_stamp == pairs.pair_discovery_stamp
                        : find_pair_record(pairs, body, other) != INVALID_PAIR_KEY) continue;
            if (constraints::should_bodies_collide(constraints, body, other)) add_pair_record(pairs, body, other);
        }
    }
}

/** every pair the narrowphase consumes, the more active body first */
static void emit_colliding_pair(Pairs &pairs, const RigidBody &more_active, const RigidBody &less_active, int32_t record) {
    pairs.colliding_pairs.push({more_active.index, less_active.index, record});
}

/** the pairs of one body woken after the sweep */
static void emit_woken_body_pairs(Pairs &pairs, const Layers &layers, const Bodies &bodies,
                                  const RigidBody &body, float speculative_contact_distance) {
    if (body.broadphase_layer == -1) return;

    int32_t key = body.head_pair_key;
    while (key != INVALID_PAIR_KEY) {
        const int32_t record = get_pair_edge_record(key);
        const int32_t side = get_pair_edge_side(key);
        const Pairs::Record &pair_record = pairs.records[(uint32_t)record];
        key = pair_record.edges[side].next;
        const RigidBody &other = *bodies.pool[(uint32_t)pair_record.body_index[1 - side]];

        // the sweep's tests, the field compares first: most of a woken body's partners were awake at the sweep and
        // reported the pair then
        if (other.broadphase_layer == -1 || !should_report_pair(layers, body, other)) continue;
        if (overlaps_for_narrowphase(bodies, body, other, speculative_contact_distance)) {
            emit_colliding_pair(pairs, body, other, record);
        }
    }
}

[[gnu::always_inline]] static inline void sweep_record(Pairs &pairs, Contacts &contacts, const Broadphase &broadphase, const Layers &layers,
                                                       Bodies &bodies, float speculative_contact_distance, WorldEvents &events, int32_t record) {
    const uint32_t slot = (uint32_t)record;
    const Pairs::Record &pair_record = pairs.records[slot];

    RigidBody &body_a = *bodies.pool[(uint32_t)pair_record.body_index[0]];
    RigidBody &body_b = *bodies.pool[(uint32_t)pair_record.body_index[1]];

    if (!bodies::is_active(body_a) && !bodies::is_active(body_b) && !body_a.in_move_set &&
        !body_b.in_move_set && pairs.first_contact[slot] == contacts::INVALID_CONTACT_KEY) {
        return;
    }

    if (body_a.broadphase_layer == -1 || body_b.broadphase_layer == -1) {
        remove_pair_record_at(pairs, contacts, bodies, record, events, false);
        return;
    }

    const RigidBody &more_active = bodies::active_index(body_a) <= bodies::active_index(body_b) ? body_a : body_b;
    const RigidBody &less_active = &more_active == &body_a ? body_b : body_a;

    // the fat boxes hold the bodies' boxes, so boxes that overlap mean fat boxes that do; and fat boxes that overlapped when
    // the record was last kept still do while neither body's fat box has changed, which moves the body
    const bool overlapping = overlaps_for_narrowphase(bodies, more_active, less_active, speculative_contact_distance);
    if (!overlapping && (body_a.in_move_set || body_b.in_move_set) && !fat_leaves_overlap(broadphase, body_a, body_b, speculative_contact_distance)) {
        remove_pair_record_at(pairs, contacts, bodies, record, events, false);
        return;
    }

    bool emitted = false;
    if (overlapping && should_report_pair(layers, more_active, less_active)) {
        emit_colliding_pair(pairs, more_active, less_active, record);
        emitted = true;
    }

    if (!emitted && pairs.first_contact[slot] != contacts::INVALID_CONTACT_KEY) {
        contacts::destroy_pair_chain(contacts, pairs, record, events, false);
    }
}

static void sweep_body_records(Pairs &pairs, Contacts &contacts, const Broadphase &broadphase, const Layers &layers, Bodies &bodies,
                               float speculative_contact_distance, WorldEvents &events, uint32_t body_index) {
    if (bodies.sequences[body_index] == bodies::SLOT_FREE) return;
    int32_t key = bodies.pool[body_index]->head_pair_key;
    while (key != INVALID_PAIR_KEY) {
        const int32_t record = get_pair_edge_record(key);
        key = pairs.records[(uint32_t)record].edges[get_pair_edge_side(key)].next;
        if (pairs.sweep_stamps[(uint32_t)record] == pairs.sweep_stamp) continue;
        pairs.sweep_stamps[(uint32_t)record] = pairs.sweep_stamp;
        sweep_record(pairs, contacts, broadphase, layers, bodies, speculative_contact_distance, events, record);
    }
}

void find_colliding_pairs(Pairs &pairs, Contacts &contacts, Broadphase &broadphase, const Layers &layers,
                          Bodies &bodies, const Constraints &constraints, float speculative_contact_distance, WorldEvents &events) {
    pairs.swept = true;
    pairs.narrowphase_index = 0;

    pairs.colliding_pairs.length = 0;

    collections::Array<uint32_t> &moved = pairs.moved;
    collections::Array<uint32_t> &found = pairs.found_pairs;
    found.length = 0;
    const uint32_t tree_count = broadphase.trees.length;
    for (uint32_t layer_a = 0; layer_a < tree_count; layer_a++) {
        for (uint32_t layer_b = layer_a; layer_b < tree_count; layer_b++) {
            if (!layers::broadphase_layer_collides_with_broadphase_layer(layers, layer_a, layer_b)) continue;
            if (layer_a == layer_b) {
                quad_tree::find_moved_pairs(broadphase.trees[layer_a], speculative_contact_distance, found);
            } else {
                quad_tree::find_moved_pairs(broadphase.trees[layer_a], broadphase.trees[layer_b], speculative_contact_distance, found);
            }
        }
    }
    for (uint32_t i = 0; i < tree_count; i++) quad_tree::clear_moved(broadphase.trees[i]);
    add_found_pairs(pairs, layers, bodies, constraints);

    // moved flags stay set through the sweep: the step-invariant skip below reads them. the discovery batch is consumed
    // (flags cleared, entries dequeued) after the sweep.
    const uint32_t discovered_count = moved.length;

    collections::Array<uint32_t> &deactivated = bodies.deactivated_body_indices;
    uint32_t swept_edge_count = 0;
    for (uint32_t i = 0; i < bodies::awake_count(bodies); i++) swept_edge_count += bodies::awake_body(bodies, i).pair_count;
    for (uint32_t i = 0; i < discovered_count; i++) swept_edge_count += bodies.pool[moved[i]]->pair_count;
    for (uint32_t i = 0; i < deactivated.length; i++) swept_edge_count += bodies.pool[deactivated[i]]->pair_count;
    if (swept_edge_count < pairs.record_count) {
        pairs.sweep_stamp++;
        for (uint32_t i = 0; i < bodies::awake_count(bodies); i++) {
            sweep_body_records(pairs, contacts, broadphase, layers, bodies, speculative_contact_distance, events,
                               bodies::awake_sims(bodies)[i].body_index);
        }
        for (uint32_t i = 0; i < discovered_count; i++) {
            sweep_body_records(pairs, contacts, broadphase, layers, bodies, speculative_contact_distance, events, moved[i]);
        }
        for (uint32_t i = 0; i < deactivated.length; i++) {
            sweep_body_records(pairs, contacts, broadphase, layers, bodies, speculative_contact_distance, events, deactivated[i]);
        }
    } else {
        const uint32_t num_slots = pairs.records.length;
        for (uint32_t slot = 0; slot < num_slots; slot++) {
            if (pairs.records[slot].body_index[0] == INVALID_PAIR_KEY) continue;
            sweep_record(pairs, contacts, broadphase, layers, bodies, speculative_contact_distance, events, (int32_t)slot);
        }
    }
    deactivated.length = 0;

    // consume the move set: clear the discovery batch's flags and dequeue it
    for (uint32_t i = 0; i < discovered_count; i++) bodies.pool[moved[i]]->in_move_set = false;
    moved.length = 0;

    pairs.active_read_index = bodies::awake_count(bodies);
}

void find_woken_body_pairs(Pairs &pairs, const Layers &layers, Bodies &bodies, float speculative_contact_distance) {
    while (pairs.active_read_index < bodies::awake_count(bodies)) {
        const RigidBody &woken = bodies::awake_body(bodies, pairs.active_read_index++);
        emit_woken_body_pairs(pairs, layers, bodies, woken, speculative_contact_distance);
    }
}

}  // namespace pairs

TUMBLE_NAMESPACE_END
