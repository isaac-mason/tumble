#include "tumble/physics/pairs.h"

#include "tumble/math/aabox.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/filter.h"
#include "tumble/physics/islands.h"
#include "tumble/physics/parallel_for.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/physics/world.h"
#include "tumble/util/bits.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace pairs {

Pairs create() { return {}; }

void mark_moved(Pairs &pairs, RigidBody &body) {
    if (body.in_move_set) return;
    pairs.moved.push(body.index);
    body.in_move_set = true;
}

void rediscover(World &world, RigidBody &body) {
    broadphase::mark_body_moved(world.broadphase, &body);
    mark_moved(world.pairs, body);
}

enum SweepBodyFlags : uint32_t {
    SWEEP_BODY_MOVED = 1u << 0,
    SWEEP_BODY_OUT_OF_BROADPHASE = 1u << 1,
    SWEEP_BODY_DYNAMIC = 1u << 2,
    SWEEP_BODY_KINEMATIC = 1u << 3,
    SWEEP_BODY_SENSOR = 1u << 4,
    SWEEP_BODY_COLLIDES_KINEMATIC_VS_NON_DYNAMIC = 1u << 5,
};

static bool bodies_can_collide(uint32_t flags_a, uint32_t flags_b) {
    if ((flags_a | flags_b) & (SWEEP_BODY_COLLIDES_KINEMATIC_VS_NON_DYNAMIC | SWEEP_BODY_DYNAMIC)) return true;
    return ((flags_a & SWEEP_BODY_KINEMATIC) && (flags_b & SWEEP_BODY_SENSOR)) || ((flags_b & SWEEP_BODY_KINEMATIC) && (flags_a & SWEEP_BODY_SENSOR));
}

static uint32_t collide_flags(const RigidBody &body) {
    return (body.motion_type == MotionType::DYNAMIC ? SWEEP_BODY_DYNAMIC : 0u) | (body.motion_type == MotionType::KINEMATIC ? SWEEP_BODY_KINEMATIC : 0u) |
           (body.sensor ? SWEEP_BODY_SENSOR : 0u) | (body.collide_kinematic_vs_non_dynamic ? SWEEP_BODY_COLLIDES_KINEMATIC_VS_NON_DYNAMIC : 0u);
}

bool can_collide(const World &world, const RigidBody &a, const RigidBody &b) {
    return bodies_can_collide(collide_flags(a), collide_flags(b)) &&
           layers::object_layer_collides_with_object_layer(world.settings.layers, a.object_layer, b.object_layer) &&
           filter::should_pair_collide(a.collision_groups, a.collision_mask, b.collision_groups, b.collision_mask) &&
           constraints::should_bodies_collide(world.constraints, a, b);
}

static Vec3f load_padded(const Float3 &a) {
    return {v4f::load4(&a.x)};
}

static SweepBody sweep_body(const RigidBody &body, const BodySim &sim) {
    SweepBody record;
    record.body_index = body.index;
    record.flags = collide_flags(body) | (body.in_move_set ? SWEEP_BODY_MOVED : 0u);
    if (body.broadphase_layer == -1) {
        record.aabb_min = record.aabb_max = record.position = {};
        record.convex_reach = -1.0f;
        record.flags |= SWEEP_BODY_OUT_OF_BROADPHASE;
    } else {
        vec3f::store(record.aabb_min, sim.aabb.min);
        vec3f::store(record.aabb_max, sim.aabb.max);
        vec3f::store(record.position, sim.position);
        record.convex_reach = sim.convex_reach;
    }
    record.collision_groups = body.collision_groups;
    record.collision_mask = body.collision_mask;
    record.object_layer = body.object_layer;
    record.shape_type_index = shapes::shape_type_index(body.shape->type);
    return record;
}

static bool fat_leaves_overlap(const Broadphase &broadphase, const RigidBody &body_a, const RigidBody &body_b,
                               float speculative_contact_distance) {
    const AABox fat_a = broadphase::read_fat_bounds(broadphase, body_a);
    const AABox fat_b = broadphase::read_fat_bounds(broadphase, body_b);
    // mirrors the discovery reach (fat + speculative distance vs fat) so a just-discovered pair always survives the
    // same-step sweep, whatever the relative sizes of the expansion margin and the speculative distance
    return aabox::intersects(aabox::expand_by_margin(fat_a, speculative_contact_distance), fat_b);
}

struct PairQuery {
    collections::Array<uint64_t> &keys;
    const World &world;
    static constexpr uint32_t PREFETCH_DISTANCE = 4;
    BodyPairKey pending[PREFETCH_DISTANCE] = {};
    uint32_t next = 0;
};

static void probe_pair(PairQuery &query, BodyPairKey key) {
    const World &world = query.world;
    if (key.value == 0 || world.contacts.pair_contacts.get(key) != nullptr) return;
    const RigidBody &body = *world.bodies.pool[(uint32_t)(key.value >> 32)];
    const RigidBody &other = *world.bodies.pool[(uint32_t)key.value];
    if (can_collide(world, body, other)) query.keys.push(key.value);
}

static void visit_pair(void *context, uint32_t a, uint32_t b) {
    auto &query = *static_cast<PairQuery *>(context);
    const BodyPairKey key = contacts::pair_key(a, b);
    const auto &map = query.world.contacts.pair_contacts;
    if (map.capacity != 0) __builtin_prefetch(&map.slots[hash_of(key) & (map.capacity - 1)]);
    const uint32_t index = query.next++ % PairQuery::PREFETCH_DISTANCE;
    const BodyPairKey previous = query.pending[index];
    query.pending[index] = key;
    probe_pair(query, previous);
}

static void finish_query(PairQuery &query) {
    for (const BodyPairKey key : query.pending) probe_pair(query, key);
}

static void build_sweep_bodies(World &world, uint32_t begin, uint32_t end) {
    const Bodies &bodies = world.bodies;
    const BodySim *sims = bodies::awake_sims(bodies).data;
    SweepBody *records = world.pairs.sweep_bodies.data;
    for (uint32_t i = begin; i < end; i++) {
        if (i + 4 < end) {
            const BodySim &sim = sims[i + 4];
            __builtin_prefetch(&sim.aabb);
            __builtin_prefetch(bodies.pool[sim.body_index]);
            __builtin_prefetch(&bodies.pool[sim.body_index]->broadphase_node);
        }
        records[i] = sweep_body(*bodies.pool[sims[i].body_index], sims[i]);
    }
}

struct DiscoverContext {
    World *world;
    float margin;
    uint32_t record_block;
};

static void discover_walks(uint32_t begin, uint32_t end, uint32_t worker_index, void *context) {
    auto &discover = *static_cast<DiscoverContext *>(context);
    World &world = *discover.world;
    PairQuery query = {world.workers[worker_index].pairs.new_keys, world};
    quad_tree::PairVisitor visitor = {visit_pair, &query};
    const uint32_t walks = world.pairs.walks.length;
    for (uint32_t walk = begin; walk < end && walk < walks; walk++) quad_tree::run_pair_walk(visitor, world.pairs.walks[walk], discover.margin);
    finish_query(query);
    if (end > walks) {
        const uint32_t first = begin > walks ? (begin - walks) * discover.record_block : 0;
        const uint32_t last = (end - walks) * discover.record_block;
        const uint32_t count = world.pairs.sweep_bodies.length;
        build_sweep_bodies(world, first, last < count ? last : count);
    }
}

static void plan_discovery(Pairs &pairs, const Broadphase &broadphase, const Layers &layers, float margin) {
    collections::Array<PairWalk> &walks = pairs.walk_parts;
    walks.length = 0;
    const uint32_t layer_count = broadphase.layer_count;
    for (uint32_t layer_a = 0; layer_a < layer_count; layer_a++) {
        for (uint32_t layer_b = layer_a; layer_b < layer_count; layer_b++) {
            if (!layers::broadphase_layer_collides_with_broadphase_layer(layers, layer_a, layer_b)) continue;
            if (layer_a == layer_b) {
                quad_tree::plan_moved_pairs(walks, broadphase.trees[layer_a]);
            } else {
                quad_tree::plan_moved_pairs(walks, broadphase.trees[layer_a], broadphase.trees[layer_b], margin);
                quad_tree::plan_moved_pairs(walks, broadphase.trees[layer_b], broadphase.trees[broadphase::static_tree_index(broadphase, layer_a)], margin);
            }
            quad_tree::plan_moved_pairs(walks, broadphase.trees[layer_a], broadphase.trees[broadphase::static_tree_index(broadphase, layer_b)], margin);
        }
    }
}

static void collect_jobs(World &world, float margin, uint32_t workers) {
    Pairs &pairs = world.pairs;
    PairQuery query = {world.workers[0].pairs.new_keys, world};
    quad_tree::PairVisitor visitor = {visit_pair, &query};
    const uint32_t target = 8 * workers;
    auto &pending = pairs.walk_parts;
    pairs.walks.length = 0;
    while (pending.length != 0) {
        const PairWalk walk = pending.data[--pending.length];
        const uint32_t total = walk.tree_a->num_bodies + (walk.tree_a == walk.tree_b ? 0 : walk.tree_b->num_bodies);
        if (quad_tree::pair_walk_leaf_count(walk) <= total / target) {
            pairs.walks.push(walk);
        } else {
            quad_tree::split_pair_walk(pending, visitor, walk, margin);
        }
    }
    finish_query(query);
}

void discover_pairs(World &world, float margin) {
    world.pairs.colliding_pairs.length = 0;
    Pairs &pairs = world.pairs;
    const uint32_t workers = task_dispatch::worker_count(world);
    for (uint32_t w = 0; w < workers; w++) world.workers[w].pairs.new_keys.length = 0;
    plan_discovery(pairs, world.broadphase, world.settings.layers, margin);

    collect_jobs(world, margin, workers);
    const uint32_t awake_count = bodies::awake_count(world.bodies);
    pairs.sweep_bodies.reserve(awake_count);
    pairs.sweep_bodies.length = awake_count;
    constexpr uint32_t MIN_BODIES_PER_BLOCK = 16;
    const auto blocks = parallel_for_detail::layout(world, awake_count, MIN_BODIES_PER_BLOCK);
    DiscoverContext discover = {&world, margin, blocks.size};
    parallel_for_blocks(world, discover_walks, pairs.walks.length + blocks.count, &discover);

    collections::Array<uint64_t> &keys = pairs.new_pair_keys;
    keys.length = 0;
    uint32_t total = 0;
    for (uint32_t w = 0; w < workers; w++) total += world.workers[w].pairs.new_keys.length;
    keys.reserve(total);
    for (uint32_t w = 0; w < workers; w++) {
        const auto &made = world.workers[w].pairs.new_keys;
        if (made.length) util::copy(keys.data + keys.length, made.data, made.length * sizeof(uint64_t));
        keys.length += made.length;
    }
    for (uint32_t i = 0; i < world.broadphase.trees.length; i++) quad_tree::clear_moved(world.broadphase.trees[i]);
}

void add_found_pairs(Pairs &pairs, Contacts &contacts, Bodies &bodies) {
    collections::Array<uint64_t> &keys = pairs.new_pair_keys;
    const uint32_t count = keys.length;
    if (count == 0) return;
    pairs.new_pair_scratch.reserve(count);
    const uint64_t *sorted = sort::radix_sort_by(keys.data, pairs.new_pair_scratch.data, count, [](uint64_t key) { return key; });
    for (uint32_t i = 0; i < count; i++) {
        if (i > 0 && sorted[i] == sorted[i - 1]) continue;
        RigidBody &body = *bodies.pool[(uint32_t)(sorted[i] >> 32)];
        RigidBody &other = *bodies.pool[(uint32_t)sorted[i]];
        contacts::create_contact(contacts, body, other);
    }
}

static void activate_contacts(Contacts &contacts, const RigidBody &body) {
    int32_t key = body.head_pair_key;
    while (key != contacts::INVALID_CONTACT_KEY) {
        const uint32_t slot = (uint32_t)contacts::edge_contact(key);
        contacts.awake_contacts[slot / 32] |= 1u << (slot & 31);
        key = contacts.contacts[slot].edges[contacts::edge_side(key)].next;
    }
}

static void gather_awake_words(World &world) {
    Bodies &bodies = world.bodies;
    Contacts &contacts = world.contacts;
    Pairs &pairs = world.pairs;
    for (uint32_t i = 0; i < bodies.woken_body_indices.length; i++) {
        activate_contacts(contacts, *bodies.pool[bodies.woken_body_indices[i]]);
    }
    bodies.woken_body_indices.length = 0;
    for (uint32_t i = 0; i < pairs.moved.length; i++) {
        const RigidBody &body = *bodies.pool[pairs.moved[i]];
        if (!bodies::is_active(body)) activate_contacts(contacts, body);
    }
    pairs.changes.resize(contacts.awake_contacts.length);
    pairs.awake_words.reserve(contacts.awake_contacts.length);
    pairs.awake_words.length = 0;
    for (uint32_t word = 0; word < contacts.awake_contacts.length; word++) {
        pairs.awake_words.data[pairs.awake_words.length] = word;
        pairs.awake_words.length += contacts.awake_contacts[word] != 0;
    }
}

[[gnu::noinline]] static const SweepBody &inactive_record(SweepBody &record, const Bodies &bodies, uint32_t index) {
    const RigidBody &body = *bodies.pool[index];
    record = sweep_body(body, bodies::sim(bodies, body));
    return record;
}

static uint32_t out_of_reach(const SweepBody &body_a, const SweepBody &body_b, float speculative_contact_distance) {
    const float distance = (body_a.flags | body_b.flags) & SWEEP_BODY_SENSOR ? 0.0f : speculative_contact_distance;
    const float reach = body_a.convex_reach + body_b.convex_reach + distance;
    return uint32_t(body_a.convex_reach >= 0.0f) & uint32_t(body_b.convex_reach >= 0.0f) &
           uint32_t(shapes::pair_table[body_a.shape_type_index][body_b.shape_type_index] == convex::collide_pair_convex_vs_convex) &
           uint32_t(vec3f::squared_length(vec3f::subtract(load_padded(body_b.position), load_padded(body_a.position))) > reach * reach);
}

static void sweep_words(SweepOutput &out, World &world, float distance, uint32_t begin, uint32_t end) {
    Contacts &contacts = world.contacts;
    const Bodies &bodies = world.bodies;
    const Layers &layers = world.settings.layers;
    const SweepBody *records = world.pairs.sweep_bodies.data;
    const uint32_t *indices = bodies.awake_indices.data;
    out.emitted.reserve(32 * (end - begin));
    uint32_t count = 0;
    for (uint32_t i = begin; i < end; i++) {
        const uint32_t word = world.pairs.awake_words[i];
        uint32_t awake = contacts.awake_contacts[word];
        Pairs::ContactChanges changes = {};
        for (uint32_t pending = awake; pending != 0; pending &= pending - 1) {
            const uint32_t lane = bits::count_trailing_zeros(pending);
            const uint32_t mask = 1u << lane;
            const uint32_t slot = 32 * word + lane;
            if (slot + 4 < contacts.contacts.length) {
                const uint64_t ahead = contacts.contact_bodies[slot + 4];
                if (ahead != contacts::FREE_CONTACT_BODIES) {
                    const uint32_t ahead_a = indices[(uint32_t)ahead];
                    const uint32_t ahead_b = indices[(uint32_t)(ahead >> 32)];
                    if (ahead_a != sleep::INACTIVE_BODY_INDEX) __builtin_prefetch(records + ahead_a);
                    if (ahead_b != sleep::INACTIVE_BODY_INDEX) __builtin_prefetch(records + ahead_b);
                }
            }
            const uint64_t pair = contacts.contact_bodies[slot];
            const uint32_t index_a = (uint32_t)pair;
            const uint32_t index_b = (uint32_t)(pair >> 32);
            const uint32_t active_a = indices[index_a];
            const uint32_t active_b = indices[index_b];
            SweepBody inactive_a, inactive_b;
            const SweepBody &a = active_a != sleep::INACTIVE_BODY_INDEX ? records[active_a] : inactive_record(inactive_a, bodies, index_a);
            const SweepBody &b = active_b != sleep::INACTIVE_BODY_INDEX ? records[active_b] : inactive_record(inactive_b, bodies, index_b);
            const bool asleep = (active_a & active_b) == sleep::INACTIVE_BODY_INDEX;
            const bool moved = ((a.flags | b.flags) & SWEEP_BODY_MOVED) != 0;
            if (asleep) {
                awake &= ~mask;
                if (!moved) continue;
            }
            if ((a.flags | b.flags) & SWEEP_BODY_OUT_OF_BROADPHASE) {
                changes.destroy |= mask;
                continue;
            }
            const bool a_first = active_a <= active_b;
            const SweepBody &first = a_first ? a : b;
            const SweepBody &second = a_first ? b : a;
            const AABox box_a = {load_padded(first.aabb_min), load_padded(first.aabb_max)};
            const AABox box_b = {load_padded(second.aabb_min), load_padded(second.aabb_max)};
            const bool overlap = aabox::intersects(aabox::expand_by_margin(box_a, distance), box_b);
            if (!overlap && moved && !fat_leaves_overlap(world.broadphase, *bodies.pool[index_a], *bodies.pool[index_b], distance)) {
                changes.destroy |= mask;
                continue;
            }
            const uint32_t reported = uint32_t(overlap) & uint32_t(!asleep) & uint32_t(bodies_can_collide(a.flags, b.flags)) &
                uint32_t(layers.object_layer_pairs[first.object_layer * layers.object_layers + second.object_layer] == 1) &
                uint32_t(filter::should_pair_collide(a.collision_groups, a.collision_mask, b.collision_groups, b.collision_mask));
            const bool has_manifolds = contacts.contact_has_manifolds[slot] != 0;
            const bool linked = contacts.contact_islands[slot].island != islands::NONE;
            const uint32_t clear = ~(reported | (uint32_t(asleep) & uint32_t(overlap))) & (uint32_t(has_manifolds) | uint32_t(linked));
            changes.clear |= clear << lane;
            out.emitted.data[count] = {first.body_index, second.body_index, (int32_t)slot};
            count += reported & ~(uint32_t(!has_manifolds) & out_of_reach(a, b, distance));
        }
        contacts.awake_contacts[word] = awake;
        world.pairs.changes[word] = changes;
    }
    out.emitted.length = count;
}

void sweep_pairs(World &world, float speculative_contact_distance) {
    Pairs &pairs = world.pairs;
    gather_awake_words(world);
    auto outputs = parallel_for_outputs(world.sweep_outputs, world, pairs.awake_words.length, 1,
        [&](SweepOutput &out, uint32_t begin, uint32_t end, uint32_t) { sweep_words(out, world, speculative_contact_distance, begin, end); });
    auto &pairs_out = pairs.colliding_pairs;
    pairs_out.swap(outputs[0].emitted);
    uint32_t total = pairs_out.length;
    for (uint32_t b = 1; b < outputs.length; b++) total += outputs[b].emitted.length;
    pairs_out.reserve(total);
    for (uint32_t b = 1; b < outputs.length; b++) {
        const auto &emitted = outputs[b].emitted;
        if (emitted.length) util::copy(pairs_out.data + pairs_out.length, emitted.data, emitted.length * sizeof(Pairs::CollidingPair));
        pairs_out.length += emitted.length;
    }
    for (uint32_t i = 0; i < pairs.moved.length; i++) world.bodies.pool[pairs.moved[i]]->in_move_set = false;
    pairs.moved.length = 0;
}

void apply_contact_changes(World &world) {
    Pairs &pairs = world.pairs;
    Contacts &contacts = world.contacts;
    uint32_t read = 0;
    for (uint32_t i = 0; i < pairs.awake_words.length; i++) {
        const uint32_t word = pairs.awake_words[i];
        const auto &changes = pairs.changes[word];
        uint32_t pending = changes.destroy | changes.clear | changes.stopped | changes.ends;
        while (pending != 0) {
            const uint32_t lane = bits::count_trailing_zeros(pending);
            const uint32_t mask = 1u << lane;
            const uint32_t slot = 32 * word + lane;
            pending &= pending - 1;
            if (changes.destroy & mask) {
                contacts::destroy_contact(contacts, world.bodies, world.islands, (int32_t)slot, world.events, false);
                continue;
            }
            if ((changes.stopped | changes.clear) & mask) islands::unlink_contact(world.islands, contacts, (int32_t)slot);
            if (changes.clear & mask) contacts::clear_manifolds(world.events.contact_ends, contacts, contacts.contacts[slot], world.events, false);
            while (read < pairs.end_slots.length && pairs.end_slots[read] == slot) world.events.contact_ends.push(pairs.stale_ends[read++]);
        }
    }
    for (uint32_t i = 0; i < pairs.awake_words.length; i++) {
        const uint32_t word = pairs.awake_words[i];
        for (uint32_t pending = pairs.changes[word].started; pending != 0; pending &= pending - 1) {
            const uint32_t slot = 32 * word + bits::count_trailing_zeros(pending);
            if (contacts.contacts[slot].touching) constraint_graph::regroup_contact(world.islands.graph, contacts, slot);
            else islands::link_contact(world, (int32_t)slot);
        }
    }
    TUMBLE_ASSERT(read == pairs.stale_ends.length);
    pairs.stale_ends.length = 0;
    pairs.end_slots.length = 0;
}

}  // namespace pairs

TUMBLE_NAMESPACE_END
