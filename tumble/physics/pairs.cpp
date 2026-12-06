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
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace pairs {


Pairs create() {
    Pairs pairs = {};
    pairs.discover_min_moved = DISCOVER_MIN_MOVED;
    pairs.records_min_range = RECORDS_MIN_RANGE;
    pairs.sweep_min_range = SWEEP_MIN_RANGE;
    return pairs;
}

void mark_moved(Pairs &pairs, RigidBody &body) {
    if (body.in_move_set) return;
    pairs.moved.push(body.index);
    body.in_move_set = true;
}

static constexpr uint32_t bit(bool value) { return value ? 1u : 0u; }

// whether two bodies can ever collide given their motion types, sensor roles, and the kinematic-vs-non-dynamic opt-in
// (independent of position, layer and group). two non-dynamic bodies (static-static, static-kinematic without opt-in,
// ...) never can. shared by pair discovery (skip creating a dead contact) and emission (skip reporting) so the two can't
// drift.
static bool bodies_can_collide(uint32_t flags_a, uint32_t flags_b) {
    if ((flags_a | flags_b) & (SWEEP_BODY_COLLIDES_KINEMATIC_VS_NON_DYNAMIC | SWEEP_BODY_DYNAMIC)) return true;
    return ((flags_a & SWEEP_BODY_KINEMATIC) && (flags_b & SWEEP_BODY_SENSOR)) || ((flags_b & SWEEP_BODY_KINEMATIC) && (flags_a & SWEEP_BODY_SENSOR));
}

static uint32_t collide_flags(const RigidBody &body) {
    return (body.motion_type == MotionType::DYNAMIC ? SWEEP_BODY_DYNAMIC : 0u) | (body.motion_type == MotionType::KINEMATIC ? SWEEP_BODY_KINEMATIC : 0u) |
           (body.sensor ? SWEEP_BODY_SENSOR : 0u) | (body.collide_kinematic_vs_non_dynamic ? SWEEP_BODY_COLLIDES_KINEMATIC_VS_NON_DYNAMIC : 0u);
}

static Vec3f load_padded(const Float3 &a) {
    return {v4f::load4(&a.x)};
}

static SweepBody sweep_body(const Bodies &bodies, const RigidBody &body) {
    SweepBody record;
    record.active_index = bodies::active_index(body);
    record.flags = collide_flags(body) | (body.in_move_set ? SWEEP_BODY_MOVED : 0u);
    if (body.broadphase_layer == -1) {
        record.aabb_min = record.aabb_max = record.position = {};
        record.convex_reach = -1.0f;
        record.flags |= SWEEP_BODY_OUT_OF_BROADPHASE;
    } else {
        const BodySim &sim = bodies::sim(bodies, body);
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

/**
 * the emission predicate for the sweep: whether a persistent contact emits an (active_body, other_body) narrowphase
 * pair this step. layers, groups, the shared bodies_can_collide gate, and the active_index dedup.
 */
struct SweepSettings {
    const uint8_t *object_layer_pairs;
    uint32_t object_layers;
    float speculative_contact_distance;
};

static uint32_t should_report_pair(const SweepSettings &settings, const SweepBody &active_body, const SweepBody &other_body) {
    // self-collision + deduplication: report only when the active body's place in the awake set is before the other's.
    // sleeping and static bodies have INACTIVE_BODY_INDEX (the max value), so an active body always reports pairs with
    // them; two active bodies report exactly once. bodies are woken only after the narrowphase, so the awake set is frozen
    // while querying.
    return bit(active_body.active_index < other_body.active_index) & bit(bodies_can_collide(active_body.flags, other_body.flags)) &
           bit(settings.object_layer_pairs[active_body.object_layer * settings.object_layers + other_body.object_layer] == 1) &
           bit(filter::should_pair_collide(active_body.collision_groups, active_body.collision_mask, other_body.collision_groups, other_body.collision_mask));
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

static void keys_of_new_pairs(collections::Array<uint64_t> &keys, const collections::Array<uint32_t> &found, const Contacts &contacts,
                              const Layers &layers, const Bodies &bodies) {
    for (uint32_t i = 0; i < found.length; i += 2) {
        const BodyPairKey key = contacts::pair_key(found[i], found[i + 1]);
        if (contacts.pair_contacts.get(key) != nullptr) continue;
        const RigidBody &body = *bodies.pool[found[i]];
        const RigidBody &other = *bodies.pool[found[i + 1]];
        if (!bodies_can_collide(collide_flags(body), collide_flags(other))) continue;
        if (!layers::object_layer_collides_with_object_layer(layers, body.object_layer, other.object_layer)) continue;
        keys.push(key.value);
    }
}

static void build_sweep_bodies(World &world, uint32_t begin, uint32_t end) {
    const Bodies &bodies = world.bodies;
    SweepBody *records = world.pairs.sweep_bodies.data;
    for (uint32_t i = begin; i < end; i++) {
        if (bodies.sequences[i] != bodies::SLOT_FREE) records[i] = sweep_body(bodies, *bodies.pool[i]);
    }
}

struct DiscoverContext {
    World *world;
    const PairWalk *walks;
    uint32_t walk_count;
    uint32_t walk_blocks;
    float margin;
    uint32_t record_count;
    uint32_t record_block;
};

constexpr uint32_t DISCOVER_WALKS_PER_WORKER = 64;
constexpr uint32_t DISCOVER_MAX_SPLITS = 8;
constexpr uint32_t WALKS_PER_BLOCK = 4;

static void discover_walks(uint32_t begin, uint32_t end, uint32_t worker_index, void *context) {
    auto &discover = *static_cast<DiscoverContext *>(context);
    World &world = *discover.world;
    PairsOutput &out = world.workers[worker_index].pairs;
    const uint32_t walk_end = end < discover.walk_blocks ? end * WALKS_PER_BLOCK : discover.walk_count;
    if (begin < discover.walk_blocks) {
        for (uint32_t walk = begin * WALKS_PER_BLOCK; walk < walk_end; walk++) {
            out.found.length = 0;
            quad_tree::run_pair_walk(out.found, discover.walks[walk], discover.margin);
            keys_of_new_pairs(out.new_keys, out.found, world.contacts, world.settings.layers, world.bodies);
        }
    }
    if (end > discover.walk_blocks) {
        const uint32_t first = begin > discover.walk_blocks ? (begin - discover.walk_blocks) * discover.record_block : 0;
        const uint32_t last = (end - discover.walk_blocks) * discover.record_block;
        build_sweep_bodies(world, first, last < discover.record_count ? last : discover.record_count);
    }
}

static void plan_discovery(Pairs &pairs, const Broadphase &broadphase, const Layers &layers, float margin) {
    collections::Array<PairWalk> &walks = pairs.walks;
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

static void split_discovery(Pairs &pairs, uint32_t worker_count, float margin) {
    collections::Array<PairWalk> &walks = pairs.walks;
    collections::Array<PairWalk> &parts = pairs.walk_parts;
    for (uint32_t round = 0; round < DISCOVER_MAX_SPLITS && walks.length > 0 && walks.length < DISCOVER_WALKS_PER_WORKER * worker_count; round++) {
        parts.length = 0;
        for (uint32_t i = 0; i < walks.length; i++) quad_tree::split_pair_walk(parts, pairs.found_pairs, walks[i], margin);
        walks.swap(parts);
    }
}

void discover_pairs(World &world, float margin) {
    world.pairs.colliding_pairs.length = 0;
    Pairs &pairs = world.pairs;
    for (uint32_t w = 0; w < world.workers.length; w++) world.workers[w].pairs.new_keys.length = 0;
    plan_discovery(pairs, world.broadphase, world.settings.layers, margin);

    pairs.found_pairs.length = 0;
    const bool threaded = world.workers.length > 1 && world.settings.tasks.enqueue_task && world.settings.tasks.finish_task;
    const bool split = threaded && pairs.moved.length >= pairs.discover_min_moved;
    if (split) split_discovery(pairs, world.workers.length, margin);
    keys_of_new_pairs(world.workers[0].pairs.new_keys, pairs.found_pairs, world.contacts, world.settings.layers, world.bodies);

    pairs.sweep_bodies_built = pairs.sweeps_by_slot;
    uint32_t record_count = 0;
    if (pairs.sweep_bodies_built) {
        record_count = world.bodies.pool.length;
        pairs.sweep_bodies.reserve(record_count);
        pairs.sweep_bodies.length = record_count;
    }
    const bool build_in_parallel = threaded && record_count / 2 >= pairs.records_min_range;
    const uint32_t walk_blocks = (pairs.walks.length + WALKS_PER_BLOCK - 1) / WALKS_PER_BLOCK;
    const uint32_t record_size = pairs.records_min_range > 0 ? pairs.records_min_range : 1;
    const uint32_t blocks = walk_blocks + (record_count == 0 ? 0 : 1 + (record_count - 1) / record_size);
    DiscoverContext discover = {&world, pairs.walks.data, pairs.walks.length, walk_blocks, margin, record_count, record_size};
    if (split || build_in_parallel) parallel_for_blocks(world, discover_walks, blocks, &discover);
    else discover_walks(0, blocks, 0, &discover);

    collections::Array<uint64_t> &keys = pairs.new_pair_keys;
    keys.length = 0;
    for (uint32_t w = 0; w < world.workers.length; w++) {
        const collections::Array<uint64_t> &made = world.workers[w].pairs.new_keys;
        keys.reserve(keys.length + made.length);
        for (uint32_t i = 0; i < made.length; i++) keys.data[keys.length++] = made.data[i];
    }
    for (uint32_t i = 0; i < world.broadphase.trees.length; i++) quad_tree::clear_moved(world.broadphase.trees[i]);
}

void add_found_pairs(Pairs &pairs, Contacts &contacts, Bodies &bodies, const Constraints &constraints) {
    collections::Array<uint64_t> &keys = pairs.new_pair_keys;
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
    for (uint32_t i = 0; i < count; i++) {
        if (i > 0 && sorted[i] == sorted[i - 1]) continue;
        RigidBody &body = *bodies.pool[(uint32_t)(sorted[i] >> 32)];
        RigidBody &other = *bodies.pool[(uint32_t)sorted[i]];
        if (constraints::should_bodies_collide(constraints, body, other)) contacts::create_contact(contacts, body, other);
    }
}

/** every pair the narrowphase consumes, the more active body first */
static void emit_colliding_pair(Pairs &pairs, uint32_t more_active, uint32_t less_active, int32_t contact_index) {
    pairs.colliding_pairs.push({more_active, less_active, contact_index});
}

static uint32_t out_of_reach(const SweepBody &body_a, const SweepBody &body_b, float speculative_contact_distance) {
    const float distance = (body_a.flags | body_b.flags) & SWEEP_BODY_SENSOR ? 0.0f : speculative_contact_distance;
    const float reach = body_a.convex_reach + body_b.convex_reach + distance;
    return bit(body_a.convex_reach >= 0.0f) & bit(body_b.convex_reach >= 0.0f) &
           bit(shapes::pair_table[body_a.shape_type_index][body_b.shape_type_index] == convex::collide_pair_convex_vs_convex) &
           bit(vec3f::squared_length(vec3f::subtract(load_padded(body_b.position), load_padded(body_a.position))) > reach * reach);
}

enum SweepAction : uint32_t {
    SWEEP_KEEP,
    SWEEP_EMIT_A_FIRST,
    SWEEP_EMIT_B_FIRST,
    SWEEP_DESTROY,
    SWEEP_RECHECK,
    SWEEP_UNLINK,
};

[[gnu::always_inline]] static inline uint32_t classify_contact(const SweepSettings &settings, bool has_manifolds, const SweepBody &body_a, const SweepBody &body_b) {
    const bool active_a = body_a.active_index != sleep::INACTIVE_BODY_INDEX;
    const bool active_b = body_b.active_index != sleep::INACTIVE_BODY_INDEX;
    const bool moved = ((body_a.flags | body_b.flags) & SWEEP_BODY_MOVED) != 0;

    // a contact between bodies that neither run nor moved keeps its manifolds: a sleeping body's contacts are solved from
    // them the step it wakes
    if (!active_a && !active_b && !moved) return SWEEP_KEEP;

    if ((body_a.flags | body_b.flags) & SWEEP_BODY_OUT_OF_BROADPHASE) return SWEEP_DESTROY;

    const bool a_leads = body_a.active_index <= body_b.active_index;
    const SweepBody &more_active = a_leads ? body_a : body_b;
    const SweepBody &less_active = a_leads ? body_b : body_a;

    // the fat boxes hold the bodies' boxes, so boxes that overlap mean fat boxes that do; and fat boxes that overlapped when
    // the contact was last kept still do while neither body's fat box has changed, which moves the body
    const AABox more_box = {load_padded(more_active.aabb_min), load_padded(more_active.aabb_max)};
    const AABox less_box = {load_padded(less_active.aabb_min), load_padded(less_active.aabb_max)};
    const uint32_t overlapping = bit(aabox::intersects(aabox::expand_by_margin(more_box, settings.speculative_contact_distance), less_box));
    if (!overlapping && moved) return SWEEP_RECHECK;

    const uint32_t reported = overlapping & should_report_pair(settings, more_active, less_active);
    const uint32_t beyond_reach = reported & bit(!has_manifolds) & out_of_reach(body_a, body_b, settings.speculative_contact_distance);
    const uint32_t emitted = reported & ~beyond_reach;

    // bodies that overlap and neither run keep their manifolds even when one moved
    const uint32_t kept_asleep = overlapping & bit(!active_a) & bit(!active_b);
    const uint32_t dropped = ~reported & ~kept_asleep & 1u;
    return emitted * (SWEEP_EMIT_A_FIRST + bit(!a_leads)) + dropped * SWEEP_UNLINK;
}

static void apply_sweep_action(Pairs &pairs, Contacts &contacts, const Broadphase &broadphase, Bodies &bodies, Islands &islands,
                               float speculative_contact_distance, WorldEvents &events, int32_t contact_index, uint32_t action) {
    const uint64_t contact_bodies = contacts.contact_bodies[(uint32_t)contact_index];
    const uint32_t index_a = (uint32_t)contact_bodies;
    const uint32_t index_b = (uint32_t)(contact_bodies >> 32);
    switch (action) {
        case SWEEP_KEEP:
            return;
        case SWEEP_EMIT_A_FIRST:
            emit_colliding_pair(pairs, index_a, index_b, contact_index);
            return;
        case SWEEP_EMIT_B_FIRST:
            emit_colliding_pair(pairs, index_b, index_a, contact_index);
            return;
        case SWEEP_DESTROY:
            contacts::destroy_contact(contacts, bodies, islands, contact_index, events, false);
            return;
        case SWEEP_RECHECK:
            if (!fat_leaves_overlap(broadphase, *bodies.pool[index_a], *bodies.pool[index_b], speculative_contact_distance)) {
                contacts::destroy_contact(contacts, bodies, islands, contact_index, events, false);
                return;
            }
            break;
        default:
            break;
    }
    islands::unlink_contact(islands, contacts, contact_index);
    if (contacts.contact_has_manifolds[(uint32_t)contact_index]) contacts::clear_manifolds(events.contact_ends, contacts, contacts.contacts[(uint32_t)contact_index], events, false);
}

static void sweep_contact(Pairs &pairs, Contacts &contacts, const Broadphase &broadphase, const Layers &layers, Bodies &bodies,
                          Islands &islands, float speculative_contact_distance, WorldEvents &events, int32_t contact_index) {
    const uint64_t contact_bodies = contacts.contact_bodies[(uint32_t)contact_index];
    const SweepBody body_a = sweep_body(bodies, *bodies.pool[(uint32_t)contact_bodies]);
    const SweepBody body_b = sweep_body(bodies, *bodies.pool[(uint32_t)(contact_bodies >> 32)]);
    const SweepSettings settings = {layers.object_layer_pairs.data, layers.object_layers, speculative_contact_distance};
    const uint32_t action = classify_contact(settings, contacts.contact_has_manifolds[(uint32_t)contact_index] != 0, body_a, body_b);
    apply_sweep_action(pairs, contacts, broadphase, bodies, islands, speculative_contact_distance, events, contact_index, action);
}

constexpr uint32_t SWEEP_ACTION_SHIFT = 29;

struct SweepContext {
    World *world;
    const SweepBody *records;
    SweepSettings settings;
};

static void build_sweep_bodies_range(uint32_t begin, uint32_t end, uint32_t, void *context) {
    build_sweep_bodies(*static_cast<SweepContext *>(context)->world, begin, end);
}

static void classify_slots(SweepOutput &out, const SweepContext &sweep, uint32_t begin, uint32_t end) {
    World &world = *sweep.world;
    const Contacts &contacts = world.contacts;
    const uint32_t num_slots = contacts.contacts.length;
    const uint64_t *contact_bodies = contacts.contact_bodies.data;
    const uint8_t *has_manifolds = contacts.contact_has_manifolds.data;
    const SweepBody *records = sweep.records;
    out.emitted.reserve(end - begin);
    out.actions.reserve(end - begin);
    Pairs::CollidingPair *emitted = out.emitted.data;
    uint32_t *queued = out.actions.data;
    uint32_t emitted_count = 0;
    uint32_t queued_count = 0;
    for (uint32_t slot = begin; slot < end; slot++) {
        if (slot + 8 < num_slots && contact_bodies[slot + 8] != contacts::FREE_CONTACT_BODIES) {
            __builtin_prefetch(&records[(uint32_t)contact_bodies[slot + 8]]);
            __builtin_prefetch(&records[(uint32_t)(contact_bodies[slot + 8] >> 32)]);
        }
        const uint64_t pair = contact_bodies[slot];
        if (pair == contacts::FREE_CONTACT_BODIES) continue;
        const uint32_t index_a = (uint32_t)pair;
        const uint32_t index_b = (uint32_t)(pair >> 32);
        const uint32_t action = classify_contact(sweep.settings, has_manifolds[slot] != 0, records[index_a], records[index_b]);
        const bool b_first = action == SWEEP_EMIT_B_FIRST;
        emitted[emitted_count] = {b_first ? index_b : index_a, b_first ? index_a : index_b, (int32_t)slot};
        emitted_count += (action - SWEEP_EMIT_A_FIRST) < 2u;
        queued[queued_count] = slot | (action << SWEEP_ACTION_SHIFT);
        queued_count += action >= SWEEP_DESTROY;
    }
    out.emitted.length = emitted_count;

    const IslandLinks *contact_islands = contacts.contact_islands.data;
    uint32_t kept = 0;
    for (uint32_t i = 0; i < queued_count; i++) {
        const uint32_t slot = queued[i] & ((1u << SWEEP_ACTION_SHIFT) - 1);
        uint32_t action = queued[i] >> SWEEP_ACTION_SHIFT;
        if (action == SWEEP_RECHECK) {
            const uint64_t pair = contact_bodies[slot];
            const bool overlap = fat_leaves_overlap(world.broadphase, *world.bodies.pool[(uint32_t)pair], *world.bodies.pool[(uint32_t)(pair >> 32)],
                                                    sweep.settings.speculative_contact_distance);
            action = overlap ? SWEEP_UNLINK : SWEEP_DESTROY;
        }
        const bool nothing_to_unlink = contact_islands[slot].island == islands::NONE && has_manifolds[slot] == 0;
        if (action == SWEEP_UNLINK && nothing_to_unlink) continue;
        queued[kept++] = slot | (action << SWEEP_ACTION_SHIFT);
    }
    out.actions.length = kept;
}

static void sweep_slots(World &world, float speculative_contact_distance) {
    Pairs &pairs = world.pairs;
    collections::Array<SweepBody> &records = pairs.sweep_bodies;
    SweepContext sweep = {&world, records.data, {world.settings.layers.object_layer_pairs.data, world.settings.layers.object_layers, speculative_contact_distance}};
    if (!pairs.sweep_bodies_built) {
        records.reserve(world.bodies.pool.length);
        records.length = world.bodies.pool.length;
        sweep.records = records.data;
        parallel_for(world, build_sweep_bodies_range, world.bodies.pool.length, pairs.records_min_range, &sweep);
    }

    auto outputs = parallel_for_outputs(world.sweep_outputs, world, world.contacts.contacts.length, pairs.sweep_min_range,
        [&](SweepOutput &out, uint32_t begin, uint32_t end, uint32_t) { classify_slots(out, sweep, begin, end); });
    pairs.colliding_pairs.swap(outputs[0].emitted);
    for (uint32_t b = 1; b < outputs.length; b++) {
        const auto &emitted = outputs[b].emitted;
        pairs.colliding_pairs.reserve(pairs.colliding_pairs.length + emitted.length);
        for (uint32_t i = 0; i < emitted.length; i++) pairs.colliding_pairs.data[pairs.colliding_pairs.length++] = emitted.data[i];
    }
    for (uint32_t b = 0; b < outputs.length; b++) {
        const auto &queued = outputs[b].actions;
        for (uint32_t i = 0; i < queued.length; i++) {
            apply_sweep_action(pairs, world.contacts, world.broadphase, world.bodies, world.islands, speculative_contact_distance, world.events,
                               (int32_t)(queued[i] & ((1u << SWEEP_ACTION_SHIFT) - 1)), queued[i] >> SWEEP_ACTION_SHIFT);
        }
    }
}

static void sweep_body_contacts(Pairs &pairs, Contacts &contacts, const Broadphase &broadphase, const Layers &layers, Bodies &bodies,
                                Islands &islands, float speculative_contact_distance, WorldEvents &events, uint32_t body_index) {
    if (bodies.sequences[body_index] == bodies::SLOT_FREE) return;
    int32_t key = bodies.pool[body_index]->head_pair_key;
    while (key != contacts::INVALID_CONTACT_KEY) {
        const int32_t contact_index = contacts::edge_contact(key);
        Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];
        key = contact.edges[contacts::edge_side(key)].next;
        if (contact.sweep_stamp == pairs.sweep_stamp) continue;
        contact.sweep_stamp = pairs.sweep_stamp;
        sweep_contact(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events, contact_index);
    }
}

void sweep_pairs(World &world, float speculative_contact_distance) {
    Pairs &pairs = world.pairs;
    Contacts &contacts = world.contacts;
    const Broadphase &broadphase = world.broadphase;
    const Layers &layers = world.settings.layers;
    Bodies &bodies = world.bodies;
    Islands &islands = world.islands;
    WorldEvents &events = world.events;

    collections::Array<uint32_t> &moved = pairs.moved;

    // moved flags stay set through the sweep: the step-invariant skip below reads them. the discovery batch is consumed
    // (flags cleared, entries dequeued) after the sweep.
    const uint32_t discovered_count = moved.length;

    collections::Array<uint32_t> &deactivated = bodies.deactivated_body_indices;
    pairs.sweeps_by_slot = false;
    uint32_t swept_edge_count = 0;
    for (uint32_t i = 0; i < bodies::awake_count(bodies); i++) swept_edge_count += bodies::awake_body(bodies, i).pair_count;
    for (uint32_t i = 0; i < discovered_count; i++) swept_edge_count += bodies.pool[moved[i]]->pair_count;
    for (uint32_t i = 0; i < deactivated.length; i++) swept_edge_count += bodies.pool[deactivated[i]]->pair_count;
    if (swept_edge_count < contacts.contact_count) {
        pairs.sweep_stamp++;
        for (uint32_t i = 0; i < bodies::awake_count(bodies); i++) {
            sweep_body_contacts(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events,
                               bodies::awake_sims(bodies)[i].body_index);
        }
        for (uint32_t i = 0; i < discovered_count; i++) {
            sweep_body_contacts(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events, moved[i]);
        }
        for (uint32_t i = 0; i < deactivated.length; i++) {
            sweep_body_contacts(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events, deactivated[i]);
        }
    } else {
        const uint32_t num_slots = contacts.contacts.length;
        const uint64_t *contact_bodies = contacts.contact_bodies.data;
        if (bodies.pool.length <= num_slots) {
            pairs.sweeps_by_slot = true;
            sweep_slots(world, speculative_contact_distance);
        } else {
            for (uint32_t slot = 0; slot < num_slots; slot++) {
                if (slot + 8 < num_slots && contact_bodies[slot + 8] != contacts::FREE_CONTACT_BODIES) {
                    __builtin_prefetch(bodies.pool[(uint32_t)contact_bodies[slot + 8]]);
                    __builtin_prefetch(bodies.pool[(uint32_t)(contact_bodies[slot + 8] >> 32)]);
                }
                if (slot + 4 < num_slots && contact_bodies[slot + 4] != contacts::FREE_CONTACT_BODIES) {
                    __builtin_prefetch(&bodies::sim(bodies, *bodies.pool[(uint32_t)contact_bodies[slot + 4]]).aabb);
                    __builtin_prefetch(&bodies::sim(bodies, *bodies.pool[(uint32_t)(contact_bodies[slot + 4] >> 32)]).aabb);
                }
                if (contact_bodies[slot] == contacts::FREE_CONTACT_BODIES) continue;
                sweep_contact(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events, (int32_t)slot);
            }
        }
    }
    deactivated.length = 0;

    // consume the move set: clear the discovery batch's flags and dequeue it
    for (uint32_t i = 0; i < discovered_count; i++) bodies.pool[moved[i]]->in_move_set = false;
    moved.length = 0;
}

void find_colliding_pairs(World &world, float speculative_contact_distance) {
    discover_pairs(world, speculative_contact_distance);
    add_found_pairs(world.pairs, world.contacts, world.bodies, world.constraints);
    sweep_pairs(world, speculative_contact_distance);
}

}  // namespace pairs

TUMBLE_NAMESPACE_END
