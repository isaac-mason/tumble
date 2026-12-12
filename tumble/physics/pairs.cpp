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

static bool bodies_can_collide(const RigidBody &a, const RigidBody &b) {
    if (a.motion_type == MotionType::DYNAMIC || b.motion_type == MotionType::DYNAMIC ||
        a.collide_kinematic_vs_non_dynamic || b.collide_kinematic_vs_non_dynamic) return true;
    return (a.motion_type == MotionType::KINEMATIC && b.sensor) || (b.motion_type == MotionType::KINEMATIC && a.sensor);
}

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
        if (!bodies_can_collide(body, other)) continue;
        if (!layers::object_layer_collides_with_object_layer(layers, body.object_layer, other.object_layer)) continue;
        keys.push(key.value);
    }
}

struct DiscoverContext {
    World *world;
    const PairWalk *walks;
    uint32_t walk_count;
    uint32_t walk_blocks;
    float margin;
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
    if (threaded) split_discovery(pairs, world.workers.length, margin);
    keys_of_new_pairs(world.workers[0].pairs.new_keys, pairs.found_pairs, world.contacts, world.settings.layers, world.bodies);

    const uint32_t walk_blocks = (pairs.walks.length + WALKS_PER_BLOCK - 1) / WALKS_PER_BLOCK;
    DiscoverContext discover = {&world, pairs.walks.data, pairs.walks.length, walk_blocks, margin};
    parallel_for_blocks(world, discover_walks, walk_blocks, &discover);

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
    pairs.awake_words.length = 0;
    for (uint32_t word = 0; word < contacts.awake_contacts.length; word++) {
        if (contacts.awake_contacts[word] != 0) pairs.awake_words.push(word);
    }
}

static bool out_of_reach(const RigidBody &a, const RigidBody &b, const BodySim &sim_a, const BodySim &sim_b, float distance) {
    if (sim_a.convex_reach < 0.0f || sim_b.convex_reach < 0.0f) return false;
    const float reach = sim_a.convex_reach + sim_b.convex_reach + (a.sensor || b.sensor ? 0.0f : distance);
    return vec3f::squared_length(vec3f::subtract(sim_b.position, sim_a.position)) > reach * reach &&
           shapes::pair_fn(a.shape->type, b.shape->type) == convex::collide_pair_convex_vs_convex;
}

static void sweep_words(SweepOutput &out, World &world, float distance, uint32_t begin, uint32_t end) {
    Contacts &contacts = world.contacts;
    const Bodies &bodies = world.bodies;
    const Layers &layers = world.settings.layers;
    out.emitted.length = 0;
    for (uint32_t i = begin; i < end; i++) {
        const uint32_t word = world.pairs.awake_words[i];
        uint32_t awake = contacts.awake_contacts[word];
        Pairs::ContactChanges changes = {};
        for (uint32_t pending = awake; pending != 0; pending &= pending - 1) {
            const uint32_t lane = bits::count_trailing_zeros(pending);
            const uint32_t mask = 1u << lane;
            const uint32_t slot = 32 * word + lane;
            const uint64_t pair = contacts.contact_bodies[slot];
            const RigidBody &a = *bodies.pool[(uint32_t)pair];
            const RigidBody &b = *bodies.pool[(uint32_t)(pair >> 32)];
            const bool asleep = !bodies::is_active(a) && !bodies::is_active(b);
            const bool moved = a.in_move_set || b.in_move_set;
            if (asleep) {
                awake &= ~mask;
                if (!moved) continue;
            }
            if (a.broadphase_layer == -1 || b.broadphase_layer == -1) {
                changes.destroy |= mask;
                continue;
            }
            const bool a_first = bodies::active_index(a) <= bodies::active_index(b);
            const RigidBody &first = a_first ? a : b;
            const RigidBody &second = a_first ? b : a;
            const BodySim &sim_a = bodies::sim(bodies, first);
            const BodySim &sim_b = bodies::sim(bodies, second);
            const bool overlap = aabox::intersects(aabox::expand_by_margin(sim_a.aabb, distance), sim_b.aabb);
            if (!overlap && moved && !fat_leaves_overlap(world.broadphase, a, b, distance)) {
                changes.destroy |= mask;
                continue;
            }
            if (overlap && asleep) continue;
            if (!overlap || !bodies_can_collide(first, second) ||
                !layers::object_layer_collides_with_object_layer(layers, first.object_layer, second.object_layer) ||
                !filter::should_pair_collide(first.collision_groups, first.collision_mask, second.collision_groups, second.collision_mask)) {
                if (contacts.contact_has_manifolds[slot] || contacts.contact_islands[slot].island != islands::NONE) changes.clear |= mask;
                continue;
            }
            if (!contacts.contact_has_manifolds[slot] && out_of_reach(first, second, sim_a, sim_b, distance)) continue;
            out.emitted.push({first.index, second.index, (int32_t)slot});
        }
        contacts.awake_contacts[word] = awake;
        world.pairs.changes[word] = changes;
    }
}

void sweep_pairs(World &world, float speculative_contact_distance) {
    Pairs &pairs = world.pairs;
    gather_awake_words(world);
    auto outputs = parallel_for_outputs(world.sweep_outputs, world, pairs.awake_words.length, 1,
        [&](SweepOutput &out, uint32_t begin, uint32_t end, uint32_t) { sweep_words(out, world, speculative_contact_distance, begin, end); });
    pairs.colliding_pairs.swap(outputs[0].emitted);
    for (uint32_t b = 1; b < outputs.length; b++) {
        const auto &emitted = outputs[b].emitted;
        pairs.colliding_pairs.reserve(pairs.colliding_pairs.length + emitted.length);
        for (uint32_t i = 0; i < emitted.length; i++) pairs.colliding_pairs.data[pairs.colliding_pairs.length++] = emitted.data[i];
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
        uint32_t pending = changes.destroy | changes.clear | changes.started | changes.stopped | changes.ends;
        while (pending != 0) {
            const uint32_t lane = bits::count_trailing_zeros(pending);
            const uint32_t mask = 1u << lane;
            const uint32_t slot = 32 * word + lane;
            pending &= pending - 1;
            if (changes.destroy & mask) {
                contacts::destroy_contact(contacts, world.bodies, world.islands, (int32_t)slot, world.events, false);
                continue;
            }
            if (changes.started & mask) islands::link_contact(world, (int32_t)slot);
            if ((changes.stopped | changes.clear) & mask) islands::unlink_contact(world.islands, contacts, (int32_t)slot);
            if (changes.clear & mask) contacts::clear_manifolds(world.events.contact_ends, contacts, contacts.contacts[slot], world.events, false);
            while (read < pairs.end_slots.length && pairs.end_slots[read] == slot) world.events.contact_ends.push(pairs.stale_ends[read++]);
        }
    }
    TUMBLE_ASSERT(read == pairs.stale_ends.length);
    pairs.stale_ends.length = 0;
    pairs.end_slots.length = 0;
}

void find_colliding_pairs(World &world, float speculative_contact_distance) {
    discover_pairs(world, speculative_contact_distance);
    add_found_pairs(world.pairs, world.contacts, world.bodies, world.constraints);
    sweep_pairs(world, speculative_contact_distance);
    apply_contact_changes(world);
}

}  // namespace pairs

TUMBLE_NAMESPACE_END
