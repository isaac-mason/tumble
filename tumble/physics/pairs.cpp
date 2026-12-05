#include "tumble/physics/pairs.h"

#include "tumble/math/aabox.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/filter.h"
#include "tumble/physics/islands.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace pairs {


Pairs create() {
    Pairs pairs = {};
    return pairs;
}

void mark_moved(Pairs &pairs, RigidBody &body) {
    if (body.in_move_set) return;
    pairs.moved.push(body.index);
    body.in_move_set = true;
}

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
static bool should_report_pair(const Layers &layers, const SweepBody &active_body, const SweepBody &other_body) {
    // self-collision + deduplication: report only when the active body's place in the awake set is before the other's.
    // sleeping and static bodies have INACTIVE_BODY_INDEX (the max value), so an active body always reports pairs with
    // them; two active bodies report exactly once. bodies are woken only after the narrowphase, so the awake set is frozen
    // while querying.
    if (active_body.active_index >= other_body.active_index) return false;

    // motion type / sensor gate
    if (!bodies_can_collide(active_body.flags, other_body.flags)) return false;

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

static void add_found_pairs(Pairs &pairs, Contacts &contacts, const Layers &layers, Bodies &bodies, const Constraints &constraints) {
    collections::Array<uint32_t> &found = pairs.found_pairs;
    collections::Array<uint64_t> &keys = pairs.new_pair_keys;
    keys.length = 0;
    for (uint32_t i = 0; i < found.length; i += 2) {
        const BodyPairKey key = contacts::pair_key(found[i], found[i + 1]);
        if (contacts.pair_contacts.get(key) != nullptr) continue;
        const RigidBody &body = *bodies.pool[found[i]];
        const RigidBody &other = *bodies.pool[found[i + 1]];
        if (!bodies_can_collide(collide_flags(body), collide_flags(other))) continue;
        if (!layers::object_layer_collides_with_object_layer(layers, body.object_layer, other.object_layer)) continue;
        keys.push(key.value);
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
    // Sorted keys keep new contacts in deterministic order.
    for (uint32_t i = 0; i < count; ++i) {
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

static bool out_of_reach(const SweepBody &body_a, const SweepBody &body_b, float speculative_contact_distance) {
    if (body_a.convex_reach < 0.0f || body_b.convex_reach < 0.0f) return false;
    if (shapes::pair_table[body_a.shape_type_index][body_b.shape_type_index] != convex::collide_pair_convex_vs_convex) return false;
    const float distance = (body_a.flags | body_b.flags) & SWEEP_BODY_SENSOR ? 0.0f : speculative_contact_distance;
    const float reach = body_a.convex_reach + body_b.convex_reach + distance;
    return vec3f::squared_length(vec3f::subtract(vec3f::load(body_b.position), vec3f::load(body_a.position))) > reach * reach;
}

[[gnu::always_inline]] static inline void sweep_contact(Pairs &pairs, Contacts &contacts, const Broadphase &broadphase, const Layers &layers,
                                                        Bodies &bodies, Islands &islands, float speculative_contact_distance, WorldEvents &events,
                                                        int32_t contact_index, uint64_t contact_bodies, const SweepBody &body_a, const SweepBody &body_b, bool cull_far) {
    const uint32_t index_a = (uint32_t)contact_bodies;
    const uint32_t index_b = (uint32_t)(contact_bodies >> 32);
    const bool active_a = body_a.active_index != sleep::INACTIVE_BODY_INDEX;
    const bool active_b = body_b.active_index != sleep::INACTIVE_BODY_INDEX;
    const bool moved = ((body_a.flags | body_b.flags) & SWEEP_BODY_MOVED) != 0;

    // a contact between bodies that neither run nor moved keeps its manifolds: a sleeping body's contacts are solved from
    // them the step it wakes
    if (!active_a && !active_b && !moved) return;

    if ((body_a.flags | body_b.flags) & SWEEP_BODY_OUT_OF_BROADPHASE) {
        contacts::destroy_contact(contacts, bodies, islands, contact_index, events, false);
        return;
    }

    const bool a_leads = body_a.active_index <= body_b.active_index;
    const SweepBody &more_active = a_leads ? body_a : body_b;
    const SweepBody &less_active = a_leads ? body_b : body_a;

    // the fat boxes hold the bodies' boxes, so boxes that overlap mean fat boxes that do; and fat boxes that overlapped when
    // the contact was last kept still do while neither body's fat box has changed, which moves the body
    const AABox more_box = {vec3f::load(more_active.aabb_min), vec3f::load(more_active.aabb_max)};
    const AABox less_box = {vec3f::load(less_active.aabb_min), vec3f::load(less_active.aabb_max)};
    const bool overlapping = aabox::intersects(aabox::expand_by_margin(more_box, speculative_contact_distance), less_box);
    if (!overlapping && moved && !fat_leaves_overlap(broadphase, *bodies.pool[index_a], *bodies.pool[index_b], speculative_contact_distance)) {
        contacts::destroy_contact(contacts, bodies, islands, contact_index, events, false);
        return;
    }

    const bool reported = overlapping && should_report_pair(layers, more_active, less_active);
    const bool beyond_reach = reported && cull_far && !contacts.contact_has_manifolds[(uint32_t)contact_index] && out_of_reach(body_a, body_b, speculative_contact_distance);
    if (reported && !beyond_reach) emit_colliding_pair(pairs, a_leads ? index_a : index_b, a_leads ? index_b : index_a, contact_index);

    // bodies that overlap and neither run keep their manifolds even when one moved
    const bool kept_asleep = overlapping && !active_a && !active_b;
    if (!reported && !kept_asleep) {
        islands::unlink_contact(islands, contacts, contact_index);
        Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];
        if (contact.manifold_count != 0) contacts::clear_manifolds(contacts, contact, events, false);
    }
}

static void sweep_contact(Pairs &pairs, Contacts &contacts, const Broadphase &broadphase, const Layers &layers, Bodies &bodies,
                          Islands &islands, float speculative_contact_distance, WorldEvents &events, int32_t contact_index, bool cull_far) {
    const uint64_t contact_bodies = contacts.contact_bodies[(uint32_t)contact_index];
    const SweepBody body_a = sweep_body(bodies, *bodies.pool[(uint32_t)contact_bodies]);
    const SweepBody body_b = sweep_body(bodies, *bodies.pool[(uint32_t)(contact_bodies >> 32)]);
    sweep_contact(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events, contact_index, contact_bodies, body_a, body_b, cull_far);
}

static void sweep_body_contacts(Pairs &pairs, Contacts &contacts, const Broadphase &broadphase, const Layers &layers, Bodies &bodies,
                                Islands &islands, float speculative_contact_distance, WorldEvents &events, uint32_t body_index, bool cull_far) {
    if (bodies.sequences[body_index] == bodies::SLOT_FREE) return;
    int32_t key = bodies.pool[body_index]->head_pair_key;
    while (key != contacts::INVALID_CONTACT_KEY) {
        const int32_t contact_index = contacts::edge_contact(key);
        Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];
        key = contact.edges[contacts::edge_side(key)].next;
        if (contact.sweep_stamp == pairs.sweep_stamp) continue;
        contact.sweep_stamp = pairs.sweep_stamp;
        sweep_contact(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events, contact_index, cull_far);
    }
}

void find_colliding_pairs(Pairs &pairs, Contacts &contacts, Broadphase &broadphase, const Layers &layers,
                          Bodies &bodies, Islands &islands, const Constraints &constraints, float speculative_contact_distance,
                          WorldEvents &events) {
    pairs.colliding_pairs.length = 0;

    collections::Array<uint32_t> &moved = pairs.moved;
    collections::Array<uint32_t> &found = pairs.found_pairs;
    found.length = 0;
    const uint32_t tree_count = broadphase.trees.length;
    const uint32_t layer_count = broadphase.layer_count;
    for (uint32_t layer_a = 0; layer_a < layer_count; layer_a++) {
        for (uint32_t layer_b = layer_a; layer_b < layer_count; layer_b++) {
            if (!layers::broadphase_layer_collides_with_broadphase_layer(layers, layer_a, layer_b)) continue;
            if (layer_a == layer_b) {
                quad_tree::find_moved_pairs(broadphase.trees[layer_a], speculative_contact_distance, found);
            } else {
                quad_tree::find_moved_pairs(broadphase.trees[layer_a], broadphase.trees[layer_b], speculative_contact_distance, found);
                quad_tree::find_moved_pairs(broadphase.trees[layer_b], broadphase.trees[broadphase::static_tree_index(broadphase, layer_a)],
                                            speculative_contact_distance, found);
            }
            quad_tree::find_moved_pairs(broadphase.trees[layer_a], broadphase.trees[broadphase::static_tree_index(broadphase, layer_b)],
                                        speculative_contact_distance, found);
        }
    }
    for (uint32_t i = 0; i < tree_count; i++) quad_tree::clear_moved(broadphase.trees[i]);
    add_found_pairs(pairs, contacts, layers, bodies, constraints);

    // moved flags stay set through the sweep: the step-invariant skip below reads them. the discovery batch is consumed
    // (flags cleared, entries dequeued) after the sweep.
    const uint32_t discovered_count = moved.length;
    const bool cull_far = events.listener == nullptr || events.listener->on_body_pair_validate == nullptr;

    collections::Array<uint32_t> &deactivated = bodies.deactivated_body_indices;
    uint32_t swept_edge_count = 0;
    for (uint32_t i = 0; i < bodies::awake_count(bodies); i++) swept_edge_count += bodies::awake_body(bodies, i).pair_count;
    for (uint32_t i = 0; i < discovered_count; i++) swept_edge_count += bodies.pool[moved[i]]->pair_count;
    for (uint32_t i = 0; i < deactivated.length; i++) swept_edge_count += bodies.pool[deactivated[i]]->pair_count;
    if (swept_edge_count < contacts.contact_count) {
        pairs.sweep_stamp++;
        for (uint32_t i = 0; i < bodies::awake_count(bodies); i++) {
            sweep_body_contacts(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events,
                               bodies::awake_sims(bodies)[i].body_index, cull_far);
        }
        for (uint32_t i = 0; i < discovered_count; i++) {
            sweep_body_contacts(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events, moved[i], cull_far);
        }
        for (uint32_t i = 0; i < deactivated.length; i++) {
            sweep_body_contacts(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events, deactivated[i], cull_far);
        }
    } else {
        const uint32_t num_slots = contacts.contacts.length;
        const uint64_t *contact_bodies = contacts.contact_bodies.data;
        if (bodies.pool.length <= num_slots) {
            collections::Array<SweepBody> &records = pairs.sweep_bodies;
            records.reserve(bodies.pool.length);
            records.length = bodies.pool.length;
            for (uint32_t i = 0; i < bodies.pool.length; i++) {
                if (bodies.sequences[i] != bodies::SLOT_FREE) records[i] = sweep_body(bodies, *bodies.pool[i]);
            }
            for (uint32_t slot = 0; slot < num_slots; slot++) {
                if (slot + 8 < num_slots && contact_bodies[slot + 8] != contacts::FREE_CONTACT_BODIES) {
                    __builtin_prefetch(&records[(uint32_t)contact_bodies[slot + 8]]);
                    __builtin_prefetch(&records[(uint32_t)(contact_bodies[slot + 8] >> 32)]);
                }
                const uint64_t pair = contact_bodies[slot];
                if (pair == contacts::FREE_CONTACT_BODIES) continue;
                sweep_contact(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events, (int32_t)slot, pair,
                              records[(uint32_t)pair], records[(uint32_t)(pair >> 32)], cull_far);
            }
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
                sweep_contact(pairs, contacts, broadphase, layers, bodies, islands, speculative_contact_distance, events, (int32_t)slot, cull_far);
            }
        }
    }
    deactivated.length = 0;

    // consume the move set: clear the discovery batch's flags and dequeue it
    for (uint32_t i = 0; i < discovered_count; i++) bodies.pool[moved[i]]->in_move_set = false;
    moved.length = 0;
}

}  // namespace pairs

TUMBLE_NAMESPACE_END
