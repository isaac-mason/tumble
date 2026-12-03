#include "tumble/physics/pairs.h"

#include "tumble/math/aabox.h"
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
static bool bodies_can_collide(const RigidBody &a, const RigidBody &b) {
    return a.collide_kinematic_vs_non_dynamic || b.collide_kinematic_vs_non_dynamic || a.motion_type == MotionType::DYNAMIC ||
           b.motion_type == MotionType::DYNAMIC || (a.motion_type == MotionType::KINEMATIC && b.sensor) || (b.motion_type == MotionType::KINEMATIC && a.sensor);
}

/**
 * the emission predicate for the sweep: whether a persistent contact emits an (active_body, other_body) narrowphase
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

static void stamp_pair_partners(Pairs &pairs, const Contacts &contacts, Bodies &bodies, const RigidBody &body) {
    if (++pairs.pair_discovery_stamp == 0) {
        // Clear marks from the previous cycle before reusing stamp 1. New bodies start unmarked at 0.
        for (uint32_t i = 0; i < bodies.pool.length; ++i) {
            if (bodies.sequences[i] != bodies::SLOT_FREE) bodies.pool[i]->pair_discovery_stamp = 0;
        }
        pairs.pair_discovery_stamp = 1;
    }
    int32_t key = body.head_pair_key;
    while (key != contacts::INVALID_CONTACT_KEY) {
        const int32_t side = contacts::edge_side(key);
        const Contacts::Contact &contact = contacts.contacts[(uint32_t)contacts::edge_contact(key)];
        bodies.pool[(uint32_t)contact.body_index[1 - side]]->pair_discovery_stamp = pairs.pair_discovery_stamp;
        key = contact.edges[side].next;
    }
}

static void add_found_pairs(Pairs &pairs, Contacts &contacts, const Layers &layers, Bodies &bodies, const Constraints &constraints) {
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
    // Sorted keys group each body's candidates and keep new contacts in deterministic order.
    uint32_t i = 0;
    while (i < count) {
        const uint32_t body_index = (uint32_t)(sorted[i] >> 32);
        RigidBody &body = *bodies.pool[body_index];
        uint32_t end = i + 1;
        while (end < count && (sorted[end] >> 32) == body_index) ++end;
        const bool stamped = end - i > 1;
        if (stamped) stamp_pair_partners(pairs, contacts, bodies, body);
        for (; i < end; ++i) {
            if (i > 0 && sorted[i] == sorted[i - 1]) continue;
            RigidBody &other = *bodies.pool[(uint32_t)sorted[i]];
            if (stamped ? other.pair_discovery_stamp == pairs.pair_discovery_stamp
                        : contacts::find_contact(contacts, body, other) != contacts::INVALID_CONTACT_KEY) continue;
            if (constraints::should_bodies_collide(constraints, body, other)) contacts::create_contact(contacts, body, other);
        }
    }
}

/** every pair the narrowphase consumes, the more active body first */
static void emit_colliding_pair(Pairs &pairs, const RigidBody &more_active, const RigidBody &less_active, int32_t contact_index) {
    pairs.colliding_pairs.push({more_active.index, less_active.index, contact_index});
}

/** the pairs of one body woken after the sweep */
static void emit_woken_body_pairs(Pairs &pairs, const Contacts &contacts, const Layers &layers, const Bodies &bodies,
                                  const RigidBody &body, float speculative_contact_distance) {
    if (body.broadphase_layer == -1) return;

    int32_t key = body.head_pair_key;
    while (key != contacts::INVALID_CONTACT_KEY) {
        const int32_t contact_index = contacts::edge_contact(key);
        const int32_t side = contacts::edge_side(key);
        const Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];
        key = contact.edges[side].next;
        const RigidBody &other = *bodies.pool[(uint32_t)contact.body_index[1 - side]];

        // the sweep's tests, the field compares first: most of a woken body's partners were awake at the sweep and
        // reported the pair then
        if (other.broadphase_layer == -1 || !should_report_pair(layers, body, other)) continue;
        if (overlaps_for_narrowphase(bodies, body, other, speculative_contact_distance)) {
            emit_colliding_pair(pairs, body, other, contact_index);
        }
    }
}

[[gnu::always_inline]] static inline void sweep_contact(Pairs &pairs, Contacts &contacts, const Broadphase &broadphase, const Layers &layers,
                                                        Bodies &bodies, float speculative_contact_distance, WorldEvents &events, int32_t contact_index) {
    const Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];

    RigidBody &body_a = *bodies.pool[(uint32_t)contact.body_index[0]];
    RigidBody &body_b = *bodies.pool[(uint32_t)contact.body_index[1]];

    if (!bodies::is_active(body_a) && !bodies::is_active(body_b) && !body_a.in_move_set &&
        !body_b.in_move_set && contact.manifold_count == 0) {
        return;
    }

    if (body_a.broadphase_layer == -1 || body_b.broadphase_layer == -1) {
        contacts::destroy_contact(contacts, bodies, contact_index, events, false);
        return;
    }

    const RigidBody &more_active = bodies::active_index(body_a) <= bodies::active_index(body_b) ? body_a : body_b;
    const RigidBody &less_active = &more_active == &body_a ? body_b : body_a;

    // the fat boxes hold the bodies' boxes, so boxes that overlap mean fat boxes that do; and fat boxes that overlapped when
    // the contact was last kept still do while neither body's fat box has changed, which moves the body
    const bool overlapping = overlaps_for_narrowphase(bodies, more_active, less_active, speculative_contact_distance);
    if (!overlapping && (body_a.in_move_set || body_b.in_move_set) && !fat_leaves_overlap(broadphase, body_a, body_b, speculative_contact_distance)) {
        contacts::destroy_contact(contacts, bodies, contact_index, events, false);
        return;
    }

    bool emitted = false;
    if (overlapping && should_report_pair(layers, more_active, less_active)) {
        emit_colliding_pair(pairs, more_active, less_active, contact_index);
        emitted = true;
    }

    if (!emitted && contact.manifold_count != 0) {
        contacts::clear_manifolds(contacts, contacts.contacts[(uint32_t)contact_index], events, false);
    }
}

static void sweep_body_contacts(Pairs &pairs, Contacts &contacts, const Broadphase &broadphase, const Layers &layers, Bodies &bodies,
                                float speculative_contact_distance, WorldEvents &events, uint32_t body_index) {
    if (bodies.sequences[body_index] == bodies::SLOT_FREE) return;
    int32_t key = bodies.pool[body_index]->head_pair_key;
    while (key != contacts::INVALID_CONTACT_KEY) {
        const int32_t contact_index = contacts::edge_contact(key);
        Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];
        key = contact.edges[contacts::edge_side(key)].next;
        if (contact.sweep_stamp == pairs.sweep_stamp) continue;
        contact.sweep_stamp = pairs.sweep_stamp;
        sweep_contact(pairs, contacts, broadphase, layers, bodies, speculative_contact_distance, events, contact_index);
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
    add_found_pairs(pairs, contacts, layers, bodies, constraints);

    // moved flags stay set through the sweep: the step-invariant skip below reads them. the discovery batch is consumed
    // (flags cleared, entries dequeued) after the sweep.
    const uint32_t discovered_count = moved.length;

    collections::Array<uint32_t> &deactivated = bodies.deactivated_body_indices;
    uint32_t swept_edge_count = 0;
    for (uint32_t i = 0; i < bodies::awake_count(bodies); i++) swept_edge_count += bodies::awake_body(bodies, i).pair_count;
    for (uint32_t i = 0; i < discovered_count; i++) swept_edge_count += bodies.pool[moved[i]]->pair_count;
    for (uint32_t i = 0; i < deactivated.length; i++) swept_edge_count += bodies.pool[deactivated[i]]->pair_count;
    if (swept_edge_count < contacts.contact_count) {
        pairs.sweep_stamp++;
        for (uint32_t i = 0; i < bodies::awake_count(bodies); i++) {
            sweep_body_contacts(pairs, contacts, broadphase, layers, bodies, speculative_contact_distance, events,
                               bodies::awake_sims(bodies)[i].body_index);
        }
        for (uint32_t i = 0; i < discovered_count; i++) {
            sweep_body_contacts(pairs, contacts, broadphase, layers, bodies, speculative_contact_distance, events, moved[i]);
        }
        for (uint32_t i = 0; i < deactivated.length; i++) {
            sweep_body_contacts(pairs, contacts, broadphase, layers, bodies, speculative_contact_distance, events, deactivated[i]);
        }
    } else {
        const uint32_t num_slots = contacts.contacts.length;
        for (uint32_t slot = 0; slot < num_slots; slot++) {
            if (contacts.contacts[slot].body_index[0] == contacts::INVALID_CONTACT_KEY) continue;
            sweep_contact(pairs, contacts, broadphase, layers, bodies, speculative_contact_distance, events, (int32_t)slot);
        }
    }
    deactivated.length = 0;

    // consume the move set: clear the discovery batch's flags and dequeue it
    for (uint32_t i = 0; i < discovered_count; i++) bodies.pool[moved[i]]->in_move_set = false;
    moved.length = 0;

    pairs.active_read_index = bodies::awake_count(bodies);
}

void find_woken_body_pairs(Pairs &pairs, const Contacts &contacts, const Layers &layers, Bodies &bodies, float speculative_contact_distance) {
    while (pairs.active_read_index < bodies::awake_count(bodies)) {
        const RigidBody &woken = bodies::awake_body(bodies, pairs.active_read_index++);
        emit_woken_body_pairs(pairs, contacts, layers, bodies, woken, speculative_contact_distance);
    }
}

}  // namespace pairs

TUMBLE_NAMESPACE_END
