#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/broadphase/broadphase.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/events.h"
#include "tumble/physics/layers.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct World;

struct SweepBody {
    alignas(16) Float3 aabb_min;
    float convex_reach;
    alignas(16) Float3 aabb_max;
    uint32_t body_index;
    alignas(16) Float3 position;
    uint32_t flags;
    uint32_t collision_groups;
    uint32_t collision_mask;
    uint32_t object_layer;
    uint32_t shape_type_index;
};

struct Pairs {
    /** this step's narrowphase input: the more active body first, and the contact */
    struct CollidingPair {
        uint32_t body_index_a;
        uint32_t body_index_b;
        int32_t contact_index;
    };

    collections::Array<CollidingPair> colliding_pairs;
    /** the discovery's walks, and the parts of the walks it splits */
    collections::Array<PairWalk> walks;
    collections::Array<PairWalk> walk_parts;
    collections::Array<uint64_t> new_pair_keys;
    collections::Array<uint64_t> new_pair_scratch;
    /** the move set: bodies whose fat leaf changed, awaiting pair discovery; deduped by the body's in_move_set */
    collections::Array<uint32_t> moved;
    struct ContactChanges {
        uint32_t destroy;
        uint32_t clear;
        uint32_t started;
        uint32_t stopped;
        uint32_t ends;
    };
    collections::Array<SweepBody> sweep_bodies;
    collections::Array<uint32_t> awake_words;
    collections::Array<ContactChanges> changes;
    collections::Array<ContactEndEvent> stale_ends;
    collections::Array<uint32_t> end_slots;
    /** the contacts this step's narrowphase made constraints in against a sleeping dynamic body, in narrowphase order */
    collections::Array<int32_t> wake_contacts;
};

namespace pairs {

Pairs create();

/** adds a body to the move set once, so the next find_colliding_pairs discovers its pairs */
void mark_moved(Pairs &pairs, RigidBody &body);
void rediscover(World &world, RigidBody &body);
bool can_collide(const World &world, const RigidBody &a, const RigidBody &b);

/** the moved bodies' overlaps found in the trees, the colliding pairs emptied */
void discover_pairs(World &world, float speculative_contact_distance);
/** a contact for each found pair that has none, may collide and is not kept apart by a constraint, in key order */
void add_found_pairs(Pairs &pairs, Contacts &contacts, Bodies &bodies);
void sweep_pairs(World &world, float speculative_contact_distance);
void apply_contact_changes(World &world);

/**
 * the move set queries the trees with its fat leaves expanded by the speculative distance and makes contacts for the new pairs,
 * none for bodies a constraint keeps apart; then every live contact whose bodies still overlap is emitted to colliding_pairs. the contacts it drops, and the ones it
 * keeps but does not emit, lose their manifolds,
 * except those between overlapping bodies that neither run, which keep them for the wake
 */
void find_colliding_pairs(World &world, float speculative_contact_distance);

}  // namespace pairs

TUMBLE_NAMESPACE_END
