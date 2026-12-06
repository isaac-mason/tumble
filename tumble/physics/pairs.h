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
struct Constraints;

// the persistent overlapping pairs: the move set's discovery of them and the sweep that keeps them, over the world's contacts

/** what the sweep reads of a body, packed apart from the body */
struct SweepBody {
    alignas(16) Float3 aabb_min;
    float convex_reach;
    alignas(16) Float3 aabb_max;
    uint32_t active_index;
    alignas(16) Float3 position;
    /** pairs::SweepBodyFlags */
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
    /** the fewest bodies in the move set for which the discovery splits its walks over the workers */
    uint32_t discover_min_moved;
    /** the fewest bodies of a range of the sweep bodies' building, and contact slots of a range of the sweep's classifying */
    uint32_t records_min_range;
    uint32_t sweep_min_range;
    /** the current sweep's; a contact it has visited has it as its sweep_stamp */
    uint32_t sweep_stamp;
    /** the pairs the planning of a discovery found itself, before its walks do */
    collections::Array<uint32_t> found_pairs;
    /** the discovery's walks, and the parts of the walks it splits */
    collections::Array<PairWalk> walks;
    collections::Array<PairWalk> walk_parts;
    collections::Array<uint64_t> new_pair_keys;
    collections::Array<uint64_t> new_pair_scratch;
    /** the move set: bodies whose fat leaf changed, awaiting pair discovery; deduped by the body's in_move_set */
    collections::Array<uint32_t> moved;
    /** each body's SweepBody, by body index, for a sweep over every contact */
    collections::Array<SweepBody> sweep_bodies;
    /** the step before's sweep went over every contact, so the discovery of this step builds the sweep bodies with its walks */
    bool sweeps_by_slot;
    /** the discovery built this step's sweep bodies */
    bool sweep_bodies_built;
    /** the contacts this step's narrowphase made constraints in against a sleeping dynamic body, in narrowphase order */
    collections::Array<int32_t> wake_contacts;
    /** the contacts between dynamic bodies that began or stopped making constraints this step, in narrowphase order */
    collections::Array<int32_t> touch_changes;
};

namespace pairs {

enum SweepBodyFlags : uint32_t {
    SWEEP_BODY_MOVED = 1u << 0,
    SWEEP_BODY_OUT_OF_BROADPHASE = 1u << 1,
    SWEEP_BODY_DYNAMIC = 1u << 2,
    SWEEP_BODY_KINEMATIC = 1u << 3,
    SWEEP_BODY_SENSOR = 1u << 4,
    SWEEP_BODY_COLLIDES_KINEMATIC_VS_NON_DYNAMIC = 1u << 5,
};

constexpr uint32_t DISCOVER_MIN_MOVED = 1024;
constexpr uint32_t RECORDS_MIN_RANGE = 1024;
constexpr uint32_t SWEEP_MIN_RANGE = 16384;

Pairs create();

/** adds a body to the move set once, so the next find_colliding_pairs discovers its pairs */
void mark_moved(Pairs &pairs, RigidBody &body);

/** the moved bodies' overlaps found in the trees, the colliding pairs emptied */
void discover_pairs(World &world, float speculative_contact_distance);
/** a contact for each found pair that has none, may collide and is not kept apart by a constraint, in key order */
void add_found_pairs(Pairs &pairs, Contacts &contacts, Bodies &bodies, const Constraints &constraints);
/** every live contact whose bodies still overlap emitted to colliding_pairs, the rest dropped or kept as find_colliding_pairs says */
void sweep_pairs(World &world, float speculative_contact_distance);
void sweep_pairs(Pairs &pairs, Contacts &contacts, Broadphase &broadphase, const Layers &layers, Bodies &bodies, Islands &islands,
                 float speculative_contact_distance, WorldEvents &events);

/**
 * the move set queries the trees with its fat leaves expanded by the speculative distance and makes contacts for the new pairs,
 * none for bodies a constraint keeps apart; then every live contact whose bodies still overlap is emitted to colliding_pairs. the contacts it drops, and the ones it
 * keeps but does not emit, lose their manifolds,
 * except those between overlapping bodies that neither run, which keep them for the wake
 */
void find_colliding_pairs(World &world, float speculative_contact_distance);

}  // namespace pairs

TUMBLE_NAMESPACE_END
