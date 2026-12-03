#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/broadphase/broadphase.h"
#include "tumble/physics/ccd.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/constraints/contact_constraints.h"
#include "tumble/physics/contact_pairs.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/events.h"
#include "tumble/physics/islands.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/pairs.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/world_settings.h"
#include "tumble/util/temp_allocator.h"

TUMBLE_NAMESPACE_BEGIN

struct NarrowphaseScratch {
    static constexpr uint32_t MAX_REDUCTION_MANIFOLDS = 32;
    static constexpr uint32_t INLINE_MANIFOLDS = 4;
    ContactManifold manifolds[INLINE_MANIFOLDS];
    /** Additional groups, kept for the next body pair and released with the world. */
    collections::Array<ContactManifold> overflow_manifolds;
    Vec3f first_world_space_normals[MAX_REDUCTION_MANIFOLDS];
    ContactManifold temp_manifold;
    /** room for a convex pair's scaled polytopes */
    PolytopeScratch polytopes[2];
};

struct World {
    /** owned: the layers are released with the world */
    WorldSettings settings;
    Broadphase broadphase;
    Pairs pairs;
    Bodies bodies;
    ContactConstraints contact_constraints;
    Constraints constraints;
    Contacts contacts;
    /**
     * the contact pairs a user observes, keyed by their sides, not by the contacts above, whose identities are not those
     * pairs: a ccd contact reports a contact the narrowphase already reported this step, and a pair is added or persisted
     * by whether it was there last step
     */
    ContactPairs contact_pairs;
    Islands islands;
    CCD ccd;
    NarrowphaseScratch narrowphase_scratch;
    TempAllocator temp_allocator;
    WorldEvents events;
    /** steps begun, this one included */
    uint32_t step_index;
    /** the step in flight */
    float delta_time;
    /** the step before's, for the warm start ratio */
    float previous_time_step;
};

namespace world {

/** a world over a copy of the settings, which stay the caller's */
World *create(const WorldSettings &settings);
/** frees every body, constraint, contact and buffer, then the world */
void destroy(World *world);

/**
 * the surfaces material ids name: a shape's or a triangle's material id picks materials[id] for its side of a contact,
 * in place of the body's friction and restitution; an id past the end, or -1, takes the body's. replaces the table
 */
void set_materials(World &world, const WorldMaterial *materials, uint32_t count);

/** one step: the contact listener, if any, hears its pairs and contacts as it runs */
void step(World &world, float delta_time);

/** how many bodies are on the active list: the dynamic and kinematic bodies awake, which the next step simulates */
inline uint32_t get_num_active_bodies(const World &world) { return bodies::awake_count(world.bodies); }

/**
 * the body at a place in the active list, below get_num_active_bodies, in no particular order. valid until the list next
 * changes, which a step, a body added or removed, or a body woken or put to sleep can do
 */
inline BodyId get_active_body(const World &world, uint32_t position) { return bodies::awake_body(world.bodies, position).id; }

/** told of the pairs and contacts of every step from now on; null for none. the listener stays the caller's */
inline void set_contact_listener(World &world, ContactListener *listener) { world.events.listener = listener; }

/** told of every body joining or leaving the active list from now on; null for none. the listener stays the caller's */
inline void set_body_activation_listener(World &world, BodyActivationListener *listener) {
    world.bodies.activation_listener = listener;
}

}  // namespace world

TUMBLE_NAMESPACE_END
