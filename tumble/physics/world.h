#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/broadphase/broadphase.h"
#include "tumble/physics/ccd.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/constraints/contact_constraints.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/events.h"
#include "tumble/physics/islands.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/pairs.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/worker.h"
#include "tumble/physics/world_settings.h"
#include "tumble/util/temp_allocator.h"

TUMBLE_NAMESPACE_BEGIN

struct StepProfile {
    uint64_t begin;
    uint64_t pair_discovery;
    uint64_t add_found_pairs;
    uint64_t pair_sweep;
    uint64_t collide;
    uint64_t contact_states_islands;
    uint64_t solve_prepare;
    uint64_t solve_substeps;
    uint64_t restitution_store;
    uint64_t finish_positions;
    uint64_t ccd_find;
    uint64_t ccd_sort_resolve;
    uint64_t ccd_finish;
    uint64_t sleep_islands;
    uint64_t total;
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
    Islands islands;
    CCD ccd;
    /** the workers the collide runs on, its pairs in a contiguous range each; the ccd and the woken contacts run on the first */
    collections::Array<WorkerContext> workers;
    TempAllocator temp_allocator;
    WorldEvents events;
    /** steps begun, this one included */
    uint32_t step_index;
    /** the step in flight */
    float delta_time;
    /** the step before's, for the warm start ratio */
    float previous_time_step;
    bool stepping = false;
    StepProfile profile = {};
    TempAllocator split_allocator;
};

namespace world {

inline bool is_stepping(const World &world) { return __atomic_load_n(&world.stepping, __ATOMIC_RELAXED); }

inline const StepProfile &get_profile(const World &world) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    return world.profile;
}

/** a world over a copy of the settings, which stay the caller's */
World *create(const WorldSettings &settings);
/** frees every body, constraint, contact and buffer, then the world */
void destroy(World *world);

/**
 * the surfaces material ids name: a shape's or a triangle's material id picks materials[id] for its side of a contact,
 * in place of the body's friction and restitution; an id past the end, or -1, takes the body's. replaces the table
 */
void set_materials(World &world, const WorldMaterial *materials, uint32_t count);

/**
 * the workers the step spreads its work over, in place of the settings' worker_count. the collide takes `count` workers' ranges
 * of the pairs, run one after the other on this thread when the settings have no task system: the results are those of one
 * worker
 */
void set_worker_count(World &world, uint32_t count);

/** one step: the contact listener, if any, hears its pairs and contacts as it runs */
void step(World &world, float delta_time);

/** how many bodies are on the active list: the dynamic and kinematic bodies awake, which the next step simulates */
inline uint32_t get_num_active_bodies(const World &world) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    return bodies::awake_count(world.bodies);
}

/**
 * the body at a place in the active list, below get_num_active_bodies, in no particular order. valid until the list next
 * changes, which a step, a body added or removed, or a body woken or put to sleep can do
 */
inline BodyId get_active_body(const World &world, uint32_t position) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    return bodies::awake_body(world.bodies, position).id;
}

/** the manifolds of bodies observing contacts that began touching in the last step, until the next */
inline collections::Span<const ContactBeginEvent> contact_begin_events(const World &world) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    return world.events.contact_begins;
}

/**
 * the manifolds that began in an earlier step and ended in the last step, or since the step before it, until the next
 * step: a removed body's manifolds are in the step after it was removed
 */
inline collections::Span<const ContactEndEvent> contact_end_events(const World &world) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    return world.events.contact_ends;
}

/** told of the pairs and contacts of every step from now on; null for none. the listener stays the caller's */
inline void set_contact_listener(World &world, ContactListener *listener) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    world.events.listener = listener;
}

/** told of every body joining or leaving the active list from now on; null for none. the listener stays the caller's */
inline void set_body_activation_listener(World &world, BodyActivationListener *listener) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    world.bodies.activation_listener = listener;
}

}  // namespace world

TUMBLE_NAMESPACE_END
