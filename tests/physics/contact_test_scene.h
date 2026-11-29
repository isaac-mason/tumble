#pragma once

#include "test.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/rigid_body_step.h"
#include "tumble/physics/constraints/contact_constraints.h"
#include "tumble/physics/constraints/contact_solver.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/events.h"
#include "tumble/physics/pairs.h"
#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/dispatch.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/physics/world.h"

/** a world whose bodies never collide on their own (one layer, colliding with nothing): manifolds written and phases run by hand */
struct ContactScene {
    World *world;
    uint32_t layer;
    collections::Array<uint32_t> indices;
    ContactSolver solver;
    SolverBodies solver_bodies;
    collections::Span<SolverDelta> deltas;
};

constexpr float CONTACT_SCENE_DELTA_TIME = 1.0f / 60.0f;

inline ContactScene make_contact_scene() {
    dispatch::init();
    ContactScene scene = {};
    WorldSettings settings = world_settings::create();
    scene.layer = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    scene.world = world::create(settings);
    return scene;
}

inline void release_contact_scene(ContactScene &scene) {
    scene.indices.release();
    world::destroy(scene.world);
}

struct ContactBodySettings {
    float friction = 0.0f;
    float restitution = 0.0f;
    bool sensor = false;
};

/** a body with no damping; the shape is the body's to keep (the tests never free bodies one by one) */
inline RigidBody *add_contact_body(ContactScene &scene, Shape *shape, MotionType motion_type, const Float3 &position,
                                               const ContactBodySettings &body_settings = {}) {
    RigidBodySettings settings;
    settings.shape = shape;
    settings.object_layer = scene.layer;
    settings.motion_type = motion_type;
    settings.position = vec3f::load(position);
    settings.linear_damping = 0.0f;
    settings.angular_damping = 0.0f;
    settings.friction = body_settings.friction;
    settings.restitution = body_settings.restitution;
    settings.sensor = body_settings.sensor;
    return rigid_body::create(*scene.world, settings);
}

/** a manifold of world points (on a and on b alike, touching) with a unit normal from a to b */
inline ContactManifold touching_manifold(const Float3 *points, uint32_t num_points, const Float3 &normal, float penetration = 0.0f) {
    ContactManifold out = manifold::create();
    out.num_contact_points = num_points;
    out.world_space_normal = vec3f::load(normal);
    out.penetration_depth = penetration;
    for (uint32_t i = 0; i < num_points; i++) {
        out.relative_contact_points_on_a[i] = vec3f::load(points[i]);
        out.relative_contact_points_on_b[i] = vec3f::load(points[i]);
    }
    return out;
}

/** a new step: no constraints, no contact events, the stamps advanced */
inline void begin_contact_step(ContactScene &scene) {
    scene.world->contact_constraints.count = 0;
    scene.world->events.contacts_added.length = 0;
    scene.world->events.contacts_persisted.length = 0;
    scene.world->contacts.frame_stamp++;
    scene.world->bodies.step_stamp++;
}

/** the narrowphase's call for one manifold, through the pair's record (made on first use) */
inline bool add_contact(ContactScene &scene, RigidBody *body_a, RigidBody *body_b,
                        const ContactManifold &manifold) {
    int32_t record = pairs::find_pair_record(scene.world->pairs, *body_a, *body_b);
    if (record == pairs::INVALID_PAIR_KEY) record = pairs::add_pair_record(scene.world->pairs, *body_a, *body_b);
    return contact_constraints::add_contact_constraint(scene.world->contact_constraints, scene.world->contacts, scene.world->pairs, record, *body_a, *body_b,
                                                       manifold, scene.world->settings, scene.world->events, CONTACT_SCENE_DELTA_TIME,
                                                       scene.world->bodies.step_stamp);
}

/** every live constraint, in pool order */
inline const collections::Array<uint32_t> &all_contact_indices(ContactScene &scene) {
    scene.indices.length = 0;
    for (uint32_t i = 0; i < scene.world->contact_constraints.count; i++) scene.indices.push(i);
    return scene.indices;
}

/** every live constraint batched for the contact solver, with no body moved since the step began */
inline void begin_contact_solve(ContactScene &scene, Softness softness = softness::rigid()) {
    World &world = *scene.world;
    scene.deltas = temp_allocator::allocate_span<SolverDelta>(world.temp_allocator, world.bodies.active_body_count + 1);
    for (uint32_t i = 0; i < scene.deltas.length; i++) scene.deltas[i] = {vec3f::zero(), quatf::identity()};
    contact_solver::read_bodies(scene.solver_bodies, world.temp_allocator, world.bodies, world.contact_constraints);
    contact_solver::begin_colouring(scene.solver, world.temp_allocator, world.bodies);
    contact_solver::prepare(scene.solver, world.temp_allocator, world.contact_constraints, world.contacts, world.bodies, scene.solver_bodies,
                            all_contact_indices(scene), 1.0f, softness,
                            softness, world.settings.narrowphase.speculative_contact_distance);
}

inline void warm_start_contacts(ContactScene &scene) {
    for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) contact_solver::warm_start(scene.solver, group);
}

inline void push_contacts(ContactScene &scene, float inv_substep_time) {
    for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) {
        contact_solver::push(scene.solver, scene.deltas.data, group, inv_substep_time, scene.world->settings.solver.contact_push_max_velocity);
    }
}

inline void solve_contacts(ContactScene &scene, uint32_t iterations) {
    for (uint32_t i = 0; i < iterations; i++) {
        const float inv_h = 1.0f / CONTACT_SCENE_DELTA_TIME;
        push_contacts(scene, inv_h);
        for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) contact_solver::relax(scene.solver, scene.deltas.data, group, inv_h);
    }
}

/** the solver's impulses back into the constraints */
inline void end_contact_solve(ContactScene &scene) {
    contact_solver::store_impulses(scene.solver, scene.world->contact_constraints);
    contact_solver::release(scene.solver, scene.world->temp_allocator);
    contact_solver::release_bodies(scene.solver_bodies, scene.world->temp_allocator);
    temp_allocator::free_span(scene.world->temp_allocator, scene.deltas);
}

/** warm start, then `iterations` velocity iterations over every constraint, then the restitution pass */
inline void solve_contact_velocities(ContactScene &scene, uint32_t iterations) {
    begin_contact_solve(scene);
    warm_start_contacts(scene);
    solve_contacts(scene, iterations);
    for (uint32_t i = 0; i < scene.world->settings.solver.restitution_iterations; i++) {
        contact_solver::apply_restitution(scene.solver, scene.deltas.data, 1.0f / CONTACT_SCENE_DELTA_TIME,
                                          scene.world->settings.solver.min_velocity_for_restitution);
    }
    end_contact_solve(scene);
}

/** the impulses into the cache, which becomes the next step's read side */
inline void end_contact_step(ContactScene &scene) {
    contact_constraints::store_applied_impulses(scene.world->contact_constraints, scene.world->contacts);
    contacts::flip_manifold_cache(scene.world->contacts);
}
