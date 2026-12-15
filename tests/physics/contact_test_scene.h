#pragma once

#include "test.h"
#include "physics/event_log.h"
#include "physics/world_test_scene.h"
#include "tumble/math/quatf.h"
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
    ContactSolver solver;
};

constexpr float CONTACT_SCENE_DELTA_TIME = 1.0f / 60.0f;

inline ContactScene make_contact_scene() {
    dispatch::init();
    ContactScene scene = {};
    WorldSettings settings = world_settings::create();
    scene.layer = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    scene.world = world::create(settings);
    step_events(*scene.world);
    return scene;
}

inline void release_contact_scene(ContactScene &scene) {
    world::destroy(scene.world);
}

struct ContactBodySettings {
    float friction = 0.0f;
    float restitution = 0.0f;
    bool sensor = false;
};

/** a body with no damping; the shape is the body's to keep (the tests never free bodies one by one) */
inline BodyId add_contact_body(ContactScene &scene, Shape *shape, MotionType motion_type, const Float3 &position,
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

/** a new step: no constraints, no contact events, the stamp advanced */
inline void begin_contact_step(ContactScene &scene) {
    auto &rows = scene.world->contact_constraints.rows;
    for (uint32_t i = 0; i < rows.length; i++) scene.world->contacts.row_ranges[rows[i].contact_index].count = 0;
    rows.length = 0;
    scene.world->step_index++;
    scene.world->contacts.frame_stamp++;
}

/** the narrowphase's call for one manifold, through the pair's contact (made on first use) */
inline bool add_contact(ContactScene &scene, BodyId body_id_a, BodyId body_id_b, const ContactManifold &manifold,
                        const uint32_t *features = nullptr, const uint32_t *primitives = nullptr) {
    RigidBody *body_a = bodies::get(scene.world->bodies, body_id_a);
    RigidBody *body_b = bodies::get(scene.world->bodies, body_id_b);
    int32_t index = contacts::find_contact(scene.world->contacts, *body_a, *body_b);
    if (index == contacts::INVALID_CONTACT_KEY) index = contacts::create_contact(scene.world->contacts, *body_a, *body_b);
    PairManifold pair = {};
    vec3f::store(pair.normal, manifold.world_space_normal);
    pair.point_count = manifold.num_contact_points;
    pair.sub_shape_id_a = manifold.sub_shape_id_a;
    pair.sub_shape_id_b = manifold.sub_shape_id_b;
    PairPoint points[manifold::MAX_CONTACT_POINTS];
    for (uint32_t i = 0; i < manifold.num_contact_points; i++) {
        vec3f::store(points[i].on_a, manifold.relative_contact_points_on_a[i]);
        vec3f::store(points[i].on_b, manifold.relative_contact_points_on_b[i]);
        points[i].feature = features != nullptr ? features[i] : 0;
        points[i].primitive = primitives != nullptr ? primitives[i] : 0;
    }
    World &world = *scene.world;
    ContactOutput out;
    out.rows.swap(world.contact_constraints.rows);
    out.contact_begins.swap(world.events.contact_begins);
    const bool created = contact_constraints::add_pair_manifold(out, world.contact_constraints, world.contacts, world.bodies, index, *body_a, *body_b,
                                                                pair, points, manifold.base_offset, world.settings, world.events);
    out.rows.swap(world.contact_constraints.rows);
    out.contact_begins.swap(world.events.contact_begins);
    return created;
}

inline bool add_contact_from_cache(ContactScene &scene, int32_t contact_index) {
    World &world = *scene.world;
    const Contacts::Contact &contact = world.contacts.contacts[(uint32_t)contact_index];
    RigidBody &body_a = *world.bodies.pool[contact.body_index[0]];
    RigidBody &body_b = *world.bodies.pool[contact.body_index[1]];
    const BodySim &sim_a = bodies::sim(world.bodies, body_a);
    const BodySim &sim_b = bodies::sim(world.bodies, body_b);
    const Quatf turn_a = quatf::multiply(sim_a.quaternion, quatf::conjugate(sim_a.quaternion));
    const Quatf turn_b = quatf::multiply(sim_b.quaternion, quatf::conjugate(sim_b.quaternion));
    const Vec3f delta = vec3f::subtract(sim_b.center_of_mass_position, sim_a.center_of_mass_position);
    ContactOutput out;
    out.rows.swap(world.contact_constraints.rows);
    out.contact_begins.swap(world.events.contact_begins);
    bool created = false;
    for (uint32_t i = 0; i < contact.manifold_count; i++) {
        if (contacts::manifolds_of(world.contacts, contact)[i].point_count == 0) continue;
        created |= contact_constraints::add_contact_constraint_from_cache(out, world.contacts, world.bodies, body_a, body_b, contact_index,
                                                                         i, turn_a, turn_b, delta, world.events);
    }
    out.rows.swap(world.contact_constraints.rows);
    out.contact_begins.swap(world.events.contact_begins);
    return created;
}

/** every live constraint batched for the contact solver, with no body moved since the step began */
inline void begin_contact_solve(ContactScene &scene, Softness softness = softness::rigid()) {
    World &world = *scene.world;
    auto &rows = world.contact_constraints.rows;
    for (uint32_t first = 0, end; first < rows.length; first = end) {
        const uint32_t index = rows[first].contact_index;
        end = first + 1;
        while (end < rows.length && rows[end].contact_index == index) end++;
        contact_constraints::stamp_rows(rows, world.contacts, first, end);
        const auto &contact = world.contacts.contacts[index];
        if (!contact.touching) islands::link_contact(world, index);
        else if (constraint_graph::needs_regroup(world.contacts, index)) {
            constraint_graph::regroup_contact(world.islands.graph, world.contacts, index);
        }
    }
    for (uint32_t i = 0; i < world.contacts.contacts.length; i++) {
        if (world.contacts.contacts[i].touching && world.contacts.row_ranges[i].count == 0) islands::unlink_contact(world.islands, world.contacts, i);
    }
    contact_solver::reserve_states(world.bodies);
    contact_solver::prepare(scene.solver, world, 1.0f, softness, softness, world.settings.narrowphase.speculative_contact_distance);
    for (uint32_t i = 0; i < scene.solver.awake_count; i++) {
        body_state::clear_motion(scene.solver.states[i]);
        contact_solver::read_body(scene.solver.bodies[i], scene.solver.sims[i].motion, bodies::awake_body(world.bodies, i).motion_type);
    }
    contact_solver::fill_batches(scene.solver, 0, scene.solver.batches.length);
}

inline void warm_start_contacts(ContactScene &scene) {
    for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) contact_solver::warm_start(scene.solver, scene.solver.group_batch_start[group], scene.solver.group_batch_start[group + 1]);
}

inline void push_contacts(ContactScene &scene, float inv_substep_time) {
    for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) {
        contact_solver::push(scene.solver, scene.solver.group_batch_start[group], scene.solver.group_batch_start[group + 1], inv_substep_time,
                             scene.world->settings.solver.contact_push_max_velocity);
    }
}

inline void solve_contacts(ContactScene &scene, uint32_t iterations) {
    for (uint32_t i = 0; i < iterations; i++) {
        const float inv_h = 1.0f / CONTACT_SCENE_DELTA_TIME;
        push_contacts(scene, inv_h);
        for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) contact_solver::relax(scene.solver, scene.solver.group_batch_start[group], scene.solver.group_batch_start[group + 1], inv_h);
    }
}

/** the solver's impulses back into the constraints */
inline void end_contact_solve(ContactScene &scene) {
    contact_solver::store_impulses(scene.solver, scene.world->contact_constraints, scene.world->contacts, 0, scene.solver.batches.length);
    contact_solver::release(scene.solver, scene.world->temp_allocator);
}

/** warm start, then `iterations` velocity iterations over every constraint, then the restitution pass */
inline void solve_contact_velocities(ContactScene &scene, uint32_t iterations) {
    begin_contact_solve(scene);
    warm_start_contacts(scene);
    solve_contacts(scene, iterations);
    contact_solver::apply_restitution(scene.solver, 0, scene.solver.batches.length, scene.world->settings.solver.min_velocity_for_restitution);
    end_contact_solve(scene);
}

