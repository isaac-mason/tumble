#pragma once

#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/rigid_body_step.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/shapes/dispatch.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/physics/world.h"
#include "test.h"
#include "test_math.h"

/** a world whose bodies never collide (one layer, colliding with nothing), and a step that runs the solver phases by hand */
struct ConstraintScene {
    World *world;
    uint32_t layer;
    collections::Array<ConstraintId> ids;
};

inline ConstraintScene make_constraint_scene() {
    dispatch::init();
    ConstraintScene scene = {};
    WorldSettings settings = world_settings::create();
    scene.layer = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    scene.world = world::create(settings);
    return scene;
}

inline void release_constraint_scene(ConstraintScene &scene) {
    scene.ids.release();
    world::destroy(scene.world);
}

/** a sphere of radius 0.5 (mass 1000 * 4/3 pi 0.125, about 523.6), or a shapeless body when static */
inline BodyId add_body(ConstraintScene &scene, MotionType motion_type, const Float3 &position,
                                       const Float4 &quaternion = {0.0f, 0.0f, 0.0f, 1.0f}) {
    RigidBodySettings settings;
    settings.shape = motion_type == MotionType::STATIC ? nullptr : sphere::create({.radius = 0.5f});
    settings.object_layer = scene.layer;
    settings.motion_type = motion_type;
    settings.position = vec3f::load(position);
    settings.quaternion = quatf::load(quaternion);
    settings.linear_damping = 0.0f;
    settings.angular_damping = 0.0f;
    return rigid_body::create(*scene.world, settings);
}

/** turns the body by rotation, in world space: q = rotation * q */
inline void rotate_body(ConstraintScene &scene, BodyId body_id, Quatf rotation) {
    RigidBody *body = bodies::get(scene.world->bodies, body_id);
    body->quaternion = quatf::multiply(rotation, body->quaternion);
}

/** a world point on the body, given relative to its center of mass in body space */
inline Vec3f world_point(const ConstraintScene &scene, BodyId body_id, Vec3f local) {
    return vec3f::add(vec3f::transform_quat(local, rigid_body::get_quaternion(*scene.world, body_id)),
                      rigid_body::get_center_of_mass_position(*scene.world, body_id));
}

/** one soft step over scene.ids: prepared once, then the world's substeps, each integrating gravity, solving softly, moving and relaxing */
/** the active bodies' velocities by active index, then the still slot */
inline collections::Array<BodyState> read_body_states(const Bodies &bodies) {
    collections::Array<BodyState> states = {};
    for (uint32_t i = 0; i < bodies.active_body_count; i++) {
        const MotionProperties &motion_properties = bodies.pool[bodies.active_body_indices[i]]->motion_properties;
        states.push({motion_properties.linear_velocity, motion_properties.angular_velocity, vec3f::zero(), quatf::identity()});
    }
    states.push({vec3f::zero(), vec3f::zero(), vec3f::zero(), quatf::identity()});
    return states;
}

inline void write_body_states(Bodies &bodies, collections::Array<BodyState> &states) {
    for (uint32_t i = 0; i < bodies.active_body_count; i++) {
        MotionProperties &motion_properties = bodies.pool[bodies.active_body_indices[i]]->motion_properties;
        motion_properties.linear_velocity = states[i].linear_velocity;
        motion_properties.angular_velocity = states[i].angular_velocity;
    }
    states.release();
}

inline void step_constraint_scene(ConstraintScene &scene, float delta_time, Vec3f gravity) {
    Bodies &bodies = scene.world->bodies;
    Constraints &constraints = scene.world->constraints;
    const WorldSettings::Solver &solver = scene.world->settings.solver;
    const uint32_t substeps = solver.substeps > 0 ? solver.substeps : 1;
    const float substep_time = delta_time / (float)substeps;

    constraints::update_sleeping(constraints, bodies);
    bodies.step_stamp++;
    collections::Array<BodyState> states = read_body_states(bodies);
    const JointContext context = {states.data, bodies.active_body_count, bodies.step_stamp, substep_time, 1.0f / substep_time, solver.warm_starting};
    constraints::prepare_joints(constraints, bodies, scene.ids, context);
    const auto velocities_of = [&](RigidBody *body) -> BodyState & { return states[body->active_index]; };

    for (uint32_t substep = 0; substep < substeps; substep++) {
        bodies.step_stamp++;
        for (uint32_t i = 0; i < bodies.pool.length; i++) {
            RigidBody *body = bodies.pool[i];
            if (body == nullptr || body->motion_type != MotionType::DYNAMIC) continue;
            if (body->active_index == sleep::INACTIVE_BODY_INDEX) continue;
            Vec3f &velocity = velocities_of(body).linear_velocity;
            velocity = vec3f::scale_and_add(velocity, gravity, substep_time);
        }

        constraints::warm_start_joints(constraints, scene.ids, context);
        constraints::solve_joints(constraints, scene.ids, context, true);

        for (uint32_t i = 0; i < bodies.pool.length; i++) {
            RigidBody *body = bodies.pool[i];
            if (body == nullptr || body->motion_type == MotionType::STATIC) continue;
            if (body->active_index == sleep::INACTIVE_BODY_INDEX) continue;
            BodyState &state = velocities_of(body);
            const Vec3f displacement = vec3f::scale(state.linear_velocity, substep_time);
            const Vec3f rotation_vector = vec3f::scale(state.angular_velocity, substep_time);
            const float angle = vec3f::length(rotation_vector);
            if (angle > 1e-6f) {
                const Quatf rotation = quatf::set_axis_angle(vec3f::scale(rotation_vector, 1.0f / angle), angle);
                body->quaternion = quatf::normalize(quatf::multiply(rotation, body->quaternion));
                state.rotation = quatf::normalize(quatf::multiply(rotation, state.rotation));
            }
            rigid_body_step::add_position_step(body, displacement);
            state.position = vec3f::add(state.position, displacement);
        }

        constraints::solve_joints(constraints, scene.ids, context, false);
    }

    for (uint32_t i = 0; i < bodies.pool.length; i++) {
        RigidBody *body = bodies.pool[i];
        if (body != nullptr && body->motion_type != MotionType::STATIC) rigid_body_step::derive_transform(body);
    }
    write_body_states(bodies, states);
}

/** the joint prepared at the bodies' current poses, as a step's start prepares it */
inline void prepare_joint(ConstraintScene &scene, ConstraintId id) {
    Bodies &bodies = scene.world->bodies;
    collections::Array<BodyState> states = read_body_states(bodies);
    bodies.step_stamp++;
    const JointContext context = {states.data, bodies.active_body_count, bodies.step_stamp, 1.0f / 60.0f, 60.0f, true};
    constraints::prepare_joints(scene.world->constraints, bodies, {&id, 1}, context);
    write_body_states(bodies, states);
}

/** prepared, warm started and relaxed `iterations` times with no motion between, as velocity solves alone */
inline void solve_joint_velocities(ConstraintScene &scene, ConstraintId id, uint32_t iterations) {
    Bodies &bodies = scene.world->bodies;
    collections::Array<BodyState> states = read_body_states(bodies);
    bodies.step_stamp++;
    const JointContext context = {states.data, bodies.active_body_count, bodies.step_stamp, 1.0f / 60.0f, 60.0f, true};
    constraints::prepare_joints(scene.world->constraints, bodies, {&id, 1}, context);
    constraints::warm_start_joints(scene.world->constraints, {&id, 1}, context);
    for (uint32_t i = 0; i < iterations; i++) constraints::solve_joints(scene.world->constraints, {&id, 1}, context, false);
    write_body_states(bodies, states);
}
