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
inline RigidBody *add_body(ConstraintScene &scene, MotionType motion_type, const Float3 &position,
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
inline void rotate_body(RigidBody *body, Quatf rotation) {
    body->quaternion = quatf::multiply(rotation, body->quaternion);
}

/** a world point on the body, given relative to its center of mass in body space */
inline Vec3f world_point(const RigidBody *body, Vec3f local) {
    return vec3f::add(vec3f::transform_quat(local, body->quaternion), body->center_of_mass_position);
}

/** one soft step over scene.ids: prepared once, then the world's substeps, each integrating gravity, solving softly, moving and relaxing */
inline void step_constraint_scene(ConstraintScene &scene, float delta_time, Vec3f gravity) {
    Bodies &bodies = scene.world->bodies;
    Constraints &constraints = scene.world->constraints;
    const WorldSettings::Solver &solver = scene.world->settings.solver;
    const uint32_t substeps = solver.substeps > 0 ? solver.substeps : 1;
    const float substep_time = delta_time / (float)substeps;
    const Softness soft = softness::make(solver.joint_hertz, solver.joint_damping_ratio, substep_time);

    constraints::update_sleeping(constraints, bodies);
    bodies.step_stamp++;
    collections::Array<SolverDelta> deltas = {};
    for (uint32_t i = 0; i <= bodies.active_body_count; i++) deltas.push({vec3f::zero(), quatf::identity()});
    const JointContext context = {deltas.data, bodies.active_body_count, bodies.step_stamp, substep_time, 1.0f / substep_time, solver.warm_starting};
    constraints::prepare_joints(constraints, bodies, scene.ids, context);

    for (uint32_t substep = 0; substep < substeps; substep++) {
        bodies.step_stamp++;
        for (uint32_t i = 0; i < bodies.pool.length; i++) {
            RigidBody *body = bodies.pool[i];
            if (body == nullptr || body->motion_type != MotionType::DYNAMIC) continue;
            Vec3f &velocity = body->motion_properties.linear_velocity;
            velocity = vec3f::scale_and_add(velocity, gravity, substep_time);
        }

        constraints::setup_velocity_constraints(constraints, bodies, substep_time);
        constraints::warm_start_joints(constraints, bodies, scene.ids, context, 1.0f);
        constraints::solve_joints(constraints, bodies, scene.ids, context, true, &soft);

        for (uint32_t i = 0; i < bodies.pool.length; i++) {
            RigidBody *body = bodies.pool[i];
            if (body == nullptr || body->motion_type == MotionType::STATIC) continue;
            const Vec3f displacement = vec3f::scale(body->motion_properties.linear_velocity, substep_time);
            const Vec3f rotation_vector = vec3f::scale(body->motion_properties.angular_velocity, substep_time);
            const float angle = vec3f::length(rotation_vector);
            const bool active = body->active_index != sleep::INACTIVE_BODY_INDEX;
            if (angle > 1e-6f) {
                const Quatf rotation = quatf::set_axis_angle(vec3f::scale(rotation_vector, 1.0f / angle), angle);
                body->quaternion = quatf::normalize(quatf::multiply(rotation, body->quaternion));
                if (active) deltas[body->active_index].rotation = quatf::normalize(quatf::multiply(rotation, deltas[body->active_index].rotation));
            }
            rigid_body_step::add_position_step(body, displacement);
            if (active) deltas[body->active_index].position = vec3f::add(deltas[body->active_index].position, displacement);
        }

        constraints::solve_joints(constraints, bodies, scene.ids, context, false, nullptr);
    }

    for (uint32_t i = 0; i < bodies.pool.length; i++) {
        RigidBody *body = bodies.pool[i];
        if (body != nullptr && body->motion_type != MotionType::STATIC) rigid_body_step::derive_transform(body);
    }
    deltas.release();
}

/** the joint prepared at the bodies' current poses, as a step's start prepares it */
inline void prepare_joint(ConstraintScene &scene, ConstraintId id) {
    Bodies &bodies = scene.world->bodies;
    static SolverDelta deltas[64];
    for (uint32_t i = 0; i <= bodies.active_body_count && i < 64; i++) deltas[i] = {vec3f::zero(), quatf::identity()};
    bodies.step_stamp++;
    const JointContext context = {deltas, bodies.active_body_count, bodies.step_stamp, 1.0f / 60.0f, 60.0f, true};
    constraints::prepare_joints(scene.world->constraints, bodies, {&id, 1}, context);
}

/** prepared, warm started and relaxed `iterations` times with no motion between, as velocity solves alone */
inline void solve_joint_velocities(ConstraintScene &scene, ConstraintId id, uint32_t iterations) {
    Bodies &bodies = scene.world->bodies;
    static SolverDelta deltas[64];
    for (uint32_t i = 0; i <= bodies.active_body_count && i < 64; i++) deltas[i] = {vec3f::zero(), quatf::identity()};
    bodies.step_stamp++;
    const JointContext context = {deltas, bodies.active_body_count, bodies.step_stamp, 1.0f / 60.0f, 60.0f, true};
    constraints::prepare_joints(scene.world->constraints, bodies, {&id, 1}, context);
    constraints::warm_start_joints(scene.world->constraints, bodies, {&id, 1}, context, 1.0f);
    for (uint32_t i = 0; i < iterations; i++) constraints::solve_joints(scene.world->constraints, bodies, {&id, 1}, context, false, nullptr);
}

/**
 * the joint's soft solve from rest with Softness{baumgarte, 1, 0}, integrated over unit time: the old baumgarte position
 * step. solve sets the joint up and solves it; the velocities and the joint's impulses are left as they were
 */
template <typename Joint, typename Solve>
bool joint_position_step(Joint &joint, Bodies &bodies, float baumgarte, Solve &&solve) {
    RigidBody *pair[2] = {bodies.pool[joint.base.body_index_a], bodies.pool[joint.base.body_index_b]};
    Vec3f linear[2];
    Vec3f angular[2];
    for (uint32_t i = 0; i < 2; i++) {
        linear[i] = pair[i]->motion_properties.linear_velocity;
        angular[i] = pair[i]->motion_properties.angular_velocity;
        pair[i]->motion_properties.linear_velocity = vec3f::zero();
        pair[i]->motion_properties.angular_velocity = vec3f::zero();
    }

    Joint scratch = joint;
    const Softness soft = {baumgarte, 1.0f, 0.0f};
    const bool applied = solve(scratch, soft);

    for (uint32_t i = 0; i < 2; i++) {
        if (pair[i]->motion_type == MotionType::DYNAMIC && (i == 0 || pair[1] != pair[0])) {
            rigid_body_step::add_position_step(pair[i], pair[i]->motion_properties.linear_velocity);
            rigid_body_step::add_rotation_step(pair[i], pair[i]->motion_properties.angular_velocity);
        }
    }
    for (uint32_t i = 0; i < 2; i++) {
        pair[i]->motion_properties.linear_velocity = linear[i];
        pair[i]->motion_properties.angular_velocity = angular[i];
    }
    for (uint32_t i = 0; i < 2; i++) {
        if (pair[i]->motion_type != MotionType::STATIC) rigid_body_step::derive_transform(pair[i]);
    }
    return applied;
}
