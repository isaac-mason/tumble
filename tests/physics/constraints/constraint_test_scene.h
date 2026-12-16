#pragma once

#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/rigid_body_step.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/constraints/contact_solver.h"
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
    BodySim &sim = bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, body_id));
    sim.quaternion = quatf::multiply(rotation, sim.quaternion);
}

/** a world point on the body, given relative to its center of mass in body space */
inline Vec3f world_point(const ConstraintScene &scene, BodyId body_id, Vec3f local) {
    return vec3f::add(vec3f::transform_quat(local, rigid_body::get_quaternion(*scene.world, body_id)),
                      rigid_body::get_center_of_mass_position(*scene.world, body_id));
}

inline JointContext begin_joint_solve(Bodies &bodies, float substep_time, bool warm_starting) {
    BodyState *states = contact_solver::reserve_states(bodies);
    for (uint32_t i = 0; i < bodies::awake_count(bodies); i++) body_state::clear_motion(states[i]);
    return {states, bodies::awake_count(bodies), substep_time, 1.0f / substep_time, warm_starting};
}

inline Constraints::JointRef prepare_joint(ConstraintScene &scene, ConstraintId id, const JointContext &context) {
    Constraints::JointRef joint = {constraints::get(scene.world->constraints, id), constraint_id::type(id)};
    constraints::prepare_joint_bodies(scene.world->bodies, *joint.base, context);
    constraints::prepare_joint_rows(scene.world->bodies, *joint.base, joint.type, context);
    return joint;
}

inline void step_constraint_scene(ConstraintScene &scene, float delta_time, Vec3f gravity) {
    Bodies &bodies = scene.world->bodies;
    const WorldSettings::Solver &solver = scene.world->settings.solver;
    const uint32_t substeps = solver.substeps > 0 ? solver.substeps : 1;
    const float substep_time = delta_time / (float)substeps;

    const JointContext context = begin_joint_solve(bodies, substep_time, solver.warm_starting);
    BodyState *states = context.states;
    collections::Array<Constraints::JointRef> joints;
    joints.reserve(scene.ids.length);
    for (uint32_t i = 0; i < scene.ids.length; i++) joints.push(prepare_joint(scene, scene.ids[i], context));
    const auto velocities_of = [&](RigidBody *body) -> BodyState & { return states[body->local_index]; };

    for (uint32_t substep = 0; substep < substeps; substep++) {
        for (uint32_t i = 0; i < bodies.pool.length; i++) {
            RigidBody *body = bodies.pool[i];
            if (body == nullptr || body->motion_type != MotionType::DYNAMIC) continue;
            if (!bodies::is_active(*body)) continue;
            Vec3f &velocity = velocities_of(body).linear_velocity;
            velocity = vec3f::scale_and_add(velocity, gravity, substep_time);
        }

        constraints::warm_start_joints(joints, context);
        constraints::solve_joints(joints, context, true);

        for (uint32_t i = 0; i < bodies.pool.length; i++) {
            RigidBody *body = bodies.pool[i];
            if (body == nullptr || body->motion_type == MotionType::STATIC) continue;
            if (!bodies::is_active(*body)) continue;
            BodyState &state = velocities_of(body);
            BodySim &sim = bodies::sim(bodies, *body);
            const Vec3f displacement = vec3f::scale(state.linear_velocity, substep_time);
            const Vec3f rotation_vector = vec3f::scale(state.angular_velocity, substep_time);
            const float angle = vec3f::length(rotation_vector);
            if (angle > 1e-6f) {
                const Quatf rotation = quatf::set_axis_angle(vec3f::scale(rotation_vector, 1.0f / angle), angle);
                sim.quaternion = quatf::normalize(quatf::multiply(rotation, sim.quaternion));
                state.rotation = quatf::normalize(quatf::multiply(rotation, state.rotation));
            }
            rigid_body_step::add_position_step(sim, displacement);
            state.position = vec3f::add(state.position, displacement);
        }

        constraints::solve_joints(joints, context, false);
    }

    for (uint32_t i = 0; i < bodies.pool.length; i++) {
        RigidBody *body = bodies.pool[i];
        if (body != nullptr && body->motion_type != MotionType::STATIC) rigid_body_step::derive_transform(*body, bodies::sim(bodies, *body));
    }
}

/** the joint prepared at the bodies' current poses, as a step's start prepares it */
inline void prepare_joint(ConstraintScene &scene, ConstraintId id) {
    Bodies &bodies = scene.world->bodies;
    const JointContext context = begin_joint_solve(bodies, 1.0f / 60.0f, true);
    prepare_joint(scene, id, context);
}

/** prepared, warm started and relaxed `iterations` times with no motion between, as velocity solves alone */
inline void solve_joint_velocities(ConstraintScene &scene, ConstraintId id, uint32_t iterations) {
    Bodies &bodies = scene.world->bodies;
    const JointContext context = begin_joint_solve(bodies, 1.0f / 60.0f, true);
    const Constraints::JointRef joint = prepare_joint(scene, id, context);
    constraints::warm_start_joints({&joint, 1}, context);
    for (uint32_t i = 0; i < iterations; i++) constraints::solve_joints({&joint, 1}, context, false);
}
/** a motor driven against a limit over a run: how far past the limit it got in each half, and its largest impulse */
struct LimitHold {
    float early_overshoot = 0.0f;
    float late_overshoot = 0.0f;
    float largest_impulse = 0.0f;
};

inline void observe_limit_hold(LimitHold &hold, bool late, float overshoot, float motor_impulse) {
    float &furthest = late ? hold.late_overshoot : hold.early_overshoot;
    furthest = scalar::max(furthest, overshoot);
    hold.largest_impulse = scalar::max(hold.largest_impulse, scalar::abs(motor_impulse));
}

/**
 * the overshoot stays under the bound in both halves, the motor impulse stays within the motor's strength, and the second half adds no more than a
 * joint settling from resting on its limit to its soft offset past it
 */
inline bool limit_held(const LimitHold &hold, float max_overshoot, float max_impulse) {
    return hold.early_overshoot < max_overshoot && hold.late_overshoot < max_overshoot &&
           hold.late_overshoot <= hold.early_overshoot + 0.5f * max_overshoot && hold.largest_impulse <= max_impulse * 1.0001f;
}

