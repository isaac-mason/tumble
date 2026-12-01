#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/constraints/constraint_part/softness.h"
#include "tumble/physics/constraints/constraint_part/spring_settings.h"
#include "tumble/physics/constraints/constraints.h"

TUMBLE_NAMESPACE_BEGIN

struct RigidBody;

// the distance between a point on each body kept within [min, max]: one translational degree of freedom

/** distance constraint removes 1 translational DOF (distance between two points) */
struct DistanceConstraint {
    ConstraintBase base;
    Vec3f local_space_position1;
    Vec3f local_space_position2;
    float min_distance;
    float max_distance;
    SpringSettings limits_spring_settings;
    Vec3f anchor_a;
    Vec3f anchor_b;
    Vec3f delta_center;
    Vec3f last_axis;
    float axial_mass;
    Softness limit_softness;
    float impulse;
    float lower_impulse;
    float upper_impulse;
};

struct DistanceConstraintSettings {
    /**
     * the point on body a (space by `space`). the constraint keeps point_a and point_b at the same distance;
     * point_a = point_b makes a cheap point constraint, though it removes only 1 degree of freedom instead of 3
     */
    Vec3f point_a = vec3f::zero();
    /** the point on body b (space by `space`) */
    Vec3f point_b = vec3f::zero();
    /** minimum distance, -1 for the initial distance */
    float min_distance = -1.0f;
    /** maximum distance, -1 for the initial distance */
    float max_distance = -1.0f;
    /** spring settings for soft limits */
    SpringSettings spring_settings = {};
    ConstraintSpace space = ConstraintSpace::WORLD;
    /** 0 takes the world's iteration counts */
    uint32_t num_velocity_steps_override = 0;
    uint32_t num_position_steps_override = 0;
    /** the stiffness the constraint holds with, capped at a quarter of the substep rate */
    float constraint_hertz = 60.0f;
    /** 1 is critically damped */
    float constraint_damping_ratio = 2.0f;
    /** N: a joint event each step the constraint force reaches it; 0 reports every step it is awake */
    float force_threshold = scalar::FLOAT_MAX;
    /** N m: a joint event each step the constraint torque reaches it */
    float torque_threshold = scalar::FLOAT_MAX;
    uint64_t user_data = 0;
    /** whether the two bodies collide with each other; off by default, so no pair is made between them */
    bool collide_connected = false;
};

namespace distance_constraint {

/** a distance constraint between two live bodies, linked into both bodies' constraint_ids; INVALID_CONSTRAINT_ID (Error::QUOTA) when the pool is at its most */
ConstraintId create(World &world, RigidBody *body_a,
                                   RigidBody *body_b, const DistanceConstraintSettings &settings);
/** null when the id is stale or not a distance constraint */
DistanceConstraint *get(World &world, ConstraintId id);

void prepare(DistanceConstraint &constraint, Bodies &bodies, const JointContext &context);
void warm_start(DistanceConstraint &constraint, const JointContext &context);
void solve(DistanceConstraint &constraint, const JointContext &context, bool use_bias);
/** the body's centre of mass moved by delta_com in its local space: the point on it follows, so the joint holds where it was */
void notify_shape_changed(DistanceConstraint &constraint, BodyId body_id, Vec3f delta_com);
void reset_warm_start(DistanceConstraint &constraint);
void get_iteration_overrides(Constraints::IterationOverrides &out, const DistanceConstraint &constraint);
/** world space, along the axes prepared for the last step: the substep impulse the warm start applies, the r x p aside */
Vec3f get_linear_impulse(const DistanceConstraint &constraint);
Vec3f get_angular_impulse(const DistanceConstraint &constraint);

/** total accumulated impulse, for debugging, telemetry, or breaking constraints by force */
float get_total_lambda(const DistanceConstraint &constraint);

/** sets both limits; min must not be above max */
void set_distance(DistanceConstraint &constraint, float min_distance, float max_distance);

}  // namespace distance_constraint

TUMBLE_NAMESPACE_END
