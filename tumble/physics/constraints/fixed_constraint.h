#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/constraints/constraints.h"

TUMBLE_NAMESPACE_BEGIN

struct RigidBody;

// two bodies welded to move as one: all six degrees of freedom

/** fixed constraint removes 6 DOF (3 translation + 3 rotation) */
struct FixedConstraint {
    ConstraintBase base;
    /** attachment point on body 1 relative to its center of mass, in body space */
    Vec3f local_space_position1;
    /** attachment point on body 2 relative to its center of mass, in body space */
    Vec3f local_space_position2;
    Quatf local_space_frame1;
    Quatf local_space_frame2;
    Quatf frame_a;
    Quatf frame_b;
    Vec3f anchor_a;
    Vec3f anchor_b;
    Vec3f delta_center;
    Mat4f angular_mass;
    Vec3f linear_impulse;
    Vec3f angular_impulse;
};

struct FixedConstraintSettings {
    /** pivot point on body 1, ignored when auto_detect_point */
    Vec3f point_a = vec3f::zero();
    /** reference axis x for body 1 (for orientation) */
    Vec3f axis_x_a = vec3f::axis_x();
    /** reference axis y for body 1 (for orientation) */
    Vec3f axis_y_a = vec3f::axis_y();
    /** pivot point on body 2, ignored when auto_detect_point */
    Vec3f point_b = vec3f::zero();
    /** reference axis x for body 2 (for orientation) */
    Vec3f axis_x_b = vec3f::axis_x();
    /** reference axis y for body 2 (for orientation) */
    Vec3f axis_y_b = vec3f::axis_y();
    ConstraintSpace space = ConstraintSpace::WORLD;
    /** world space only: place the attachment point between the bodies' centers of mass, weighted towards the lighter body */
    bool auto_detect_point = false;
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

namespace fixed_constraint {

/** a fixed constraint between two live bodies, linked into both bodies' constraint_ids; INVALID_CONSTRAINT_ID (Error::QUOTA) when the pool is at its most */
ConstraintId create(World &world, RigidBody *body_a,
                                   RigidBody *body_b, const FixedConstraintSettings &settings);
/** null when the id is stale or not a fixed constraint */
FixedConstraint *get(World &world, ConstraintId id);

void prepare(FixedConstraint &constraint, Bodies &bodies, const JointContext &context);
void warm_start(FixedConstraint &constraint, const JointContext &context);
void solve(FixedConstraint &constraint, const JointContext &context, bool use_bias);
/** the body's centre of mass moved by delta_com in its local space: the point on it follows, so the joint holds where it was */
void notify_shape_changed(FixedConstraint &constraint, BodyId body_id, Vec3f delta_com);
void reset_warm_start(FixedConstraint &constraint);
void get_iteration_overrides(Constraints::IterationOverrides &out, const FixedConstraint &constraint);
/** world space, along the axes prepared for the last step: the substep impulse the warm start applies, the r x p aside */
Vec3f get_linear_impulse(const FixedConstraint &constraint);
Vec3f get_angular_impulse(const FixedConstraint &constraint);

/** total lambda of the position constraint (for debugging/inspection) */
Vec3f get_total_lambda_position(const FixedConstraint &constraint);
/** total lambda of the rotation constraint (for debugging/inspection) */
Vec3f get_total_lambda_rotation(const FixedConstraint &constraint);

}  // namespace fixed_constraint

TUMBLE_NAMESPACE_END
