#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/constraints/constraint_part/motor_settings.h"
#include "tumble/physics/constraints/constraint_part/swing_twist_constraint_part.h"
#include "tumble/physics/constraints/constraints.h"

TUMBLE_NAMESPACE_BEGIN

struct RigidBody;

struct SwingTwistConstraint {
    ConstraintBase base;
    Vec3f local_space_position1;
    Vec3f local_space_position2;
    Quatf constraint_to_body1;
    Quatf constraint_to_body2;
    Quatf local_space_frame1;
    Quatf local_space_frame2;
    SwingType swing_type;
    uint32_t rotation_flags;
    float normal_half_cone_angle;
    float plane_half_cone_angle;
    float twist_min_angle;
    float twist_max_angle;
    float max_friction_torque;
    MotorState swing_motor_state;
    MotorState twist_motor_state;
    Vec3f target_angular_velocity;
    Quatf target_orientation;
    MotorSettings swing_motor_settings;
    MotorSettings twist_motor_settings;
    Quatf frame_a;
    Quatf frame_b;
    Vec3f anchor_a;
    Vec3f anchor_b;
    Vec3f delta_center;
    Vec3f motor_axes[3];
    float motor_masses[3];
    Softness drive_softness[3];
    SwingTwistRows limit_rows;
    Vec3f linear_impulse;
    float drive_impulses[3];
    float motor_impulses[3];
};

struct SwingTwistConstraintSettings {
    /** pivot point on body 1 */
    Vec3f point_a = vec3f::zero();
    /** pivot point on body 2 */
    Vec3f point_b = vec3f::zero();
    /** twist axis on body 1, the x axis of constraint space (normalized on create) */
    Vec3f twist_axis_a = vec3f::axis_x();
    /** plane axis on body 1, the z axis of constraint space, perpendicular to the twist axis (normalized on create) */
    Vec3f plane_axis_a = vec3f::axis_z();
    /** twist axis on body 2 (normalized on create) */
    Vec3f twist_axis_b = vec3f::axis_x();
    /** plane axis on body 2 (normalized on create) */
    Vec3f plane_axis_b = vec3f::axis_z();
    ConstraintSpace space = ConstraintSpace::WORLD;
    SwingType swing_type = SwingType::CONE;
    /** swing limit about the z axis (radians) */
    float normal_half_cone_angle = 0.0f;
    /** swing limit about the y axis (radians) */
    float plane_half_cone_angle = 0.0f;
    float twist_min_angle = 0.0f;
    float twist_max_angle = 0.0f;
    float max_friction_torque = 0.0f;
    MotorSettings swing_motor_settings = {};
    MotorSettings twist_motor_settings = {};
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

namespace swing_twist_constraint {

/** a swing twist constraint between two live bodies, linked into both bodies' constraint_ids; INVALID_CONSTRAINT_ID (Error::QUOTA) when the pool is at its most */
ConstraintId create(World &world, RigidBody *body_a,
                                   RigidBody *body_b, const SwingTwistConstraintSettings &settings);
/** null when the id is stale or not a swing twist constraint */
SwingTwistConstraint *get(World &world, ConstraintId id);

void set_normal_half_cone_angle(SwingTwistConstraint &constraint, float angle);
void set_plane_half_cone_angle(SwingTwistConstraint &constraint, float angle);
void set_twist_min_angle(SwingTwistConstraint &constraint, float angle);
void set_twist_max_angle(SwingTwistConstraint &constraint, float angle);
void set_max_friction_torque(SwingTwistConstraint &constraint, float torque);
/** a change of state clears the motor parts' warm start */
void set_swing_motor_state(SwingTwistConstraint &constraint, MotorState state);
void set_twist_motor_state(SwingTwistConstraint &constraint, MotorState state);
/** target angular velocity in constraint space of body 2 */
void set_target_angular_velocity_cs(SwingTwistConstraint &constraint, Vec3f velocity);
/** target orientation in constraint space, clamped to the limits */
void set_target_orientation_cs(SwingTwistConstraint &constraint, Quatf orientation);
/** target orientation in body space: R2 = R1 * orientation */
void set_target_orientation_bs(SwingTwistConstraint &constraint, Quatf orientation);
/** the current rotation of the constraint in constraint space, (q1 c1)^-1 (q2 c2) */
Quatf get_rotation_in_constraint_space(const SwingTwistConstraint &constraint, const Bodies &bodies);

void prepare(SwingTwistConstraint &constraint, Bodies &bodies, const JointContext &context);
void warm_start(SwingTwistConstraint &constraint, const JointContext &context);
void solve(SwingTwistConstraint &constraint, const JointContext &context, bool use_bias);
/** the body's centre of mass moved by delta_com in its local space: the point on it follows, so the joint holds where it was */
void notify_shape_changed(SwingTwistConstraint &constraint, BodyId body_id, Vec3f delta_com);
void reset_warm_start(SwingTwistConstraint &constraint);
void get_iteration_overrides(Constraints::IterationOverrides &out, const SwingTwistConstraint &constraint);
/** world space, along the axes prepared for the last step: the substep impulse the warm start applies, the r x p aside */
Vec3f get_linear_impulse(const SwingTwistConstraint &constraint);
Vec3f get_angular_impulse(const SwingTwistConstraint &constraint);

Vec3f get_total_lambda_position(const SwingTwistConstraint &constraint);
float get_total_lambda_twist(const SwingTwistConstraint &constraint);
float get_total_lambda_swing_y(const SwingTwistConstraint &constraint);
float get_total_lambda_swing_z(const SwingTwistConstraint &constraint);
Vec3f get_total_lambda_motor(const SwingTwistConstraint &constraint);

}  // namespace swing_twist_constraint

TUMBLE_NAMESPACE_END
