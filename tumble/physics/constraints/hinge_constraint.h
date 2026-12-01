#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/scalar.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/constraints/constraint_part/motor_settings.h"
#include "tumble/physics/constraints/constraint_part/spring_settings.h"
#include "tumble/physics/constraints/constraints.h"

TUMBLE_NAMESPACE_BEGIN

struct RigidBody;


struct HingeConstraint {
    ConstraintBase base;
    Vec3f local_space_position1;
    Vec3f local_space_position2;
    Vec3f local_space_hinge_axis1;
    Vec3f local_space_hinge_axis2;
    Vec3f local_space_normal_axis1;
    Vec3f local_space_normal_axis2;
    Quatf local_space_frame1;
    Quatf local_space_frame2;
    bool has_limits;
    float limits_min;
    float limits_max;
    SpringSettings limits_spring_settings;
    MotorState motor_state;
    float target_angular_velocity;
    float target_angle;
    float max_friction_torque;
    MotorSettings motor_settings;
    float theta;
    Quatf frame_a;
    Quatf frame_b;
    Vec3f anchor_a;
    Vec3f anchor_b;
    Vec3f delta_center;
    Vec3f rotation_axis;
    Vec3f perpendicular_axis_x;
    Vec3f perpendicular_axis_y;
    float axial_mass;
    Softness drive_softness;
    Softness limit_softness;
    Vec3f linear_impulse;
    float perpendicular_impulse_x;
    float perpendicular_impulse_y;
    float drive_impulse;
    float motor_impulse;
    float lower_impulse;
    float upper_impulse;
};

struct HingeConstraintSettings {
    /** pivot point on body a */
    Vec3f point_a = vec3f::zero();
    /** pivot point on body b */
    Vec3f point_b = vec3f::zero();
    /** hinge axis on body a (normalized on create) */
    Vec3f hinge_axis_a = vec3f::axis_y();
    /** hinge axis on body b (normalized on create) */
    Vec3f hinge_axis_b = vec3f::axis_y();
    /** normal axis perpendicular to the hinge on body a, the angle reference (normalized on create) */
    Vec3f normal_axis_a = vec3f::axis_x();
    /** normal axis perpendicular to the hinge on body b (normalized on create) */
    Vec3f normal_axis_b = vec3f::axis_x();
    ConstraintSpace space = ConstraintSpace::WORLD;
    /** minimum angle limit in radians, in [-pi, 0]; [-pi, pi] together means no limits */
    float limits_min = -scalar::PI;
    /** maximum angle limit in radians, in [0, pi] */
    float limits_max = scalar::PI;
    SpringSettings limits_spring_settings = {};
    /** maximum friction torque while the motor is off */
    float max_friction_torque = 0.0f;
    MotorSettings motor_settings = {};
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

namespace hinge_constraint {

/** a hinge constraint between two live bodies, linked into both bodies' constraint_ids; INVALID_CONSTRAINT_ID (Error::QUOTA) when the pool is at its most */
ConstraintId create(World &world, RigidBody *body_a,
                                   RigidBody *body_b, const HingeConstraintSettings &settings);
/** null when the id is stale or not a hinge constraint */
HingeConstraint *get(World &world, ConstraintId id);

/** angle limits in radians, min in [-pi, 0] and max in [0, pi]; [-pi, pi] is no limits */
void set_limits(HingeConstraint &constraint, float min, float max);
void set_motor_state(HingeConstraint &constraint, MotorState state);
/** target angular velocity of the velocity motor, rad/s */
void set_target_angular_velocity(HingeConstraint &constraint, float velocity);
/** target angle of the position motor in radians, clamped to the limits */
void set_target_angle(HingeConstraint &constraint, float angle);
/** the hinge angle in radians as of the last setup */
float get_current_angle(const HingeConstraint &constraint);

void prepare(HingeConstraint &constraint, Bodies &bodies, const JointContext &context);
void warm_start(HingeConstraint &constraint, const JointContext &context);
void solve(HingeConstraint &constraint, const JointContext &context, bool use_bias);
/** the body's centre of mass moved by delta_com in its local space: the point on it follows, so the joint holds where it was */
void notify_shape_changed(HingeConstraint &constraint, BodyId body_id, Vec3f delta_com);
void reset_warm_start(HingeConstraint &constraint);
void get_iteration_overrides(Constraints::IterationOverrides &out, const HingeConstraint &constraint);
/** world space, along the axes prepared for the last step: the substep impulse the warm start applies, the r x p aside */
Vec3f get_linear_impulse(const HingeConstraint &constraint);
Vec3f get_angular_impulse(const HingeConstraint &constraint);

}  // namespace hinge_constraint

TUMBLE_NAMESPACE_END
