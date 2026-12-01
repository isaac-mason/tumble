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

// movement only along one axis (2 translational and 3 rotational degrees of freedom removed), with optional position
// limits, friction and a velocity or position motor

struct SliderConstraint {
    ConstraintBase base;
    Vec3f local_space_position_a;
    Vec3f local_space_position_b;
    Vec3f local_space_slider_axis_a;
    Vec3f local_space_normal_a;
    Vec3f local_space_normal_b;
    Quatf local_space_frame_a;
    Quatf local_space_frame_b;
    bool has_limits;
    float limits_min;
    float limits_max;
    SpringSettings limits_spring_settings;
    MotorState motor_state;
    float target_velocity;
    float target_position;
    float max_friction_force;
    MotorSettings motor_settings;
    float translation;
    Quatf frame_a;
    Quatf frame_b;
    Vec3f anchor_a;
    Vec3f anchor_b;
    Vec3f delta_center;
    Vec3f slider_axis;
    Vec3f perpendicular_axis_y;
    Vec3f perpendicular_axis_z;
    Mat4f rotation_mass;
    Softness drive_softness;
    Softness limit_softness;
    Vec3f angular_impulse;
    float perpendicular_impulse_y;
    float perpendicular_impulse_z;
    float drive_impulse;
    float motor_impulse;
    float lower_impulse;
    float upper_impulse;
};

struct SliderConstraintSettings {
    /** pivot point on body a */
    Vec3f point_a = vec3f::zero();
    /** pivot point on body b */
    Vec3f point_b = vec3f::zero();
    /** slider axis on body a, the direction of allowed movement (normalized on create) */
    Vec3f slider_axis_a = vec3f::axis_x();
    /** slider axis on body b (normalized on create) */
    Vec3f slider_axis_b = vec3f::axis_x();
    /** normal axis perpendicular to the slider on body a (normalized on create) */
    Vec3f normal_axis_a = vec3f::axis_y();
    /** normal axis perpendicular to the slider on body b (normalized on create) */
    Vec3f normal_axis_b = vec3f::axis_y();
    ConstraintSpace space = ConstraintSpace::WORLD;
    /** world space only: place the attachment point on the other body's center of mass when one body is static, else
     *  between the centers of mass, weighted towards the lighter body */
    bool auto_detect_point = false;
    /** minimum position limit, at most 0; -FLT_MAX and FLT_MAX together mean no limits */
    float limits_min = -scalar::FLOAT_MAX;
    /** maximum position limit, at least 0 */
    float limits_max = scalar::FLOAT_MAX;
    SpringSettings limits_spring_settings = {};
    /** maximum friction force while the motor is off */
    float max_friction_force = 0.0f;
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

namespace slider_constraint {

/** a slider constraint between two live bodies, linked into both bodies' constraint_ids; INVALID_CONSTRAINT_ID (Error::QUOTA) when the pool is at its most */
ConstraintId create(World &world, RigidBody *body_a,
                                   RigidBody *body_b, const SliderConstraintSettings &settings);
/** null when the id is stale or not a slider constraint */
SliderConstraint *get(World &world, ConstraintId id);

/** the distance along the slider axis from the rest position, from the bodies' current transforms */
float get_current_position(const World &world, const SliderConstraint &constraint);
/** position limits, min <= 0 and max >= 0 */
void set_limits(SliderConstraint &constraint, float min, float max);
void set_motor_state(SliderConstraint &constraint, MotorState state);
/** target velocity of the velocity motor, m/s */
void set_target_velocity(SliderConstraint &constraint, float velocity);
/** target position of the position motor, clamped to the limits */
void set_target_position(SliderConstraint &constraint, float position);
void set_max_friction_force(SliderConstraint &constraint, float force);
float get_max_friction_force(const SliderConstraint &constraint);

void prepare(SliderConstraint &constraint, Bodies &bodies, const JointContext &context);
void warm_start(SliderConstraint &constraint, const JointContext &context);
void solve(SliderConstraint &constraint, const JointContext &context, bool use_bias);
/** the body's centre of mass moved by delta_com in its local space: the point on it follows, so the joint holds where it was */
void notify_shape_changed(SliderConstraint &constraint, BodyId body_id, Vec3f delta_com);
void reset_warm_start(SliderConstraint &constraint);
void get_iteration_overrides(Constraints::IterationOverrides &out, const SliderConstraint &constraint);
/** world space, along the axes prepared for the last step: the substep impulse the warm start applies, the r x p aside */
Vec3f get_linear_impulse(const SliderConstraint &constraint);
Vec3f get_angular_impulse(const SliderConstraint &constraint);

Vec2f &get_total_lambda_position(Vec2f &out, const SliderConstraint &constraint);
float get_total_lambda_position_limits(const SliderConstraint &constraint);
Vec3f get_total_lambda_rotation(const SliderConstraint &constraint);
float get_total_lambda_motor(const SliderConstraint &constraint);

}  // namespace slider_constraint

TUMBLE_NAMESPACE_END
