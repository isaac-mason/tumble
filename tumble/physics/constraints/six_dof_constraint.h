#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/constraints/constraint_part/softness.h"
#include "tumble/math/scalar.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/constraints/constraint_part/motor_settings.h"
#include "tumble/physics/constraints/constraint_part/spring_settings.h"
#include "tumble/physics/constraints/constraint_part/swing_twist_constraint_part.h"
#include "tumble/physics/constraints/constraints.h"

TUMBLE_NAMESPACE_BEGIN

struct RigidBody;

// each of the six axes free, fixed or limited, with optional friction and a velocity or position motor

struct SixDOFConstraint {
    enum Axis : uint32_t {
        TRANSLATION_X = 0,
        TRANSLATION_Y = 1,
        TRANSLATION_Z = 2,
        ROTATION_X = 3,
        ROTATION_Y = 4,
        ROTATION_Z = 5,
        NUM = 6,
        NUM_TRANSLATION = 3,
    };

    ConstraintBase base;
    /** attachment point on body 1 relative to its center of mass, in body space */
    Vec3f local_space_position1;
    /** attachment point on body 2 relative to its center of mass, in body space */
    Vec3f local_space_position2;
    /** rotation from constraint space to body 1 space */
    Quatf constraint_to_body1;
    /** rotation from constraint space to body 2 space */
    Quatf constraint_to_body2;
    Quatf local_space_frame1;
    Quatf local_space_frame2;

    /** per axis limits: min >= max is fixed (at min), -FLT_MAX / FLT_MAX (translation) or -pi / pi (rotation) is free */
    float limit_min[Axis::NUM];
    float limit_max[Axis::NUM];
    /** soft translation limits */
    SpringSettings limits_spring_settings[Axis::NUM_TRANSLATION];
    /** per axis maximum friction force or torque, 0 for none */
    float max_friction[Axis::NUM];

    MotorState motor_state[Axis::NUM];
    /** per axis motor settings: translation motors use the force limits, rotation motors the torque limits */
    MotorSettings motor_settings[Axis::NUM];

    /** motor targets, in constraint space */
    Vec3f target_velocity;
    Vec3f target_angular_velocity;
    Vec3f target_position;
    Quatf target_orientation;

    SwingType swing_type;
    SwingTwistConstraintPart swing_twist_constraint_part;

    /** bitmasks over SixDOFConstraint::Axis */
    uint32_t free_axis;
    uint32_t fixed_axis;
    bool translation_motor_active;
    bool rotation_motor_active;

    Quatf frame_a;
    Quatf frame_b;
    Vec3f anchor_a;
    Vec3f anchor_b;
    Vec3f delta_center;
    Vec3f translation_axes[3];
    float displacement[3];
    Softness limit_softness[3];
    Mat4f rotation_mass;
    Quatf rotation_target;
    Vec3f motor_axes[3];
    float motor_masses[3];
    Softness drive_softness[Axis::NUM];
    SwingTwistRows limit_rows;
    Vec3f linear_impulse;
    float translation_impulses[3];
    float lower_impulses[3];
    float upper_impulses[3];
    Vec3f angular_impulse;
    float drive_impulses[Axis::NUM];
    float motor_impulses[Axis::NUM];
};

struct SixDOFConstraintSettings {
    Vec3f point_a = vec3f::zero();
    Vec3f point_b = vec3f::zero();
    /** x and y axes of constraint space on body 1 (normalized on create) */
    Vec3f axis_x_a = vec3f::axis_x();
    Vec3f axis_y_a = vec3f::axis_y();
    /** x and y axes of constraint space on body 2 (normalized on create) */
    Vec3f axis_x_b = vec3f::axis_x();
    Vec3f axis_y_b = vec3f::axis_y();
    ConstraintSpace space = ConstraintSpace::WORLD;
    SwingType swing_type = SwingType::CONE;
    /** per axis limits; every axis free by default */
    float limit_min[SixDOFConstraint::Axis::NUM] = {-scalar::FLOAT_MAX, -scalar::FLOAT_MAX, -scalar::FLOAT_MAX, -scalar::PI, -scalar::PI, -scalar::PI};
    float limit_max[SixDOFConstraint::Axis::NUM] = {scalar::FLOAT_MAX, scalar::FLOAT_MAX, scalar::FLOAT_MAX, scalar::PI, scalar::PI, scalar::PI};
    float max_friction[SixDOFConstraint::Axis::NUM] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    SpringSettings limits_spring_settings[SixDOFConstraint::Axis::NUM_TRANSLATION] = {SpringSettings{}, SpringSettings{},
                                                                                      SpringSettings{}};
    /** per axis motor settings; 2 hz critically damped, no force or torque limits by default */
    MotorSettings motor_settings[SixDOFConstraint::Axis::NUM] = {MotorSettings{}, MotorSettings{}, MotorSettings{},
                                                                 MotorSettings{}, MotorSettings{}, MotorSettings{}};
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

namespace six_dof_constraint {

/** a six dof constraint between two live bodies, linked into both bodies' constraint_ids; INVALID_CONSTRAINT_ID (Error::QUOTA) when the pool is at its most */
ConstraintId create(World &world, RigidBody *body_a,
                                   RigidBody *body_b, const SixDOFConstraintSettings &settings);
/** null when the id is stale or not a six dof constraint */
SixDOFConstraint *get(World &world, ConstraintId id);

void set_translation_limits(SixDOFConstraint &constraint, Vec3f limit_min, Vec3f limit_max);
void set_rotation_limits(SixDOFConstraint &constraint, Vec3f limit_min, Vec3f limit_max);
/** a change of state clears the axis' drive and motor impulses */
void set_motor_state(SixDOFConstraint &constraint, SixDOFConstraint::Axis axis, MotorState state);
void set_target_velocity_cs(SixDOFConstraint &constraint, Vec3f velocity);
void set_target_angular_velocity_cs(SixDOFConstraint &constraint, Vec3f angular_velocity);
void set_target_position_cs(SixDOFConstraint &constraint, Vec3f position);
/** target orientation in constraint space, clamped to the rotation limits */
void set_target_orientation_cs(SixDOFConstraint &constraint, Quatf orientation);
void set_max_friction(SixDOFConstraint &constraint, uint32_t axis, float friction);
void make_free_axis(SixDOFConstraint &constraint, uint32_t axis);
/** locked at 0 */
void make_fixed_axis(SixDOFConstraint &constraint, uint32_t axis);
/** if max < min the axis becomes fixed at 0 */
void set_limited_axis(SixDOFConstraint &constraint, uint32_t axis, float min, float max);

void prepare(SixDOFConstraint &constraint, Bodies &bodies, const JointContext &context);
void warm_start(SixDOFConstraint &constraint, const JointContext &context);
void solve(SixDOFConstraint &constraint, const JointContext &context, bool use_bias);
/** the body's centre of mass moved by delta_com in its local space: the point on it follows, so the joint holds where it was */
void notify_shape_changed(SixDOFConstraint &constraint, BodyId body_id, Vec3f delta_com);
void reset_warm_start(SixDOFConstraint &constraint);
void get_iteration_overrides(Constraints::IterationOverrides &out, const SixDOFConstraint &constraint);
/** world space, along the axes prepared for the last step: the substep impulse the warm start applies, the r x p aside */
Vec3f get_linear_impulse(const SixDOFConstraint &constraint);
Vec3f get_angular_impulse(const SixDOFConstraint &constraint);

}  // namespace six_dof_constraint

TUMBLE_NAMESPACE_END
