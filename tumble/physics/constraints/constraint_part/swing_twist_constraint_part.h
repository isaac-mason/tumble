#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/constraints/joint_rows.h"

TUMBLE_NAMESPACE_BEGIN

// a rotation split into swing and twist, each kept within its limits

/** how the swing limit behaves */
enum class SwingType : uint32_t {
    /** swing is limited by a cone shape (symmetric around 0) */
    CONE = 0,
    /** swing is limited by a pyramid shape (asymmetric limits supported) */
    PYRAMID = 1,
};

/**
 * decomposes rotation into swing and twist components and constrains them within limits.
 *
 * quaternion decomposition: q = q_swing * q_twist, where q_swing.x = 0 and q_twist.y = q_twist.z = 0
 *
 * - twist (rotation around x) is within [twist_min_angle, twist_max_angle]
 * - swing (rotation around y and z) is limited by an ellipsoid (cone) or pyramid
 */
struct SwingTwistConstraintPart {
    /** flags for the axes clamp_swing_twist clamped */
    enum ClampedAxis : uint32_t {
        TWIST_MIN = 1u << 0,
        TWIST_MAX = 1u << 1,
        SWING_Y_MIN = 1u << 2,
        SWING_Y_MAX = 1u << 3,
        SWING_Z_MIN = 1u << 4,
        SWING_Z_MAX = 1u << 5,
    };

    /** flags indicating rotation state */
    enum RotationFlags : uint32_t {
        TWIST_X_LOCKED = 1u << 0,
        SWING_Y_LOCKED = 1u << 1,
        SWING_Z_LOCKED = 1u << 2,
        TWIST_X_FREE = 1u << 3,
        SWING_Y_FREE = 1u << 4,
        SWING_Z_FREE = 1u << 5,
        SWING_YZ_FREE = (1u << 4) | (1u << 5),
    };

    SwingType swing_type;
    uint32_t rotation_flags;

    // twist limits (sin/cos of half angles)
    float sin_twist_half_min_angle;
    float sin_twist_half_max_angle;
    float cos_twist_half_min_angle;
    float cos_twist_half_max_angle;

    // swing y limits (half angles and their sin/cos)
    float swing_y_half_min_angle;
    float swing_y_half_max_angle;
    float sin_swing_y_half_min_angle;
    float sin_swing_y_half_max_angle;
    float cos_swing_y_half_min_angle;
    float cos_swing_y_half_max_angle;

    // swing z limits (half angles and their sin/cos)
    float swing_z_half_min_angle;
    float swing_z_half_max_angle;
    float sin_swing_z_half_min_angle;
    float sin_swing_z_half_max_angle;
    float cos_swing_z_half_min_angle;
    float cos_swing_z_half_max_angle;
};

struct SwingAngle {
    float angle;
    Vec3f jacobian;
};

struct ConeMargin {
    float margin;
    Vec3f swing_axis;
};

enum class SwingRows : uint32_t {
    NONE = 0,
    CONE = 1,
    PYRAMID = 2,
};

struct SwingTwistLimits {
    bool twist;
    float lower_twist;
    float upper_twist;
    SwingRows swing;
    float cone_half_angles[2];
    bool pyramid[2];
    float lower_swing[2];
    float upper_swing[2];
};

struct SwingTwistRows {
    Vec3f twist_jacobian;
    float twist_mass;
    Vec3f swing_axis;
    float swing_mass;
    Vec3f pyramid_jacobians[2];
    float pyramid_masses[2];
    float lower_twist_impulse;
    float upper_twist_impulse;
    float swing_impulse;
    float lower_swing_impulses[2];
    float upper_swing_impulses[2];
};

namespace swing_twist_constraint_part {

inline SwingTwistConstraintPart create() {
    SwingTwistConstraintPart part = {};
    part.swing_type = SwingType::CONE;
    part.cos_twist_half_min_angle = 1.0f;
    part.cos_twist_half_max_angle = 1.0f;
    part.cos_swing_y_half_min_angle = 1.0f;
    part.cos_swing_y_half_max_angle = 1.0f;
    part.cos_swing_z_half_min_angle = 1.0f;
    part.cos_swing_z_half_max_angle = 1.0f;
    return part;
}

/** set the limits, every angle in radians in [-pi, pi] */
void set_limits(SwingTwistConstraintPart &part, float twist_min_angle, float twist_max_angle, float swing_y_min_angle,
                float swing_y_max_angle, float swing_z_min_angle, float swing_z_max_angle);

/** decompose q = swing * twist where swing.x = 0 and twist.y = twist.z = 0 */
void get_swing_twist(Quatf &out_swing, Quatf &out_twist, Quatf q);

/** clamp swing and twist (constraint space) against the limits, in place. returns the ClampedAxis flags */
uint32_t clamp_swing_twist(const SwingTwistConstraintPart &part, Quatf &io_swing, Quatf &io_twist);

SwingAngle pyramid_swing_x(Quatf relative);
SwingAngle pyramid_swing_y(Quatf relative);
ConeMargin elliptical_cone_margin(Quatf relative, float half_angle_x, float half_angle_y);
Vec3f cone_swing_axis(Vec3f cone_axis, Vec3f twist_axis);

Quatf twist_axis_onto_z();

SwingTwistLimits make_limits(uint32_t rotation_flags, SwingType swing_type, float twist_min_angle, float twist_max_angle, float swing_x_min_angle,
                             float swing_x_max_angle, float swing_y_min_angle, float swing_y_max_angle);
void zero_impulses(SwingTwistRows &rows);
void prepare_rows(SwingTwistRows &rows, const SwingTwistLimits &limits, Quatf frame_a, Quatf frame_b, const Mat4f &inv_inertia_sum);
Vec3f accumulated_impulse(const SwingTwistRows &rows);
void solve_rows(SwingTwistRows &rows, AngularRows &angular, const SwingTwistLimits &limits, Quatf relative, const Softness &softness, bool use_bias,
                float inv_substep_time);

}  // namespace swing_twist_constraint_part

TUMBLE_NAMESPACE_END
