#include "tumble/physics/constraints/constraint_part/swing_twist_constraint_part.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec2f.h"
#include "tumble/math/vec3f.h"

TUMBLE_NAMESPACE_BEGIN

namespace swing_twist_constraint_part {

void set_limits(SwingTwistConstraintPart &part, float twist_min_angle, float twist_max_angle, float swing_y_min_angle,
                float swing_y_max_angle, float swing_z_min_angle, float swing_z_max_angle) {
    const float locked_angle = 0.5f * scalar::DEGREES_TO_RADIANS;
    const float free_angle = 179.5f * scalar::DEGREES_TO_RADIANS;

    const float half_twist_min = 0.5f * twist_min_angle;
    const float half_twist_max = 0.5f * twist_max_angle;

    const float half_swing_y_min = 0.5f * swing_y_min_angle;
    const float half_swing_y_max = 0.5f * swing_y_max_angle;
    const float half_swing_z_min = 0.5f * swing_z_min_angle;
    const float half_swing_z_max = 0.5f * swing_z_max_angle;

    // half angles for the pyramid limit
    part.swing_y_half_min_angle = half_swing_y_min;
    part.swing_y_half_max_angle = half_swing_y_max;
    part.swing_z_half_min_angle = half_swing_z_min;
    part.swing_z_half_max_angle = half_swing_z_max;

    part.rotation_flags = 0;

    // twist
    if (twist_min_angle > -locked_angle && twist_max_angle < locked_angle) {
        part.rotation_flags |= SwingTwistConstraintPart::RotationFlags::TWIST_X_LOCKED;
        part.sin_twist_half_min_angle = 0.0f;
        part.sin_twist_half_max_angle = 0.0f;
        part.cos_twist_half_min_angle = 1.0f;
        part.cos_twist_half_max_angle = 1.0f;
    } else if (twist_min_angle < -free_angle && twist_max_angle > free_angle) {
        part.rotation_flags |= SwingTwistConstraintPart::RotationFlags::TWIST_X_FREE;
        part.sin_twist_half_min_angle = -1.0f;
        part.sin_twist_half_max_angle = 1.0f;
        part.cos_twist_half_min_angle = 0.0f;
        part.cos_twist_half_max_angle = 0.0f;
    } else {
        part.sin_twist_half_min_angle = scalar::sin(half_twist_min);
        part.sin_twist_half_max_angle = scalar::sin(half_twist_max);
        part.cos_twist_half_min_angle = scalar::cos(half_twist_min);
        part.cos_twist_half_max_angle = scalar::cos(half_twist_max);
    }

    // swing y
    if (swing_y_min_angle > -locked_angle && swing_y_max_angle < locked_angle) {
        part.rotation_flags |= SwingTwistConstraintPart::RotationFlags::SWING_Y_LOCKED;
        part.sin_swing_y_half_min_angle = 0.0f;
        part.sin_swing_y_half_max_angle = 0.0f;
        part.cos_swing_y_half_min_angle = 1.0f;
        part.cos_swing_y_half_max_angle = 1.0f;
    } else if (swing_y_min_angle < -free_angle && swing_y_max_angle > free_angle) {
        part.rotation_flags |= SwingTwistConstraintPart::RotationFlags::SWING_Y_FREE;
        part.sin_swing_y_half_min_angle = -1.0f;
        part.sin_swing_y_half_max_angle = 1.0f;
        part.cos_swing_y_half_min_angle = 0.0f;
        part.cos_swing_y_half_max_angle = 0.0f;
    } else {
        part.sin_swing_y_half_min_angle = scalar::sin(half_swing_y_min);
        part.sin_swing_y_half_max_angle = scalar::sin(half_swing_y_max);
        part.cos_swing_y_half_min_angle = scalar::cos(half_swing_y_min);
        part.cos_swing_y_half_max_angle = scalar::cos(half_swing_y_max);
    }

    // swing z
    if (swing_z_min_angle > -locked_angle && swing_z_max_angle < locked_angle) {
        part.rotation_flags |= SwingTwistConstraintPart::RotationFlags::SWING_Z_LOCKED;
        part.sin_swing_z_half_min_angle = 0.0f;
        part.sin_swing_z_half_max_angle = 0.0f;
        part.cos_swing_z_half_min_angle = 1.0f;
        part.cos_swing_z_half_max_angle = 1.0f;
    } else if (swing_z_min_angle < -free_angle && swing_z_max_angle > free_angle) {
        part.rotation_flags |= SwingTwistConstraintPart::RotationFlags::SWING_Z_FREE;
        part.sin_swing_z_half_min_angle = -1.0f;
        part.sin_swing_z_half_max_angle = 1.0f;
        part.cos_swing_z_half_min_angle = 0.0f;
        part.cos_swing_z_half_max_angle = 0.0f;
    } else {
        part.sin_swing_z_half_min_angle = scalar::sin(half_swing_z_min);
        part.sin_swing_z_half_max_angle = scalar::sin(half_swing_z_max);
        part.cos_swing_z_half_min_angle = scalar::cos(half_swing_z_min);
        part.cos_swing_z_half_max_angle = scalar::cos(half_swing_z_max);
    }
}

/** whether we're closer to the min or the max limit */
static bool distance_to_min_shorter(float delta_min, float delta_max) {
    // a swing/twist of -1 and 1 are the same angle: past 1 the short way is the other way round
    float abs_min = scalar::abs(delta_min);
    if (abs_min > 1.0f) abs_min = 2.0f - abs_min;
    float abs_max = scalar::abs(delta_max);
    if (abs_max > 1.0f) abs_max = 2.0f - abs_max;
    return abs_min < abs_max;
}

void get_swing_twist(Quatf &out_swing, Quatf &out_twist, Quatf q) {
    const float x = quatf::x(q);
    const float y = quatf::y(q);
    const float z = quatf::z(q);
    const float w = quatf::w(q);

    const float s = scalar::sqrt(w * w + x * x);
    if (s != 0.0f) {
        out_twist = quatf::make(x / s, 0.0f, 0.0f, w / s);
        out_swing = quatf::make(0.0f, (w * y - x * z) / s, (w * z + x * y) / s, s);
    } else {
        // both x and w zero: a 180 degree rotation around y or z
        out_twist = quatf::identity();
        out_swing = q;
    }
}

/**
 * the closest point on an ellipse to a point outside it, by newton-raphson on the lagrange multiplier.
 *
 * @see rotation joint limits in quaternion space by gino van den bergen, section 10.1 in game engine gems 3.
 */
static void get_closest_point_on_ellipse(Vec2f &out, float px, float py, float a, float b) {
    // degenerate cases
    if (a <= 0.0f) {
        out.x = 0.0f;
        out.y = py >= 0.0f ? b : -b;
        return;
    }
    if (b <= 0.0f) {
        out.x = px >= 0.0f ? a : -a;
        out.y = 0.0f;
        return;
    }

    const float a_sq = a * a;
    const float b_sq = b * b;

    // equation of ellipse: f(x, y) = (x/a)^2 + (y/b)^2 - 1 = 0
    // normal on surface: (df/dx, df/dy) = (2 x / a^2, 2 y / b^2)
    // closest point (x', y') on ellipse to point (x, y): (x', y') + t (x / a^2, y / b^2) = (x, y)
    // <=> (x', y') = (a^2 x / (t + a^2), b^2 y / (t + b^2))
    // requiring the point to be on the ellipse: g(t) = (a x / (t + a^2))^2 + (b y / (t + b^2))^2 - 1 = 0

    // newton raphson iteration, starting at t = 0
    float t = 0.0f;
    for (;;) {
        const float t_plus_a_sq = t + a_sq;
        const float t_plus_b_sq = t + b_sq;
        const float gx = (a * px) / t_plus_a_sq;
        const float gy = (b * py) / t_plus_b_sq;
        const float gt = gx * gx + gy * gy - 1.0f;

        // g(t) close enough to zero
        if (scalar::abs(gt) < 1e-6f) {
            out.x = (a_sq * px) / t_plus_a_sq;
            out.y = (b_sq * py) / t_plus_b_sq;
            return;
        }

        // dg/dt = g'(t) = -2 (a^2 x^2 / (t + a^2)^3 + b^2 y^2 / (t + b^2)^3)
        const float gt_accent = -2.0f * ((a_sq * px * px) / (t_plus_a_sq * t_plus_a_sq * t_plus_a_sq) +
                                         (b_sq * py * py) / (t_plus_b_sq * t_plus_b_sq * t_plus_b_sq));

        // t_n+1 = t_n - g(t) / g'(t)
        t = t - gt / gt_accent;
    }
}

uint32_t clamp_swing_twist(const SwingTwistConstraintPart &part, Quatf &io_swing, Quatf &io_twist) {
    uint32_t clamped_axis = 0;

    // w > 0 for consistent clamping
    const bool negate_swing = quatf::w(io_swing) < 0.0f;
    if (negate_swing) io_swing = quatf::scale(io_swing, -1.0f);
    const bool negate_twist = quatf::w(io_twist) < 0.0f;
    if (negate_twist) io_twist = quatf::scale(io_twist, -1.0f);

    // clamp twist
    if (part.rotation_flags & SwingTwistConstraintPart::RotationFlags::TWIST_X_LOCKED) {
        // twist axis is locked
        if (quatf::x(io_twist) != 0.0f) clamped_axis |= SwingTwistConstraintPart::ClampedAxis::TWIST_MIN | SwingTwistConstraintPart::ClampedAxis::TWIST_MAX;
        io_twist = quatf::identity();
    } else if ((part.rotation_flags & SwingTwistConstraintPart::RotationFlags::TWIST_X_FREE) == 0) {
        // twist has limits
        const float delta_min = part.sin_twist_half_min_angle - quatf::x(io_twist);
        const float delta_max = quatf::x(io_twist) - part.sin_twist_half_max_angle;
        if (delta_min > 0.0f || delta_max > 0.0f) {
            if (distance_to_min_shorter(delta_min, delta_max)) {
                io_twist = quatf::make(part.sin_twist_half_min_angle, 0.0f, 0.0f, part.cos_twist_half_min_angle);
                clamped_axis |= SwingTwistConstraintPart::ClampedAxis::TWIST_MIN;
            } else {
                io_twist = quatf::make(part.sin_twist_half_max_angle, 0.0f, 0.0f, part.cos_twist_half_max_angle);
                clamped_axis |= SwingTwistConstraintPart::ClampedAxis::TWIST_MAX;
            }
        }
    }

    // clamp swing
    if (part.rotation_flags & SwingTwistConstraintPart::RotationFlags::SWING_Y_LOCKED) {
        if (part.rotation_flags & SwingTwistConstraintPart::RotationFlags::SWING_Z_LOCKED) {
            // both swing y and z are locked
            if (quatf::y(io_swing) != 0.0f) clamped_axis |= SwingTwistConstraintPart::ClampedAxis::SWING_Y_MIN | SwingTwistConstraintPart::ClampedAxis::SWING_Y_MAX;
            if (quatf::z(io_swing) != 0.0f) clamped_axis |= SwingTwistConstraintPart::ClampedAxis::SWING_Z_MIN | SwingTwistConstraintPart::ClampedAxis::SWING_Z_MAX;
            io_swing = quatf::identity();
        } else {
            // only swing y is locked
            if (quatf::y(io_swing) != 0.0f) clamped_axis |= SwingTwistConstraintPart::ClampedAxis::SWING_Y_MIN | SwingTwistConstraintPart::ClampedAxis::SWING_Y_MAX;
            const float delta_min = part.sin_swing_z_half_min_angle - quatf::z(io_swing);
            const float delta_max = quatf::z(io_swing) - part.sin_swing_z_half_max_angle;
            if (delta_min > 0.0f || delta_max > 0.0f) {
                if (distance_to_min_shorter(delta_min, delta_max)) {
                    io_swing = quatf::make(0.0f, 0.0f, part.sin_swing_z_half_min_angle, part.cos_swing_z_half_min_angle);
                    clamped_axis |= SwingTwistConstraintPart::ClampedAxis::SWING_Z_MIN;
                } else {
                    io_swing = quatf::make(0.0f, 0.0f, part.sin_swing_z_half_max_angle, part.cos_swing_z_half_max_angle);
                    clamped_axis |= SwingTwistConstraintPart::ClampedAxis::SWING_Z_MAX;
                }
            } else if (clamped_axis & SwingTwistConstraintPart::ClampedAxis::SWING_Y_MIN) {
                const float z = quatf::z(io_swing);
                io_swing = quatf::make(0.0f, 0.0f, z, scalar::sqrt(1.0f - z * z));
            }
        }
    } else if (part.rotation_flags & SwingTwistConstraintPart::RotationFlags::SWING_Z_LOCKED) {
        // only swing z is locked
        if (quatf::z(io_swing) != 0.0f) clamped_axis |= SwingTwistConstraintPart::ClampedAxis::SWING_Z_MIN | SwingTwistConstraintPart::ClampedAxis::SWING_Z_MAX;
        const float delta_min = part.sin_swing_y_half_min_angle - quatf::y(io_swing);
        const float delta_max = quatf::y(io_swing) - part.sin_swing_y_half_max_angle;
        if (delta_min > 0.0f || delta_max > 0.0f) {
            if (distance_to_min_shorter(delta_min, delta_max)) {
                io_swing = quatf::make(0.0f, part.sin_swing_y_half_min_angle, 0.0f, part.cos_swing_y_half_min_angle);
                clamped_axis |= SwingTwistConstraintPart::ClampedAxis::SWING_Y_MIN;
            } else {
                io_swing = quatf::make(0.0f, part.sin_swing_y_half_max_angle, 0.0f, part.cos_swing_y_half_max_angle);
                clamped_axis |= SwingTwistConstraintPart::ClampedAxis::SWING_Y_MAX;
            }
        } else if (clamped_axis & SwingTwistConstraintPart::ClampedAxis::SWING_Z_MIN) {
            const float y = quatf::y(io_swing);
            io_swing = quatf::make(0.0f, y, 0.0f, scalar::sqrt(1.0f - y * y));
        }
    } else {
        // two degrees of freedom in swing
        if (part.swing_type == SwingType::CONE) {
            // ellipse limit: inside when (y/a)^2 + (z/b)^2 <= 1
            const float y = quatf::y(io_swing);
            const float z = quatf::z(io_swing);
            const float a = part.sin_swing_y_half_max_angle;
            const float b = part.sin_swing_z_half_max_angle;
            if (a > 0.0f && b > 0.0f) {
                const float ellipse_value = (y * y) / (a * a) + (z * z) / (b * b);
                if (ellipse_value > 1.0f) {
                    // project to the ellipse boundary
                    Vec2f closest;
                    get_closest_point_on_ellipse(closest, y, z, a, b);
                    const float new_w = scalar::sqrt(scalar::max(0.0f, 1.0f - closest.x * closest.x - closest.y * closest.y));
                    io_swing = quatf::make(0.0f, closest.x, closest.y, new_w);
                    clamped_axis |= SwingTwistConstraintPart::ClampedAxis::SWING_Y_MIN | SwingTwistConstraintPart::ClampedAxis::SWING_Y_MAX | SwingTwistConstraintPart::ClampedAxis::SWING_Z_MIN | SwingTwistConstraintPart::ClampedAxis::SWING_Z_MAX;
                }
            }
        } else {
            // pyramid limit: clamp y and z independently, y/2 = atan2(q.y, q.w) and z/2 = atan2(q.z, q.w)
            const float half_angle_y = scalar::atan2(quatf::y(io_swing), quatf::w(io_swing));
            const float half_angle_z = scalar::atan2(quatf::z(io_swing), quatf::w(io_swing));

            const float clamped_half_y =
                scalar::max(part.swing_y_half_min_angle, scalar::min(part.swing_y_half_max_angle, half_angle_y));
            const float clamped_half_z =
                scalar::max(part.swing_z_half_min_angle, scalar::min(part.swing_z_half_max_angle, half_angle_z));

            if (half_angle_y != clamped_half_y || half_angle_z != clamped_half_z) {
                // rebuild the quaternion without introducing twist: [0, sin_y cos_z, cos_y sin_z, cos_y cos_z] (normalized)
                const float sin_y = scalar::sin(clamped_half_y);
                const float cos_y = scalar::cos(clamped_half_y);
                const float sin_z = scalar::sin(clamped_half_z);
                const float cos_z = scalar::cos(clamped_half_z);
                const float new_y = sin_y * cos_z;
                const float new_z = cos_y * sin_z;
                const float new_w = cos_y * cos_z;
                const float len = scalar::sqrt(new_y * new_y + new_z * new_z + new_w * new_w);
                io_swing = quatf::make(0.0f, new_y / len, new_z / len, new_w / len);
                clamped_axis |= SwingTwistConstraintPart::ClampedAxis::SWING_Y_MIN | SwingTwistConstraintPart::ClampedAxis::SWING_Y_MAX | SwingTwistConstraintPart::ClampedAxis::SWING_Z_MIN | SwingTwistConstraintPart::ClampedAxis::SWING_Z_MAX;
            }
        }
    }

    // flip sign back
    if (negate_swing) io_swing = quatf::scale(io_swing, -1.0f);
    if (negate_twist) io_twist = quatf::scale(io_twist, -1.0f);

    return clamped_axis;
}

static Vec3f angular_rate(Quatf q, float gx, float gy, float gz, float gw) {
    const float x = quatf::x(q);
    const float y = quatf::y(q);
    const float z = quatf::z(q);
    const float w = quatf::w(q);
    return vec3f::make(0.5f * (gx * w - gy * z + gz * y - gw * x), 0.5f * (gx * z + gy * w - gz * x - gw * y),
                       0.5f * (gy * x - gx * y + gz * w - gw * z));
}

static SwingAngle pyramid_swing(Quatf relative, float numerator, float nx, float ny, float nz, float nw) {
    const float z = quatf::z(relative);
    const float w = quatf::w(relative);
    const float denominator = w * w + z * z;
    const float angle = 2.0f * scalar::atan2(numerator, denominator);
    const float squared = numerator * numerator + denominator * denominator;
    if (squared <= 1000.0f * scalar::FLOAT_MIN_NORMAL) return {angle, vec3f::zero()};
    const float scale = 2.0f / squared;
    const float dz = 2.0f * z;
    const float dw = 2.0f * w;
    return {angle, angular_rate(relative, scale * denominator * nx, scale * denominator * ny, scale * (denominator * nz - numerator * dz),
                                scale * (denominator * nw - numerator * dw))};
}

SwingAngle pyramid_swing_x(Quatf relative) {
    const float x = quatf::x(relative);
    const float y = quatf::y(relative);
    const float z = quatf::z(relative);
    const float w = quatf::w(relative);
    return pyramid_swing(relative, w * x - z * y, w, -z, -y, x);
}

SwingAngle pyramid_swing_y(Quatf relative) {
    const float x = quatf::x(relative);
    const float y = quatf::y(relative);
    const float z = quatf::z(relative);
    const float w = quatf::w(relative);
    return pyramid_swing(relative, w * y + z * x, z, w, x, y);
}

ConeMargin elliptical_cone_margin(Quatf relative, float half_angle_x, float half_angle_y) {
    const float x = quatf::x(relative);
    const float y = quatf::y(relative);
    const float z = quatf::z(relative);
    const float w = quatf::w(relative);
    const float twist_length = scalar::sqrt(w * w + z * z);
    const float swing_sine = scalar::sqrt(x * x + y * y);
    const float swing = 2.0f * scalar::atan2(swing_sine, twist_length);
    if (swing_sine * twist_length <= 1000.0f * scalar::FLOAT_MIN_NORMAL) {
        return {scalar::min(half_angle_x, half_angle_y) - swing, vec3f::zero()};
    }

    const float cos_direction = (w * x - z * y) / (twist_length * swing_sine);
    const float sin_direction = (w * y + z * x) / (twist_length * swing_sine);
    const float sin_half_x = scalar::sin(0.5f * half_angle_x);
    const float sin_half_y = scalar::sin(0.5f * half_angle_y);
    const float inv_x = 1.0f / (sin_half_x * sin_half_x);
    const float inv_y = 1.0f / (sin_half_y * sin_half_y);
    const float edge_sine = 1.0f / scalar::sqrt(cos_direction * cos_direction * inv_x + sin_direction * sin_direction * inv_y);

    float edge = scalar::PI;
    float edge_slope = 0.0f;
    if (edge_sine < 1.0f) {
        const float edge_cosine = scalar::sqrt(1.0f - edge_sine * edge_sine);
        edge = 2.0f * scalar::atan2(edge_sine, edge_cosine);
        const float edge_sine_slope = -edge_sine * edge_sine * edge_sine * sin_direction * cos_direction * (inv_y - inv_x);
        edge_slope = 2.0f * edge_sine_slope / edge_cosine;
    }

    const float cot_swing = (twist_length * twist_length - swing_sine * swing_sine) / (2.0f * twist_length * swing_sine);
    const Vec3f radial = vec3f::make(cos_direction, sin_direction, 0.0f);
    const Vec3f direction_rate = vec3f::make(-cot_swing * sin_direction, cot_swing * cos_direction, 1.0f);
    return {edge - swing, vec3f::scale_and_add(radial, direction_rate, -edge_slope)};
}

Vec3f cone_swing_axis(Vec3f cone_axis, Vec3f twist_axis) {
    const Vec3f axis = vec3f::cross(cone_axis, twist_axis);
    const float squared = vec3f::squared_length(axis);
    if (squared > 1000.0f * scalar::FLOAT_MIN_NORMAL) return vec3f::scale(axis, 1.0f / scalar::sqrt(squared));
    return vec3f::dot(cone_axis, twist_axis) < 0.0f ? vec3f::perpendicular(cone_axis) : vec3f::zero();
}

Quatf twist_axis_onto_z() { return quatf::make(0.5f, 0.5f, 0.5f, 0.5f); }

SwingTwistLimits make_limits(uint32_t rotation_flags, SwingType swing_type, float twist_min_angle, float twist_max_angle, float swing_x_min_angle,
                             float swing_x_max_angle, float swing_y_min_angle, float swing_y_max_angle) {
    const bool twist_locked = (rotation_flags & SwingTwistConstraintPart::RotationFlags::TWIST_X_LOCKED) != 0;
    const uint32_t locked_flags[2] = {SwingTwistConstraintPart::RotationFlags::SWING_Y_LOCKED, SwingTwistConstraintPart::RotationFlags::SWING_Z_LOCKED};
    const uint32_t free_flags[2] = {SwingTwistConstraintPart::RotationFlags::SWING_Y_FREE, SwingTwistConstraintPart::RotationFlags::SWING_Z_FREE};
    const float min_angles[2] = {swing_x_min_angle, swing_y_min_angle};
    const float max_angles[2] = {swing_x_max_angle, swing_y_max_angle};

    SwingTwistLimits limits = {};
    limits.twist = (rotation_flags & SwingTwistConstraintPart::RotationFlags::TWIST_X_FREE) == 0;
    limits.lower_twist = twist_locked ? 0.0f : twist_min_angle;
    limits.upper_twist = twist_locked ? 0.0f : twist_max_angle;

    const bool any_locked = (rotation_flags & (locked_flags[0] | locked_flags[1])) != 0;
    if ((rotation_flags & SwingTwistConstraintPart::RotationFlags::SWING_YZ_FREE) == SwingTwistConstraintPart::RotationFlags::SWING_YZ_FREE) {
        limits.swing = SwingRows::NONE;
    } else if (swing_type == SwingType::PYRAMID || any_locked) {
        limits.swing = SwingRows::PYRAMID;
    } else {
        limits.swing = SwingRows::CONE;
    }

    for (uint32_t k = 0; k < 2; k++) {
        const bool locked = (rotation_flags & locked_flags[k]) != 0;
        limits.cone_half_angles[k] = max_angles[k];
        limits.pyramid[k] = limits.swing == SwingRows::PYRAMID && (rotation_flags & free_flags[k]) == 0;
        limits.lower_swing[k] = locked ? 0.0f : min_angles[k];
        limits.upper_swing[k] = locked ? 0.0f : max_angles[k];
    }
    return limits;
}

void zero_impulses(SwingTwistRows &rows) {
    rows.lower_twist_impulse = 0.0f;
    rows.upper_twist_impulse = 0.0f;
    rows.swing_impulse = 0.0f;
    for (uint32_t k = 0; k < 2; k++) {
        rows.lower_swing_impulses[k] = 0.0f;
        rows.upper_swing_impulses[k] = 0.0f;
    }
}

static Vec3f normalize_or_zero(Vec3f v) {
    const float squared = vec3f::squared_length(v);
    return squared > 1000.0f * scalar::FLOAT_MIN_NORMAL ? vec3f::scale(v, 1.0f / scalar::sqrt(squared)) : vec3f::zero();
}

static bool is_circular_cone(const SwingTwistLimits &limits) { return limits.cone_half_angles[0] == limits.cone_half_angles[1]; }

static float cone_margin(const SwingTwistLimits &limits, Quatf relative) {
    if (is_circular_cone(limits)) return limits.cone_half_angles[0] - joint_solver::swing_angle(relative);
    return elliptical_cone_margin(relative, limits.cone_half_angles[0], limits.cone_half_angles[1]).margin;
}

static SwingAngle pyramid_swing_about(Quatf relative, uint32_t frame_axis) { return frame_axis == 0 ? pyramid_swing_x(relative) : pyramid_swing_y(relative); }

void prepare_rows(SwingTwistRows &rows, const SwingTwistLimits &limits, Quatf frame_a, Quatf frame_b, const Mat4f &inv_inertia_sum) {
    const Vec3f cone_axis = joint_solver::rotate(frame_a, vec3f::axis_z());
    const Vec3f twist_axis = joint_solver::rotate(frame_b, vec3f::axis_z());
    const Quatf relative = joint_solver::inverse_multiply(frame_a, frame_b);

    if (limits.twist) {
        const float x = quatf::x(relative);
        const float y = quatf::y(relative);
        const float z = quatf::z(relative);
        const float w = quatf::w(relative);
        const float twist_squared = z * z + w * w;
        const float tan_half_swing = twist_squared > 0.0f ? scalar::sqrt((x * x + y * y) / twist_squared) : 0.0f;
        const Vec3f swing_axis = normalize_or_zero(vec3f::cross(cone_axis, twist_axis));
        const Vec3f perpendicular_axis = vec3f::cross(swing_axis, cone_axis);
        rows.twist_jacobian = vec3f::scale_and_add(cone_axis, perpendicular_axis, tan_half_swing);
        rows.twist_mass = joint_rows::angular_mass(inv_inertia_sum, rows.twist_jacobian);
    } else {
        rows.twist_jacobian = vec3f::zero();
        rows.lower_twist_impulse = 0.0f;
        rows.upper_twist_impulse = 0.0f;
    }

    if (limits.swing == SwingRows::CONE) {
        const float half_x = limits.cone_half_angles[0];
        const float half_y = limits.cone_half_angles[1];
        rows.swing_axis = is_circular_cone(limits) ? cone_swing_axis(cone_axis, twist_axis)
                                                   : joint_solver::rotate(frame_a, elliptical_cone_margin(relative, half_x, half_y).swing_axis);
        rows.swing_mass = joint_rows::angular_mass(inv_inertia_sum, rows.swing_axis);
    } else {
        rows.swing_axis = vec3f::zero();
        rows.swing_impulse = 0.0f;
    }

    for (uint32_t k = 0; k < 2; k++) {
        if (limits.pyramid[k]) {
            rows.pyramid_jacobians[k] = joint_solver::rotate(frame_a, pyramid_swing_about(relative, k).jacobian);
            rows.pyramid_masses[k] = joint_rows::angular_mass(inv_inertia_sum, rows.pyramid_jacobians[k]);
        } else {
            rows.pyramid_jacobians[k] = vec3f::zero();
            rows.lower_swing_impulses[k] = 0.0f;
            rows.upper_swing_impulses[k] = 0.0f;
        }
    }
}

Vec3f accumulated_impulse(const SwingTwistRows &rows) {
    Vec3f impulse = vec3f::scale(rows.swing_axis, -rows.swing_impulse);
    impulse = vec3f::scale_and_add(impulse, rows.twist_jacobian, rows.lower_twist_impulse - rows.upper_twist_impulse);
    for (uint32_t k = 0; k < 2; k++) {
        impulse = vec3f::scale_and_add(impulse, rows.pyramid_jacobians[k], rows.lower_swing_impulses[k] - rows.upper_swing_impulses[k]);
    }
    return impulse;
}

void solve_rows(SwingTwistRows &rows, AngularRows &angular, const SwingTwistLimits &limits, Quatf relative, const Softness &softness, bool use_bias,
                float inv_substep_time) {
    if (limits.twist) {
        joint_rows::solve_angular_limit_pair(angular, rows.lower_twist_impulse, rows.upper_twist_impulse, joint_solver::twist_angle(relative),
                                             limits.lower_twist, limits.upper_twist, rows.twist_jacobian, rows.twist_mass, softness, use_bias,
                                             inv_substep_time);
    }

    if (limits.swing == SwingRows::CONE) {
        const float swing_cdot = -vec3f::dot(angular.cdot, rows.swing_axis);
        const float delta_impulse = joint_rows::solve_angular_limit(rows.swing_impulse, cone_margin(limits, relative), swing_cdot, rows.swing_mass, softness,
                                                                    use_bias, inv_substep_time);
        joint_rows::apply_angular(angular, rows.swing_axis, -delta_impulse);
    } else if (limits.swing == SwingRows::PYRAMID) {
        for (uint32_t k = 0; k < 2; k++) {
            if (!limits.pyramid[k]) continue;
            joint_rows::solve_angular_limit_pair(angular, rows.lower_swing_impulses[k], rows.upper_swing_impulses[k], pyramid_swing_about(relative, k).angle,
                                                 limits.lower_swing[k], limits.upper_swing[k], rows.pyramid_jacobians[k], rows.pyramid_masses[k], softness,
                                                 use_bias, inv_substep_time);
        }
    }
}

}  // namespace swing_twist_constraint_part

TUMBLE_NAMESPACE_END
