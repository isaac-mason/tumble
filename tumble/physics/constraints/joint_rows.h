#pragma once

#include "tumble/config.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/constraints/joint_solver.h"

TUMBLE_NAMESPACE_BEGIN

struct AxialRow {
    Vec3f axis;
    Vec3f s_a;
    Vec3f s_b;
    Vec3f r_a_plus_d;
    Vec3f r_b;
};

struct AngularRows {
    Mat4f inv_inertia_sum;
    Vec3f cdot;
    Vec3f impulse;
};

namespace joint_rows {

inline AxialRow axial_row(Vec3f axis, Vec3f r_a_plus_d, Vec3f r_b) {
    return {axis, vec3f::cross(r_a_plus_d, axis), vec3f::cross(r_b, axis), r_a_plus_d, r_b};
}

inline float axial_mass(const ConstraintBase &base, Vec3f s_a, Vec3f s_b) {
    const float k = base.inv_mass_a + base.inv_mass_b + vec3f::dot(s_a, mat4f::multiply3x3_vec(base.inv_inertia_a, s_a)) +
                    vec3f::dot(s_b, mat4f::multiply3x3_vec(base.inv_inertia_b, s_b));
    return k > 0.0f ? 1.0f / k : 0.0f;
}

inline Vec3f relative_velocity(const JointVelocities &v, Vec3f r_a_plus_d, Vec3f r_b) {
    return vec3f::subtract(vec3f::subtract(vec3f::add(v.linear_b, vec3f::cross(v.angular_b, r_b)), v.linear_a), vec3f::cross(v.angular_a, r_a_plus_d));
}

inline float axial_speed(const JointVelocities &v, const AxialRow &row) { return vec3f::dot(relative_velocity(v, row.r_a_plus_d, row.r_b), row.axis); }

inline void apply_axial_impulse(JointVelocities &v, const ConstraintBase &base, const AxialRow &row, float impulse) {
    v.linear_a = vec3f::scale_and_add(v.linear_a, row.axis, -base.inv_mass_a * impulse);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::scale(row.s_a, impulse)));
    v.linear_b = vec3f::scale_and_add(v.linear_b, row.axis, base.inv_mass_b * impulse);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::scale(row.s_b, impulse)));
}

inline void solve_axial_drive(JointVelocities &v, const ConstraintBase &base, const AxialRow &row, float mass, float &accumulated, float c,
                              float target_velocity, const Softness &softness, float min_impulse, float max_impulse) {
    const float cdot = axial_speed(v, row) - target_velocity;
    const float old_impulse = accumulated;
    const float unclamped = old_impulse - softness.mass_scale * mass * (cdot + softness.bias_rate * c) - softness.impulse_scale * old_impulse;
    accumulated = scalar::min(scalar::max(unclamped, min_impulse), max_impulse);
    apply_axial_impulse(v, base, row, accumulated - old_impulse);
}

inline void solve_axial_motor(JointVelocities &v, const ConstraintBase &base, const AxialRow &row, float mass, float &accumulated, float speed,
                              float lower, float upper) {
    const float cdot = axial_speed(v, row) - speed;
    const float old_impulse = accumulated;
    accumulated = scalar::min(scalar::max(old_impulse - mass * cdot, lower), upper);
    apply_axial_impulse(v, base, row, accumulated - old_impulse);
}

inline float solve_axial_limit(float &accumulated, float c, float cdot, float mass, const Softness &softness, bool soft, float inv_substep_time) {
    float bias = 0.0f;
    float mass_scale = 1.0f;
    float impulse_scale = 0.0f;
    if (c > 0.0f) {
        bias = c * inv_substep_time;
    } else if (soft) {
        bias = softness.bias_rate * c;
        mass_scale = softness.mass_scale;
        impulse_scale = softness.impulse_scale;
    }
    const float old_impulse = accumulated;
    accumulated = scalar::max(old_impulse - mass_scale * mass * (cdot + bias) - impulse_scale * old_impulse, 0.0f);
    return accumulated - old_impulse;
}

inline void solve_axial_limits(JointVelocities &v, const ConstraintBase &base, const AxialRow &row, float mass, float &lower_impulse, float &upper_impulse,
                               float translation, float lower, float upper, const Softness &softness, bool soft, float inv_substep_time) {
    const float speculative_distance = 0.25f * (upper - lower);

    const float lower_c = translation - lower;
    if (lower_c < speculative_distance) {
        const float impulse = solve_axial_limit(lower_impulse, lower_c, axial_speed(v, row), mass, softness, soft, inv_substep_time);
        apply_axial_impulse(v, base, row, impulse);
    } else {
        lower_impulse = 0.0f;
    }

    const float upper_c = upper - translation;
    if (upper_c < speculative_distance) {
        const float impulse = solve_axial_limit(upper_impulse, upper_c, -axial_speed(v, row), mass, softness, soft, inv_substep_time);
        apply_axial_impulse(v, base, row, -impulse);
    } else {
        upper_impulse = 0.0f;
    }
}

inline void solve_axis_pair_lock(JointVelocities &v, const ConstraintBase &base, Vec3f axis_y, Vec3f axis_z, float c_y, float c_z, Vec3f r_a_plus_d,
                                 Vec3f r_b, float &impulse_y, float &impulse_z, bool use_bias) {
    float bias_y = 0.0f;
    float bias_z = 0.0f;
    float mass_scale = 1.0f;
    float impulse_scale = 0.0f;
    if (use_bias) {
        bias_y = base.softness.bias_rate * c_y;
        bias_z = base.softness.bias_rate * c_z;
        mass_scale = base.softness.mass_scale;
        impulse_scale = base.softness.impulse_scale;
    }

    const Vec3f velocity = relative_velocity(v, r_a_plus_d, r_b);

    const Vec3f s_a_y = vec3f::cross(r_a_plus_d, axis_y);
    const Vec3f s_b_y = vec3f::cross(r_b, axis_y);
    const Vec3f s_a_z = vec3f::cross(r_a_plus_d, axis_z);
    const Vec3f s_b_z = vec3f::cross(r_b, axis_z);

    const float mass_sum = base.inv_mass_a + base.inv_mass_b;
    const float kyy = mass_sum + vec3f::dot(s_a_y, mat4f::multiply3x3_vec(base.inv_inertia_a, s_a_y)) +
                      vec3f::dot(s_b_y, mat4f::multiply3x3_vec(base.inv_inertia_b, s_b_y));
    const float kyz = vec3f::dot(s_a_y, mat4f::multiply3x3_vec(base.inv_inertia_a, s_a_z)) +
                      vec3f::dot(s_b_y, mat4f::multiply3x3_vec(base.inv_inertia_b, s_b_z));
    const float kzz = mass_sum + vec3f::dot(s_a_z, mat4f::multiply3x3_vec(base.inv_inertia_a, s_a_z)) +
                      vec3f::dot(s_b_z, mat4f::multiply3x3_vec(base.inv_inertia_b, s_b_z));

    const joint_solver::Vec2Solve solution =
        joint_solver::solve2(kyy, kyz, kzz, vec3f::dot(axis_y, velocity) + bias_y, vec3f::dot(axis_z, velocity) + bias_z);
    const float delta_y = -mass_scale * solution.x - impulse_scale * impulse_y;
    const float delta_z = -mass_scale * solution.y - impulse_scale * impulse_z;
    impulse_y += delta_y;
    impulse_z += delta_z;

    const Vec3f impulse = vec3f::add(vec3f::scale(axis_y, delta_y), vec3f::scale(axis_z, delta_z));
    v.linear_a = vec3f::scale_and_add(v.linear_a, impulse, -base.inv_mass_a);
    v.angular_a =
        vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::add(vec3f::scale(s_a_y, delta_y), vec3f::scale(s_a_z, delta_z))));
    v.linear_b = vec3f::scale_and_add(v.linear_b, impulse, base.inv_mass_b);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::add(vec3f::scale(s_b_y, delta_y), vec3f::scale(s_b_z, delta_z))));
}

inline void solve_point_lock(JointVelocities &v, const ConstraintBase &base, const SolverDelta &delta_a, const SolverDelta &delta_b, Vec3f r_a, Vec3f r_b,
                             Vec3f delta_center, Vec3f &accumulated, bool use_bias) {
    const Vec3f cdot = vec3f::subtract(vec3f::add(v.linear_b, vec3f::cross(v.angular_b, r_b)), vec3f::add(v.linear_a, vec3f::cross(v.angular_a, r_a)));

    Vec3f bias = vec3f::zero();
    float mass_scale = 1.0f;
    float impulse_scale = 0.0f;
    if (use_bias) {
        const Vec3f separation = vec3f::add(vec3f::add(vec3f::subtract(delta_b.position, delta_a.position), vec3f::subtract(r_b, r_a)), delta_center);
        bias = vec3f::scale(separation, base.softness.bias_rate);
        mass_scale = base.softness.mass_scale;
        impulse_scale = base.softness.impulse_scale;
    }

    const Vec3f solution =
        joint_solver::solve_point_constraint(base.inv_mass_a, base.inv_mass_b, base.inv_inertia_a, base.inv_inertia_b, r_a, r_b, vec3f::add(cdot, bias));
    const Vec3f impulse = vec3f::subtract(vec3f::scale(solution, -mass_scale), vec3f::scale(accumulated, impulse_scale));
    accumulated = vec3f::add(accumulated, impulse);

    v.linear_a = vec3f::scale_and_add(v.linear_a, impulse, -base.inv_mass_a);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::cross(r_a, impulse)));
    v.linear_b = vec3f::scale_and_add(v.linear_b, impulse, base.inv_mass_b);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::cross(r_b, impulse)));
}

inline void solve_rotation_lock(JointVelocities &v, const ConstraintBase &base, const Mat4f &angular_mass, Vec3f &accumulated, Quatf quat_a,
                                Quatf relative, Quatf target, bool use_bias) {
    Vec3f bias = vec3f::zero();
    float mass_scale = 1.0f;
    float impulse_scale = 0.0f;
    if (use_bias) {
        const Vec3f c = vec3f::negate(joint_solver::rotate(quat_a, joint_solver::delta_rotation_to(relative, target)));
        bias = vec3f::scale(c, base.softness.bias_rate);
        mass_scale = base.softness.mass_scale;
        impulse_scale = base.softness.impulse_scale;
    }

    const Vec3f cdot = vec3f::subtract(v.angular_b, v.angular_a);
    const Vec3f impulse =
        vec3f::subtract(vec3f::scale(mat4f::multiply3x3_vec(angular_mass, vec3f::add(cdot, bias)), -mass_scale), vec3f::scale(accumulated, impulse_scale));
    accumulated = vec3f::add(accumulated, impulse);

    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, impulse));
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, impulse));
}

inline float angular_mass(const Mat4f &inv_inertia_sum, Vec3f axis) {
    const float k = vec3f::dot(axis, mat4f::multiply3x3_vec(inv_inertia_sum, axis));
    return k > 0.0f ? 1.0f / k : 0.0f;
}

inline AngularRows angular_rows(const ConstraintBase &base, const JointVelocities &v) {
    return {mat4f::add(base.inv_inertia_a, base.inv_inertia_b), vec3f::subtract(v.angular_b, v.angular_a), vec3f::zero()};
}

inline void apply_angular(AngularRows &rows, Vec3f axis, float delta_impulse) {
    rows.cdot = vec3f::scale_and_add(rows.cdot, mat4f::multiply3x3_vec(rows.inv_inertia_sum, axis), delta_impulse);
    rows.impulse = vec3f::scale_and_add(rows.impulse, axis, delta_impulse);
}

inline void apply_angular_rows(JointVelocities &v, const ConstraintBase &base, const AngularRows &rows) {
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, rows.impulse));
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, rows.impulse));
}

inline float solve_angular_limit(float &accumulated, float c, float cdot, float mass, const Softness &softness, bool use_bias, float inv_substep_time) {
    float bias = 0.0f;
    float mass_scale = 1.0f;
    float impulse_scale = 0.0f;
    if (c > 0.0f) {
        bias = c * inv_substep_time;
    } else if (use_bias) {
        bias = softness.bias_rate * c;
        mass_scale = softness.mass_scale;
        impulse_scale = softness.impulse_scale;
    }
    const float old_impulse = accumulated;
    const float delta_impulse = scalar::max(-mass_scale * mass * (cdot + bias) - impulse_scale * old_impulse, -old_impulse);
    accumulated = old_impulse + delta_impulse;
    return delta_impulse;
}

inline void solve_angular_limit_pair(AngularRows &rows, float &lower_impulse, float &upper_impulse, float angle, float lower_angle, float upper_angle,
                                     Vec3f jacobian, float mass, const Softness &softness, bool use_bias, float inv_substep_time) {
    const float lower = solve_angular_limit(lower_impulse, angle - lower_angle, vec3f::dot(rows.cdot, jacobian), mass, softness, use_bias, inv_substep_time);
    apply_angular(rows, jacobian, lower);
    const float upper = solve_angular_limit(upper_impulse, upper_angle - angle, -vec3f::dot(rows.cdot, jacobian), mass, softness, use_bias, inv_substep_time);
    apply_angular(rows, jacobian, -upper);
}

inline void solve_angular_drive(AngularRows &rows, float &accumulated, Vec3f axis, float mass, const Softness &softness, float c, float target_velocity,
                                float min_impulse, float max_impulse) {
    const float old_impulse = accumulated;
    const float unclamped = old_impulse -
                            softness.mass_scale * mass * (vec3f::dot(rows.cdot, axis) - target_velocity + softness.bias_rate * c) -
                            softness.impulse_scale * old_impulse;
    accumulated = scalar::min(scalar::max(unclamped, min_impulse), max_impulse);
    apply_angular(rows, axis, accumulated - old_impulse);
}

inline void solve_angular_motor(AngularRows &rows, float &accumulated, Vec3f axis, float mass, float speed, float lower, float upper) {
    const float old_impulse = accumulated;
    accumulated = scalar::min(scalar::max(old_impulse - mass * (vec3f::dot(rows.cdot, axis) - speed), lower), upper);
    apply_angular(rows, axis, accumulated - old_impulse);
}

}  // namespace joint_rows

TUMBLE_NAMESPACE_END
