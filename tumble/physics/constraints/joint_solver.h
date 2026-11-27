#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/constraints/constraint_part/softness.h"
#include "tumble/physics/constraints/constraint_part/spring_settings.h"
#include "tumble/physics/constraints/solver_delta.h"

TUMBLE_NAMESPACE_BEGIN

struct JointContext {
    const SolverDelta *deltas;
    uint32_t static_slot;
    uint32_t step_stamp;
    float substep_time;
    float inv_substep_time;
    bool warm_starting;
};

struct JointBody {
    MotionProperties *motion_properties;
    uint32_t delta_slot;
    bool dynamic;
};

struct JointVelocities {
    Vec3f linear_a;
    Vec3f angular_a;
    Vec3f linear_b;
    Vec3f angular_b;
};

namespace joint_solver {

inline JointBody prepare_body(RigidBody &body, uint32_t static_slot) {
    const bool moving = body.motion_type != MotionType::STATIC;
    return {moving ? &body.motion_properties : nullptr, body.active_index != sleep::INACTIVE_BODY_INDEX ? body.active_index : static_slot,
            body.motion_type == MotionType::DYNAMIC};
}

inline float inv_mass(const RigidBody &body) { return body.motion_type == MotionType::DYNAMIC ? body.motion_properties.inv_mass : 0.0f; }

inline Mat4f inv_inertia(RigidBody &body, uint32_t step_stamp) {
    if (body.motion_type != MotionType::DYNAMIC) return mat4f::zero();
    return motion_properties::get_world_inverse_inertia(body.motion_properties, body.quaternion, step_stamp);
}

inline JointVelocities load_velocities(const JointBody &a, const JointBody &b) {
    const Vec3f zero = vec3f::zero();
    return {a.motion_properties != nullptr ? a.motion_properties->linear_velocity : zero,
            a.motion_properties != nullptr ? a.motion_properties->angular_velocity : zero,
            b.motion_properties != nullptr ? b.motion_properties->linear_velocity : zero,
            b.motion_properties != nullptr ? b.motion_properties->angular_velocity : zero};
}

inline void store_velocities(const JointBody &a, const JointBody &b, const JointVelocities &v) {
    if (a.dynamic) {
        a.motion_properties->linear_velocity =
            motion_properties::apply_translation_dof_constraint(v.linear_a, a.motion_properties->allowed_degrees_of_freedom);
        a.motion_properties->angular_velocity = v.angular_a;
    }
    if (b.dynamic) {
        b.motion_properties->linear_velocity =
            motion_properties::apply_translation_dof_constraint(v.linear_b, b.motion_properties->allowed_degrees_of_freedom);
        b.motion_properties->angular_velocity = v.angular_b;
    }
}

inline const SolverDelta &delta(const JointContext &context, const JointBody &body) { return context.deltas[body.delta_slot]; }

inline Vec3f rotate(Quatf q, Vec3f v) { return vec3f::transform_quat(v, q); }

inline Quatf inverse_multiply(Quatf a, Quatf b) { return quatf::multiply(quatf::conjugate(a), b); }

inline Vec3f delta_rotation_to(Quatf q, Quatf target) {
    const Quatf s = quatf::dot(q, target) < 0.0f ? quatf::scale(q, -1.0f) : q;
    const Quatf difference = {v4f::sub(target.v, s.v)};
    return vec3f::scale(quatf::xyz(quatf::multiply(difference, quatf::conjugate(s))), 2.0f);
}

inline float twist_angle(Quatf q) {
    const float twist = quatf::w(q) < 0.0f ? scalar::atan2(-quatf::z(q), -quatf::w(q)) : scalar::atan2(quatf::z(q), quatf::w(q));
    return 2.0f * twist;
}

inline float swing_angle(Quatf q) {
    const float x = scalar::sqrt(quatf::z(q) * quatf::z(q) + quatf::w(q) * quatf::w(q));
    const float y = scalar::sqrt(quatf::x(q) * quatf::x(q) + quatf::y(q) * quatf::y(q));
    return 2.0f * scalar::atan2(y, x);
}

inline float unwind_angle(float radians) {
    const float turns = scalar::floor(radians * (0.5f / scalar::PI) + 0.5f);
    return radians - turns * (2.0f * scalar::PI);
}

inline Vec3f solve_point_constraint(float inv_mass_a, float inv_mass_b, const Mat4f &inv_inertia_a, const Mat4f &inv_inertia_b, Vec3f r_a,
                                    Vec3f r_b, Vec3f rhs) {
    const Mat4f r_a_cross = mat4f::cross_product_matrix(r_a);
    const Mat4f r_b_cross = mat4f::cross_product_matrix(r_b);
    Mat4f k = mat4f::add(mat4f::multiply3x3_right_transposed(mat4f::multiply3x3(r_a_cross, inv_inertia_a), r_a_cross),
                         mat4f::multiply3x3_right_transposed(mat4f::multiply3x3(r_b_cross, inv_inertia_b), r_b_cross));
    const float mass = inv_mass_a + inv_mass_b;
    for (int i = 0; i < 3; i++) mat4f::set_element(k, i, i, mat4f::element(k, i, i) + mass);
    Mat4f inverse;
    if (!mat4f::invert3x3(inverse, k)) return vec3f::zero();
    return mat4f::multiply3x3_vec(inverse, rhs);
}

inline bool turns_about(const Mat4f &inv_inertia_sum, uint32_t axis) { return mat4f::element(inv_inertia_sum, axis, axis) > 0.0f; }

inline bool can_rotate(const Mat4f &inv_inertia_sum) {
    return turns_about(inv_inertia_sum, 0) || turns_about(inv_inertia_sum, 1) || turns_about(inv_inertia_sum, 2);
}

inline Mat4f invert_on_turning_axes(const Mat4f &inv_inertia_sum) {
    Mat4f padded = inv_inertia_sum;
    for (uint32_t axis = 0; axis < 3; axis++) {
        if (!turns_about(inv_inertia_sum, axis)) mat4f::set_element(padded, axis, axis, 1.0f);
    }
    Mat4f inverse;
    if (!mat4f::invert3x3(inverse, padded)) return mat4f::zero();
    for (uint32_t axis = 0; axis < 3; axis++) {
        if (turns_about(inv_inertia_sum, axis)) continue;
        for (uint32_t other = 0; other < 3; other++) {
            mat4f::set_element(inverse, axis, other, 0.0f);
            mat4f::set_element(inverse, other, axis, 0.0f);
        }
    }
    return inverse;
}

struct Vec2Solve {
    float x;
    float y;
};

inline Vec2Solve solve2(float k11, float k12, float k22, float b1, float b2) {
    const float determinant = k11 * k22 - k12 * k12;
    if (determinant <= 1000.0f * scalar::FLOAT_MIN_NORMAL) {
        const float trace = k11 + k22;
        if (trace <= 1000.0f * scalar::FLOAT_MIN_NORMAL) return {0.0f, 0.0f};
        const float inv_trace_squared = 1.0f / (trace * trace);
        return {inv_trace_squared * (k11 * b1 + k12 * b2), inv_trace_squared * (k12 * b1 + k22 * b2)};
    }
    const float inv_determinant = 1.0f / determinant;
    return {inv_determinant * (k22 * b1 - k12 * b2), inv_determinant * (k11 * b2 - k12 * b1)};
}

inline Softness spring_softness(const SpringSettings &spring, float effective_mass, float substep_time) {
    if (spring.mode == SpringMode::FREQUENCY_AND_DAMPING) {
        return spring.frequency_or_stiffness > 0.0f ? softness::make(spring.frequency_or_stiffness, spring.damping, substep_time)
                                                    : Softness{0.0f, 0.0f, 0.0f};
    }
    const float stiffness = spring.frequency_or_stiffness;
    const float damping = spring.damping;
    if (stiffness <= 0.0f && damping <= 0.0f) return {0.0f, 0.0f, 0.0f};
    const float a = effective_mass > 0.0f ? substep_time * (damping + substep_time * stiffness) / effective_mass : 0.0f;
    return {stiffness / (damping + substep_time * stiffness), a / (1.0f + a), 1.0f / (1.0f + a)};
}

inline bool has_spring(const SpringSettings &spring) {
    return spring.frequency_or_stiffness > 0.0f || (spring.mode == SpringMode::STIFFNESS_AND_DAMPING && spring.damping > 0.0f);
}

}  // namespace joint_solver

TUMBLE_NAMESPACE_END
