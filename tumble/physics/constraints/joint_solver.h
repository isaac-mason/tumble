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
#include "tumble/physics/constraints/body_state.h"

TUMBLE_NAMESPACE_BEGIN

struct JointContext {
    BodyState *states;
    uint32_t static_slot;
    uint32_t step_stamp;
    float substep_time;
    float inv_substep_time;
    bool warm_starting;
};

struct JointBody {
    uint32_t slot;
    uint32_t allowed_degrees_of_freedom;
    bool dynamic;
};

struct JointVelocities {
    Vec3f linear_a;
    Vec3f angular_a;
    Vec3f linear_b;
    Vec3f angular_b;
};

namespace joint_solver {

inline JointBody prepare_body(const Bodies &bodies, const RigidBody &body, uint32_t static_slot) {
    return {bodies::is_active(body) ? body.local_index : static_slot, bodies::sim(bodies, body).motion.allowed_degrees_of_freedom,
            body.motion_type == MotionType::DYNAMIC};
}

inline float inv_mass(const Bodies &bodies, const RigidBody &body) {
    return body.motion_type == MotionType::DYNAMIC ? bodies::sim(bodies, body).motion.inv_mass : 0.0f;
}

inline Mat4f inv_inertia(Bodies &bodies, const RigidBody &body, uint32_t step_stamp) {
    if (body.motion_type != MotionType::DYNAMIC) return mat4f::zero();
    BodySim &sim = bodies::sim(bodies, body);
    return motion_properties::get_world_inverse_inertia(sim.motion, sim.quaternion, step_stamp);
}

inline JointVelocities load_velocities(const JointContext &context, const JointBody &a, const JointBody &b) {
    const BodyState &state_a = context.states[a.slot];
    const BodyState &state_b = context.states[b.slot];
    return {state_a.linear_velocity, state_a.angular_velocity, state_b.linear_velocity, state_b.angular_velocity};
}

inline void store_velocities(const JointContext &context, const JointBody &a, const JointBody &b, const JointVelocities &v) {
    if (a.dynamic) {
        BodyState &state = context.states[a.slot];
        state.linear_velocity = motion_properties::apply_translation_dof_constraint(v.linear_a, a.allowed_degrees_of_freedom);
        state.angular_velocity = v.angular_a;
    }
    if (b.dynamic) {
        BodyState &state = context.states[b.slot];
        state.linear_velocity = motion_properties::apply_translation_dof_constraint(v.linear_b, b.allowed_degrees_of_freedom);
        state.angular_velocity = v.angular_b;
    }
}

inline const BodyState &delta(const JointContext &context, const JointBody &body) { return context.states[body.slot]; }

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

/** the response of one arm, r x I r x, as the six terms of the symmetric matrix */
struct ArmResponse {
    float xx, yy, zz, xy, xz, yz;
};

inline ArmResponse arm_response(const Mat4f &inv_inertia, Vec3f r) {
    const float rx = vec3f::x(r), ry = vec3f::y(r), rz = vec3f::z(r);
    const Vec3f cx = mat4f::axis(inv_inertia, 0), cy = mat4f::axis(inv_inertia, 1), cz = mat4f::axis(inv_inertia, 2);
    const float axy = rz * vec3f::y(cy) - ry * vec3f::y(cz);
    const float axz = rz * vec3f::z(cy) - ry * vec3f::z(cz);
    const Vec3f ay = vec3f::subtract(vec3f::scale(cz, rx), vec3f::scale(cx, rz));
    const Vec3f az = vec3f::subtract(vec3f::scale(cx, ry), vec3f::scale(cy, rx));
    return {axy * rz - axz * ry,
            vec3f::z(ay) * rx - vec3f::x(ay) * rz,
            vec3f::x(az) * ry - vec3f::y(az) * rx,
            vec3f::y(ay) * rz - vec3f::z(ay) * ry,
            vec3f::y(az) * rz - vec3f::z(az) * ry,
            vec3f::z(az) * rx - vec3f::x(az) * rz};
}

inline Vec3f solve_point_constraint(float inv_mass_a, float inv_mass_b, const Mat4f &inv_inertia_a, const Mat4f &inv_inertia_b, Vec3f r_a,
                                    Vec3f r_b, Vec3f rhs) {
    const ArmResponse a = arm_response(inv_inertia_a, r_a);
    const ArmResponse b = arm_response(inv_inertia_b, r_b);
    const float mass = inv_mass_a + inv_mass_b;
    const float kxx = a.xx + b.xx + mass;
    const float kyy = a.yy + b.yy + mass;
    const float kzz = a.zz + b.zz + mass;
    const float kxy = a.xy + b.xy;
    const float kxz = a.xz + b.xz;
    const float kyz = a.yz + b.yz;

    const float cxx = kyy * kzz - kyz * kyz;
    const float cyy = kxx * kzz - kxz * kxz;
    const float czz = kxx * kyy - kxy * kxy;
    const float cxy = kxz * kyz - kxy * kzz;
    const float cxz = kxy * kyz - kyy * kxz;
    const float cyz = kxy * kxz - kxx * kyz;

    const float determinant = kxx * cxx + kxy * cxy + kxz * cxz;
    if (scalar::abs(determinant) <= 1000.0f * scalar::FLOAT_MIN_NORMAL) return vec3f::zero();
    const float inv_determinant = 1.0f / determinant;
    const float x = vec3f::x(rhs), y = vec3f::y(rhs), z = vec3f::z(rhs);
    return vec3f::make(inv_determinant * (cxx * x + cxy * y + cxz * z), inv_determinant * (cxy * x + cyy * y + cyz * z),
                       inv_determinant * (cxz * x + cyz * y + czz * z));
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
