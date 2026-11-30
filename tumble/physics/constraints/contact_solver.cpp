#include "tumble/physics/constraints/contact_solver.h"

#include <stddef.h>

#include "tumble/math/mat4f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/simd.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/manifold/manifold.h"

TUMBLE_NAMESPACE_BEGIN

namespace contact_solver {

static_assert(offsetof(MotionProperties, angular_velocity) == offsetof(MotionProperties, linear_velocity) + 4 * sizeof(float));
static_assert(offsetof(MotionProperties, linear_velocity) == 0);

namespace {

struct W3 {
    V128 x;
    V128 y;
    V128 z;
};

inline W3 load3(const V128 *v) { return {v[0], v[1], v[2]}; }
inline W3 add(const W3 &a, const W3 &b) { return {v4f::add(a.x, b.x), v4f::add(a.y, b.y), v4f::add(a.z, b.z)}; }
inline W3 sub(const W3 &a, const W3 &b) { return {v4f::sub(a.x, b.x), v4f::sub(a.y, b.y), v4f::sub(a.z, b.z)}; }
inline W3 scale(const W3 &a, V128 s) { return {v4f::mul(a.x, s), v4f::mul(a.y, s), v4f::mul(a.z, s)}; }
inline V128 dot(const W3 &a, const W3 &b) { return v4f::add(v4f::add(v4f::mul(a.x, b.x), v4f::mul(a.y, b.y)), v4f::mul(a.z, b.z)); }
inline W3 cross(const W3 &a, const W3 &b) {
    return {v4f::sub(v4f::mul(a.y, b.z), v4f::mul(a.z, b.y)), v4f::sub(v4f::mul(a.z, b.x), v4f::mul(a.x, b.z)),
            v4f::sub(v4f::mul(a.x, b.y), v4f::mul(a.y, b.x))};
}

struct WQuat {
    W3 xyz;
    V128 w;
};

inline W3 rotate(const WQuat &q, const W3 &v) {
    const W3 t = scale(cross(q.xyz, v), v4f::splat(2.0f));
    return add(add(v, scale(t, q.w)), cross(q.xyz, t));
}

inline void transpose(V128 r0, V128 r1, V128 r2, V128 r3, V128 &x, V128 &y, V128 &z, V128 &w) {
    const V128 t0 = v4f::shuffle2<0, 1, 4, 5>(r0, r1);
    const V128 t1 = v4f::shuffle2<2, 3, 6, 7>(r0, r1);
    const V128 t2 = v4f::shuffle2<0, 1, 4, 5>(r2, r3);
    const V128 t3 = v4f::shuffle2<2, 3, 6, 7>(r2, r3);
    x = v4f::shuffle2<0, 2, 4, 6>(t0, t2);
    y = v4f::shuffle2<1, 3, 5, 7>(t0, t2);
    z = v4f::shuffle2<0, 2, 4, 6>(t1, t3);
    w = v4f::shuffle2<1, 3, 5, 7>(t1, t3);
}

template <Vec3f BodyState::*FIELD>
inline W3 gather(const BodyState *states, const uint32_t *slots) {
    V128 x, y, z, w;
    transpose((states[slots[0]].*FIELD).v, (states[slots[1]].*FIELD).v, (states[slots[2]].*FIELD).v, (states[slots[3]].*FIELD).v, x, y, z, w);
    return {x, y, z};
}

template <Vec3f BodyState::*FIELD>
inline void scatter(BodyState *states, const uint32_t *slots, const W3 &v) {
    V128 r0, r1, r2, r3;
    transpose(v.x, v.y, v.z, v.z, r0, r1, r2, r3);
    (states[slots[0]].*FIELD).v = r0;
    (states[slots[1]].*FIELD).v = r1;
    (states[slots[2]].*FIELD).v = r2;
    (states[slots[3]].*FIELD).v = r3;
}

struct BodyLanes {
    W3 linear;
    W3 angular;
};

inline BodyLanes still_body() {
    const V128 zero = v4f::zero();
    return {{zero, zero, zero}, {zero, zero, zero}};
}

template <StaticBody STATIC>
inline void gather_bodies(const BodyState *states, const ContactBatch &batch, BodyLanes &a, BodyLanes &b) {
    if constexpr (STATIC == StaticBody::A) {
        a = still_body();
    } else {
        a.linear = gather<&BodyState::linear_velocity>(states, batch.state_a);
        a.angular = gather<&BodyState::angular_velocity>(states, batch.state_a);
    }
    if constexpr (STATIC == StaticBody::B) {
        b = still_body();
    } else {
        b.linear = gather<&BodyState::linear_velocity>(states, batch.state_b);
        b.angular = gather<&BodyState::angular_velocity>(states, batch.state_b);
    }
}

void lock_translation(BodyState &state, uint32_t allowed_dofs) {
    state.linear_velocity = motion_properties::apply_translation_dof_constraint(state.linear_velocity, allowed_dofs);
}

template <StaticBody STATIC>
inline void scatter_bodies(const ContactSolver &solver, const ContactBatch &batch, const BodyLanes &a, const BodyLanes &b) {
    if constexpr (STATIC != StaticBody::A) {
        scatter<&BodyState::linear_velocity>(solver.states, batch.state_a, a.linear);
        scatter<&BodyState::angular_velocity>(solver.states, batch.state_a, a.angular);
    }
    if constexpr (STATIC != StaticBody::B) {
        scatter<&BodyState::linear_velocity>(solver.states, batch.state_b, b.linear);
        scatter<&BodyState::angular_velocity>(solver.states, batch.state_b, b.angular);
    }
    if (batch.translation_locked_lanes == 0) return;
    for (uint32_t lane = 0; lane < 4; lane++) {
        if (batch.translation_locked_lanes & (1u << lane)) lock_translation(solver.states[batch.state_a[lane]], solver.allowed_dofs[batch.state_a[lane]]);
        if (batch.translation_locked_lanes & (16u << lane)) lock_translation(solver.states[batch.state_b[lane]], solver.allowed_dofs[batch.state_b[lane]]);
    }
}

inline void gather_deltas(const BodyState *states, const uint32_t *slots, W3 &position, WQuat &rotation) {
    V128 x, y, z, w;
    transpose(states[slots[0]].position.v, states[slots[1]].position.v, states[slots[2]].position.v, states[slots[3]].position.v, x, y, z, w);
    position = {x, y, z};
    transpose(states[slots[0]].rotation.v, states[slots[1]].rotation.v, states[slots[2]].rotation.v, states[slots[3]].rotation.v, x, y, z, w);
    rotation = {{x, y, z}, w};
}

inline void apply_linear(BodyLanes &a, BodyLanes &b, const ContactBatch &batch, const W3 &impulse) {
    a.linear = sub(a.linear, scale(impulse, batch.inv_mass_a));
    b.linear = add(b.linear, scale(impulse, batch.inv_mass_b));
}

constexpr float MIN_FRICTION_WEIGHT = 1e-10f;

inline void put(V128 &v, uint32_t lane, float value) { __builtin_memcpy(reinterpret_cast<unsigned char *>(&v) + lane * sizeof(float), &value, sizeof(float)); }

inline float take(const V128 &v, uint32_t lane) {
    float value;
    __builtin_memcpy(&value, reinterpret_cast<const unsigned char *>(&v) + lane * sizeof(float), sizeof(float));
    return value;
}

inline void put3(V128 *v, uint32_t lane, Vec3f value) {
    put(v[0], lane, vec3f::x(value));
    put(v[1], lane, vec3f::y(value));
    put(v[2], lane, vec3f::z(value));
}

Mat4f scaled_inverse_inertia(const SolverBody &body, float scale) {
    if (body.motion_type != MotionType::DYNAMIC) return mat4f::zero();
    return mat4f::multiply_scalar(body.inv_inertia, scale);
}

bool translation_locked(const RigidBody &body) {
    return body.motion_type == MotionType::DYNAMIC && (body.motion_properties.allowed_degrees_of_freedom & 0b111u) != 0b111u;
}

SolverBody read_body(RigidBody &body, uint32_t step_stamp) {
    MotionProperties &motion_properties = body.motion_properties;
    SolverBody out;
    out.inv_inertia = body.motion_type == MotionType::DYNAMIC
                          ? motion_properties::get_world_inverse_inertia(motion_properties, body.quaternion, step_stamp)
                          : mat4f::zero();
    out.centre = body.center_of_mass_position;
    out.linear_velocity = motion_properties.linear_velocity;
    out.angular_velocity = motion_properties.angular_velocity;
    out.motion_type = body.motion_type;
    out.active_index = body.active_index;
    out.translation_locked = translation_locked(body);
    return out;
}

uint32_t slot_of(const SolverBodies &solver_bodies, uint32_t body_index) { return solver_bodies.slots[body_index]; }

const SolverBody &solver_body(const SolverBodies &solver_bodies, uint32_t body_index) { return solver_bodies.bodies[slot_of(solver_bodies, body_index)]; }

void fill_lane(ContactBatch &batch, ContactPointBlock *points, uint32_t lane, ContactConstraints::Constraint &constraint, uint32_t constraint_index,
               const SolverBody &body_a, const SolverBody &body_b, uint32_t slot_a, uint32_t slot_b, float warm_start_ratio, Softness contact_softness,
               Softness static_softness, float inv_speculative_distance) {
    const bool moving_a = body_a.motion_type != MotionType::STATIC;
    const bool moving_b = body_b.motion_type != MotionType::STATIC;
    const float inv_mass_a = constraint.inv_mass_a;
    const float inv_mass_b = constraint.inv_mass_b;
    const Mat4f inv_inertia_a = scaled_inverse_inertia(body_a, constraint.inv_inertia_scale_a);
    const Mat4f inv_inertia_b = scaled_inverse_inertia(body_b, constraint.inv_inertia_scale_b);

    batch.state_a[lane] = slot_a;
    batch.state_b[lane] = slot_b;
    batch.constraint_index[lane] = constraint_index;
    if (body_a.translation_locked) batch.translation_locked_lanes |= 1u << lane;
    if (body_b.translation_locked) batch.translation_locked_lanes |= 16u << lane;

    const Vec3f normal = vec3f::load(constraint.normal);
    const Vec3f tangent_1 = vec3f::load(constraint.tangent_1);
    const Vec3f tangent_2 = vec3f::load(constraint.tangent_2);
    put(batch.inv_mass_a, lane, inv_mass_a);
    put(batch.inv_mass_b, lane, inv_mass_b);
    put3(batch.normal, lane, normal);
    put3(batch.tangent_1, lane, tangent_1);
    put3(batch.tangent_2, lane, tangent_2);
    put(batch.friction, lane, constraint.friction);
    put(batch.restitution, lane, constraint.restitution);
    const bool against_static = body_a.motion_type == MotionType::STATIC || body_b.motion_type == MotionType::STATIC;
    const Softness softness = against_static ? static_softness : contact_softness;
    put(batch.bias_rate, lane, softness.bias_rate);
    put(batch.mass_scale, lane, softness.mass_scale);
    put(batch.impulse_scale, lane, softness.impulse_scale);

    const Vec3f velocity_a = moving_a ? body_a.linear_velocity : vec3f::zero();
    const Vec3f velocity_b = moving_b ? body_b.linear_velocity : vec3f::zero();
    const Vec3f angular_a = moving_a ? body_a.angular_velocity : vec3f::zero();
    const Vec3f angular_b = moving_b ? body_b.angular_velocity : vec3f::zero();

    Vec3f centre_a = vec3f::zero();
    Vec3f centre_b = vec3f::zero();
    float total_weight = 0.0f;
    Vec3f anchors_a[manifold::MAX_CONTACT_POINTS];
    for (uint32_t i = 0; i < constraint.num_contact_points; i++) {
        const ContactConstraints::WorldContactPoint &point = constraint.contact_points[i];
        ContactPointBlock &block = points[i];
        const Vec3f position_a = vec3f::load(point.position_a);
        const Vec3f position_b = vec3f::load(point.position_b);
        const Vec3f anchor_a = vec3f::subtract(position_a, body_a.centre);
        const Vec3f anchor_b = vec3f::subtract(position_b, body_b.centre);
        anchors_a[i] = anchor_a;
        const float separation = vec3f::dot(vec3f::subtract(position_b, position_a), normal);
        const Vec3f relative_velocity = vec3f::subtract(vec3f::add(velocity_b, vec3f::cross(angular_b, anchor_b)),
                                                        vec3f::add(velocity_a, vec3f::cross(angular_a, anchor_a)));

        const Vec3f r1_x_normal = moving_a ? vec3f::cross(anchor_a, normal) : vec3f::zero();
        const Vec3f r2_x_normal = moving_b ? vec3f::cross(anchor_b, normal) : vec3f::zero();
        const Vec3f inv_i1_r1_x_normal = mat4f::multiply3x3_vec(inv_inertia_a, r1_x_normal);
        const Vec3f inv_i2_r2_x_normal = mat4f::multiply3x3_vec(inv_inertia_b, r2_x_normal);
        const float normal_k = inv_mass_a + inv_mass_b + vec3f::dot(r1_x_normal, inv_i1_r1_x_normal) + vec3f::dot(r2_x_normal, inv_i2_r2_x_normal);
        put3(block.r1_x_normal, lane, r1_x_normal);
        put3(block.r2_x_normal, lane, r2_x_normal);
        put3(block.inv_i1_r1_x_normal, lane, inv_i1_r1_x_normal);
        put3(block.inv_i2_r2_x_normal, lane, inv_i2_r2_x_normal);
        put3(block.anchor_a, lane, anchor_a);
        put3(block.anchor_b, lane, anchor_b);
        put(block.normal_mass, lane, normal_k > 0.0f ? 1.0f / normal_k : 0.0f);
        put(block.normal_impulse, lane, point.normal_lambda * warm_start_ratio);
        put(block.total_normal_impulse, lane, 0.0f);
        put(block.restitution_impulse, lane, 0.0f);
        put(block.base_separation, lane, separation - vec3f::dot(vec3f::subtract(anchor_b, anchor_a), normal));
        put(block.relative_velocity, lane, vec3f::dot(relative_velocity, normal));

        const float weight = scalar::min(scalar::max(2.0f - separation * inv_speculative_distance, MIN_FRICTION_WEIGHT), 1.0f);
        centre_a = vec3f::scale_and_add(centre_a, anchor_a, weight);
        centre_b = vec3f::scale_and_add(centre_b, anchor_b, weight);
        total_weight += weight;
    }
    centre_a = vec3f::scale(centre_a, 1.0f / total_weight);
    centre_b = vec3f::scale(centre_b, 1.0f / total_weight);
    for (uint32_t i = 0; i < constraint.num_contact_points; i++) put(points[i].lever_arm, lane, vec3f::distance(anchors_a[i], centre_a));

    const Vec3f centre_a_x_tangent_1 = moving_a ? vec3f::cross(centre_a, tangent_1) : vec3f::zero();
    const Vec3f centre_a_x_tangent_2 = moving_a ? vec3f::cross(centre_a, tangent_2) : vec3f::zero();
    const Vec3f centre_b_x_tangent_1 = moving_b ? vec3f::cross(centre_b, tangent_1) : vec3f::zero();
    const Vec3f centre_b_x_tangent_2 = moving_b ? vec3f::cross(centre_b, tangent_2) : vec3f::zero();
    const Vec3f inv_i1_centre_a_x_tangent_1 = mat4f::multiply3x3_vec(inv_inertia_a, centre_a_x_tangent_1);
    const Vec3f inv_i1_centre_a_x_tangent_2 = mat4f::multiply3x3_vec(inv_inertia_a, centre_a_x_tangent_2);
    const Vec3f inv_i2_centre_b_x_tangent_1 = mat4f::multiply3x3_vec(inv_inertia_b, centre_b_x_tangent_1);
    const Vec3f inv_i2_centre_b_x_tangent_2 = mat4f::multiply3x3_vec(inv_inertia_b, centre_b_x_tangent_2);
    put3(batch.centre_a_x_tangent_1, lane, centre_a_x_tangent_1);
    put3(batch.centre_a_x_tangent_2, lane, centre_a_x_tangent_2);
    put3(batch.centre_b_x_tangent_1, lane, centre_b_x_tangent_1);
    put3(batch.centre_b_x_tangent_2, lane, centre_b_x_tangent_2);
    put3(batch.inv_i1_centre_a_x_tangent_1, lane, inv_i1_centre_a_x_tangent_1);
    put3(batch.inv_i1_centre_a_x_tangent_2, lane, inv_i1_centre_a_x_tangent_2);
    put3(batch.inv_i2_centre_b_x_tangent_1, lane, inv_i2_centre_b_x_tangent_1);
    put3(batch.inv_i2_centre_b_x_tangent_2, lane, inv_i2_centre_b_x_tangent_2);

    const float k_11 = inv_mass_a + inv_mass_b + vec3f::dot(centre_a_x_tangent_1, inv_i1_centre_a_x_tangent_1) +
                       vec3f::dot(centre_b_x_tangent_1, inv_i2_centre_b_x_tangent_1);
    const float k_22 = inv_mass_a + inv_mass_b + vec3f::dot(centre_a_x_tangent_2, inv_i1_centre_a_x_tangent_2) +
                       vec3f::dot(centre_b_x_tangent_2, inv_i2_centre_b_x_tangent_2);
    const float k_12 = vec3f::dot(centre_a_x_tangent_1, inv_i1_centre_a_x_tangent_2) + vec3f::dot(centre_b_x_tangent_1, inv_i2_centre_b_x_tangent_2);
    const float determinant = k_11 * k_22 - k_12 * k_12;
    const float inv_determinant = determinant != 0.0f ? 1.0f / determinant : 0.0f;
    put(batch.inverse_tangent_mass_11, lane, inv_determinant * k_22);
    put(batch.inverse_tangent_mass_12, lane, -inv_determinant * k_12);
    put(batch.inverse_tangent_mass_22, lane, inv_determinant * k_11);

    put(batch.tangent_velocity_1, lane, -constraint.surface_velocity_1);
    put(batch.tangent_velocity_2, lane, -constraint.surface_velocity_2);
    put(batch.friction_impulse_1, lane, constraint.friction_lambda_1 * warm_start_ratio);
    put(batch.friction_impulse_2, lane, constraint.friction_lambda_2 * warm_start_ratio);

    const Vec3f inv_i1_normal = mat4f::multiply3x3_vec(inv_inertia_a, normal);
    const Vec3f inv_i2_normal = mat4f::multiply3x3_vec(inv_inertia_b, normal);
    const float twist_k = vec3f::dot(normal, vec3f::add(inv_i1_normal, inv_i2_normal));
    put3(batch.inv_i1_normal, lane, inv_i1_normal);
    put3(batch.inv_i2_normal, lane, inv_i2_normal);
    put(batch.twist_mass, lane, twist_k > 0.0f ? 1.0f / twist_k : 0.0f);
    put(batch.twist_velocity, lane, -constraint.surface_twist);
    put(batch.twist_impulse, lane, constraint.twist_lambda * warm_start_ratio);
}

template <typename Body>
uint32_t assign_colour(uint32_t *body_colours, const Body &body_a, const Body &body_b) {
    const bool dynamic_a = body_a.motion_type == MotionType::DYNAMIC;
    const bool dynamic_b = body_b.motion_type == MotionType::DYNAMIC;
    if ((dynamic_a && body_a.active_index == sleep::INACTIVE_BODY_INDEX) || (dynamic_b && body_b.active_index == sleep::INACTIVE_BODY_INDEX)) {
        return OVERFLOW_COLOUR;
    }
    if (dynamic_a && dynamic_b) {
        uint32_t &colours_a = body_colours[body_a.active_index];
        uint32_t &colours_b = body_colours[body_b.active_index];
        for (uint32_t colour = 0; colour < DYNAMIC_COLOUR_COUNT; colour++) {
            const uint32_t bit = 1u << colour;
            if ((colours_a | colours_b) & bit) continue;
            colours_a |= bit;
            colours_b |= bit;
            return colour;
        }
        return OVERFLOW_COLOUR;
    }
    uint32_t &colours = body_colours[dynamic_a ? body_a.active_index : body_b.active_index];
    for (uint32_t colour = OVERFLOW_COLOUR - 1; colour >= 1; colour--) {
        const uint32_t bit = 1u << colour;
        if (colours & bit) continue;
        colours |= bit;
        return colour;
    }
    return OVERFLOW_COLOUR;
}

template <typename Body>
uint32_t keep_colour(uint32_t *body_colours, const Body &body_a, const Body &body_b, uint32_t colour) {
    if (colour == contacts::NO_COLOUR) return contacts::NO_COLOUR;
    const bool dynamic_a = body_a.motion_type == MotionType::DYNAMIC;
    const bool dynamic_b = body_b.motion_type == MotionType::DYNAMIC;
    if ((dynamic_a && body_a.active_index == sleep::INACTIVE_BODY_INDEX) || (dynamic_b && body_b.active_index == sleep::INACTIVE_BODY_INDEX)) {
        return contacts::NO_COLOUR;
    }
    const uint32_t bit = 1u << colour;
    if (dynamic_a && dynamic_b) {
        uint32_t &colours_a = body_colours[body_a.active_index];
        uint32_t &colours_b = body_colours[body_b.active_index];
        if (colour >= DYNAMIC_COLOUR_COUNT || ((colours_a | colours_b) & bit)) return contacts::NO_COLOUR;
        colours_a |= bit;
        colours_b |= bit;
        return colour;
    }
    uint32_t &colours = body_colours[dynamic_a ? body_a.active_index : body_b.active_index];
    if (colour < 1 || colour >= OVERFLOW_COLOUR || (colours & bit)) return contacts::NO_COLOUR;
    colours |= bit;
    return colour;
}

uint32_t group_of(uint32_t colour) { return colour == OVERFLOW_COLOUR ? 0 : colour + 1; }

constexpr uint32_t STATIC_BODY_KINDS = 3;
constexpr uint32_t BUCKETS_PER_GROUP = manifold::MAX_CONTACT_POINTS * STATIC_BODY_KINDS;

template <typename Body>
StaticBody static_body_of(const Body &body_a, const Body &body_b) {
    if (body_a.motion_type == MotionType::STATIC) return StaticBody::A;
    if (body_b.motion_type == MotionType::STATIC) return StaticBody::B;
    return StaticBody::NONE;
}

uint32_t bucket_of(uint32_t colour, uint32_t num_points, StaticBody static_body) {
    const uint32_t group = group_of(colour);
    const StaticBody kind = group == 0 ? StaticBody::NONE : static_body;
    return group * BUCKETS_PER_GROUP + (num_points - 1) * STATIC_BODY_KINDS + (uint32_t)kind;
}

uint32_t bucket_group(uint32_t bucket) { return bucket / BUCKETS_PER_GROUP; }

uint32_t bucket_points_per_lane(uint32_t bucket) { return bucket % BUCKETS_PER_GROUP / STATIC_BODY_KINDS + 1; }

StaticBody bucket_static_body(uint32_t bucket) { return (StaticBody)(bucket % STATIC_BODY_KINDS); }

V128 normal_velocity(const BodyLanes &a, const BodyLanes &b, const W3 &normal, const ContactPointBlock &point) {
    return v4f::sub(v4f::add(dot(normal, sub(b.linear, a.linear)), dot(load3(point.r2_x_normal), b.angular)),
                    dot(load3(point.r1_x_normal), a.angular));
}

struct BatchMotion {
    W3 delta_position;
    WQuat delta_rotation_a;
    WQuat delta_rotation_b;
};

template <StaticBody STATIC>
BatchMotion gather_motion(const ContactBatch &batch, const BodyState *states) {
    BatchMotion motion;
    W3 delta_position_a, delta_position_b;
    if constexpr (STATIC != StaticBody::A) gather_deltas(states, batch.state_a, delta_position_a, motion.delta_rotation_a);
    if constexpr (STATIC != StaticBody::B) gather_deltas(states, batch.state_b, delta_position_b, motion.delta_rotation_b);
    if constexpr (STATIC == StaticBody::A) {
        motion.delta_position = delta_position_b;
    } else if constexpr (STATIC == StaticBody::B) {
        motion.delta_position = sub(still_body().linear, delta_position_a);
    } else {
        motion.delta_position = sub(delta_position_b, delta_position_a);
    }
    return motion;
}

template <StaticBody STATIC>
V128 current_separation(const ContactPointBlock &point, const BatchMotion &motion, const W3 &normal) {
    const W3 anchor_a = STATIC == StaticBody::A ? load3(point.anchor_a) : rotate(motion.delta_rotation_a, load3(point.anchor_a));
    const W3 anchor_b = STATIC == StaticBody::B ? load3(point.anchor_b) : rotate(motion.delta_rotation_b, load3(point.anchor_b));
    return v4f::add(dot(add(motion.delta_position, sub(anchor_b, anchor_a)), normal), point.base_separation);
}

void apply_normal_impulse(BodyLanes &a, BodyLanes &b, const ContactBatch &batch, const ContactPointBlock &point, const W3 &normal, V128 impulse) {
    apply_linear(a, b, batch, scale(normal, impulse));
    a.angular = sub(a.angular, scale(load3(point.inv_i1_r1_x_normal), impulse));
    b.angular = add(b.angular, scale(load3(point.inv_i2_r2_x_normal), impulse));
}

template <typename Solve>
void for_each_batch(ContactSolver &solver, uint32_t first, uint32_t end, Solve solve) {
    for (uint32_t i = first; i < end; i++) {
        ContactBatch &batch = solver.batches[i];
        switch (batch.static_body) {
            case StaticBody::A: solve.template operator()<StaticBody::A>(batch); break;
            case StaticBody::B: solve.template operator()<StaticBody::B>(batch); break;
            default: solve.template operator()<StaticBody::NONE>(batch); break;
        }
    }
}

}  // namespace

void read_bodies(SolverBodies &out, TempAllocator &temp, Bodies &bodies, const ContactConstraints &contact_constraints) {
    const uint32_t active_count = bodies.active_body_count;
    out.slots = temp_allocator::allocate_span<uint32_t>(temp, bodies.pool.length);
    for (uint32_t i = 0; i < out.slots.length; i++) out.slots[i] = sleep::INACTIVE_BODY_INDEX;
    for (uint32_t i = 0; i < active_count; i++) out.slots[bodies.active_body_indices[i]] = i;

    uint32_t count = active_count + 2;
    for (uint32_t i = 0; i < contact_constraints.count; i++) {
        const ContactConstraints::Constraint &constraint = contact_constraints.pool[i];
        if (out.slots[constraint.body_index_a] == sleep::INACTIVE_BODY_INDEX) out.slots[constraint.body_index_a] = count++;
        if (out.slots[constraint.body_index_b] == sleep::INACTIVE_BODY_INDEX) out.slots[constraint.body_index_b] = count++;
    }

    out.bodies = temp_allocator::allocate_span<SolverBody>(temp, count);
    out.states = temp_allocator::allocate_span<BodyState>(temp, count);
    out.allowed_dofs = temp_allocator::allocate_span<uint32_t>(temp, count);
    const auto read = [&](uint32_t slot, RigidBody &body) {
        out.bodies[slot] = read_body(body, bodies.step_stamp);
        out.states[slot] = {body.motion_properties.linear_velocity, body.motion_properties.angular_velocity, vec3f::zero(), quatf::identity()};
        out.allowed_dofs[slot] = body.motion_properties.allowed_degrees_of_freedom;
    };
    for (uint32_t i = 0; i < active_count; i++) read(i, *bodies.pool[bodies.active_body_indices[i]]);
    for (uint32_t slot = active_count; slot < active_count + 2; slot++) {
        out.states[slot] = {vec3f::zero(), vec3f::zero(), vec3f::zero(), quatf::identity()};
        out.allowed_dofs[slot] = 0;
    }
    for (uint32_t i = 0; i < contact_constraints.count; i++) {
        const ContactConstraints::Constraint &constraint = contact_constraints.pool[i];
        const uint32_t body_indices[2] = {constraint.body_index_a, constraint.body_index_b};
        for (const uint32_t body_index : body_indices) {
            const uint32_t slot = out.slots[body_index];
            if (slot >= active_count + 2) read(slot, *bodies.pool[body_index]);
        }
    }
}

void write_velocities(const SolverBodies &solver_bodies, Bodies &bodies) {
    for (uint32_t i = 0; i < bodies.active_body_count; i++) {
        MotionProperties &motion_properties = bodies.pool[bodies.active_body_indices[i]]->motion_properties;
        motion_properties.linear_velocity = solver_bodies.states[i].linear_velocity;
        motion_properties.angular_velocity = solver_bodies.states[i].angular_velocity;
    }
    for (uint32_t body_index = 0; body_index < solver_bodies.slots.length; body_index++) {
        const uint32_t slot = solver_bodies.slots[body_index];
        if (slot == sleep::INACTIVE_BODY_INDEX || slot < bodies.active_body_count) continue;
        RigidBody &body = *bodies.pool[body_index];
        if (body.motion_type == MotionType::STATIC) continue;
        body.motion_properties.linear_velocity = solver_bodies.states[slot].linear_velocity;
        body.motion_properties.angular_velocity = solver_bodies.states[slot].angular_velocity;
    }
}

void release_bodies(SolverBodies &solver_bodies, TempAllocator &temp) {
    temp_allocator::free_span(temp, solver_bodies.allowed_dofs);
    temp_allocator::free_span(temp, solver_bodies.states);
    temp_allocator::free_span(temp, solver_bodies.bodies);
    temp_allocator::free_span(temp, solver_bodies.slots);
}

void begin_colouring(ContactSolver &solver, TempAllocator &temp, const Bodies &bodies) {
    solver.body_colours = temp_allocator::allocate_span<uint32_t>(temp, bodies.active_body_count);
    for (uint32_t i = 0; i < solver.body_colours.length; i++) solver.body_colours[i] = 0;
}

uint32_t colour_group(ContactSolver &solver, const RigidBody &body_a, const RigidBody &body_b) {
    return group_of(assign_colour(solver.body_colours.data, body_a, body_b));
}

void prepare(ContactSolver &solver, TempAllocator &temp, ContactConstraints &contact_constraints, Contacts &contacts, Bodies &bodies,
             const SolverBodies &solver_bodies, collections::Span<const uint32_t> constraint_indices, float warm_start_ratio,
             Softness contact_softness, Softness static_softness, float speculative_distance) {
    const uint32_t count = constraint_indices.length;
    constexpr uint32_t BUCKETS = GRAPH_GROUP_COUNT * BUCKETS_PER_GROUP;

    solver.buckets = temp_allocator::allocate_span<uint32_t>(temp, count);
    solver.order = temp_allocator::allocate_span<uint32_t>(temp, count);
    solver.states = solver_bodies.states.data;
    solver.allowed_dofs = solver_bodies.allowed_dofs.data;

    for (uint32_t k = 0; k < count; k++) {
        const ContactConstraints::Constraint &constraint = contact_constraints.pool[constraint_indices[k]];
        const uint32_t colour = contacts.contacts[(uint32_t)constraint.contact_index].colour;
        const SolverBody &body_a = solver_body(solver_bodies, constraint.body_index_a);
        const SolverBody &body_b = solver_body(solver_bodies, constraint.body_index_b);
        solver.buckets[k] = keep_colour(solver.body_colours.data, body_a, body_b, colour);
    }

    uint32_t bucket_counts[BUCKETS] = {};
    for (uint32_t k = 0; k < count; k++) {
        const ContactConstraints::Constraint &constraint = contact_constraints.pool[constraint_indices[k]];
        const SolverBody &body_a = solver_body(solver_bodies, constraint.body_index_a);
        const SolverBody &body_b = solver_body(solver_bodies, constraint.body_index_b);
        uint32_t colour = solver.buckets[k];
        if (colour == contacts::NO_COLOUR) {
            colour = assign_colour(solver.body_colours.data, body_a, body_b);
            contacts.contacts[(uint32_t)constraint.contact_index].colour = colour == OVERFLOW_COLOUR ? contacts::NO_COLOUR : colour;
        }
        const uint32_t bucket = bucket_of(colour, constraint.num_contact_points, static_body_of(body_a, body_b));
        solver.buckets[k] = bucket;
        bucket_counts[bucket]++;
    }

    uint32_t bucket_starts[BUCKETS];
    uint32_t num_batches = 0;
    uint32_t num_points = 0;
    uint32_t start = 0;
    for (uint32_t bucket = 0; bucket < BUCKETS; bucket++) {
        bucket_starts[bucket] = start;
        start += bucket_counts[bucket];
        const uint32_t points_per_lane = bucket_points_per_lane(bucket);
        const bool overflow = bucket_group(bucket) == 0;
        const uint32_t batches = overflow ? bucket_counts[bucket] : (bucket_counts[bucket] + 3) / 4;
        num_batches += batches;
        num_points += batches * points_per_lane;
    }
    for (uint32_t k = 0; k < count; k++) solver.order[k] = bucket_starts[solver.buckets[k]]++;

    solver.batches = temp_allocator::allocate_span<ContactBatch>(temp, num_batches);
    solver.points = temp_allocator::allocate_span<ContactPointBlock>(temp, num_points);

    const float inv_speculative_distance = 1.0f / speculative_distance;
    const uint32_t padding_slot = bodies.active_body_count + 1;
    uint32_t batch_index = 0;
    uint32_t point_index = 0;
    uint32_t next = 0;
    for (uint32_t bucket = 0; bucket < BUCKETS; bucket++) {
        if (bucket % BUCKETS_PER_GROUP == 0) solver.group_batch_start[bucket_group(bucket)] = batch_index;
        const uint32_t points_per_lane = bucket_points_per_lane(bucket);
        const uint32_t lanes_per_batch = bucket_group(bucket) == 0 ? 1 : 4;
        const uint32_t end = next + bucket_counts[bucket];
        while (next < end) {
            ContactBatch &batch = solver.batches[batch_index++];
            if (lanes_per_batch == 1 || end - next < 4) {
                __builtin_memset(&batch, 0, sizeof(ContactBatch));
                __builtin_memset(&solver.points[point_index], 0, points_per_lane * sizeof(ContactPointBlock));
            }
            batch.translation_locked_lanes = 0;
            batch.static_body = bucket_static_body(bucket);
            batch.first_point = point_index;
            batch.num_points = points_per_lane;
            for (uint32_t lane = 0; lane < 4; lane++) {
                batch.state_a[lane] = padding_slot;
                batch.state_b[lane] = padding_slot;
                batch.constraint_index[lane] = ~0u;
            }
            for (uint32_t lane = 0; lane < lanes_per_batch && next < end; lane++, next++) solver.buckets[next] = (batch_index - 1) * 4 + lane;
            point_index += points_per_lane;
        }
    }
    solver.group_batch_start[GRAPH_GROUP_COUNT] = batch_index;

    for (uint32_t k = 0; k < count; k++) {
        const uint32_t slot = solver.buckets[solver.order[k]];
        ContactBatch &batch = solver.batches[slot / 4];
        const uint32_t constraint_index = constraint_indices[k];
        ContactConstraints::Constraint &constraint = contact_constraints.pool[constraint_index];
        const SolverBody &body_a = solver_body(solver_bodies, constraint.body_index_a);
        const SolverBody &body_b = solver_body(solver_bodies, constraint.body_index_b);
        fill_lane(batch, &solver.points[batch.first_point], slot % 4, constraint, constraint_index, body_a, body_b,
                  slot_of(solver_bodies, constraint.body_index_a), slot_of(solver_bodies, constraint.body_index_b), warm_start_ratio,
                  contact_softness, static_softness, inv_speculative_distance);
    }
}

void warm_start(ContactSolver &solver, uint32_t group) {
    for_each_batch(solver, solver.group_batch_start[group], solver.group_batch_start[group + 1], [&]<StaticBody STATIC>(const ContactBatch &batch) {
        BodyLanes a, b;
        gather_bodies<STATIC>(solver.states, batch, a, b);
        const W3 normal = load3(batch.normal);
        for (uint32_t p = 0; p < batch.num_points; p++) {
            const ContactPointBlock &point = solver.points[batch.first_point + p];
            apply_normal_impulse(a, b, batch, point, normal, point.normal_impulse);
        }
        apply_linear(a, b, batch, add(scale(load3(batch.tangent_1), batch.friction_impulse_1), scale(load3(batch.tangent_2), batch.friction_impulse_2)));
        a.angular = sub(a.angular, add(add(scale(load3(batch.inv_i1_centre_a_x_tangent_1), batch.friction_impulse_1),
                                           scale(load3(batch.inv_i1_centre_a_x_tangent_2), batch.friction_impulse_2)),
                                       scale(load3(batch.inv_i1_normal), batch.twist_impulse)));
        b.angular = add(b.angular, add(add(scale(load3(batch.inv_i2_centre_b_x_tangent_1), batch.friction_impulse_1),
                                           scale(load3(batch.inv_i2_centre_b_x_tangent_2), batch.friction_impulse_2)),
                                       scale(load3(batch.inv_i2_normal), batch.twist_impulse)));
        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

void push(ContactSolver &solver, uint32_t group, float inv_substep_time, float contact_speed) {
    const V128 zero = v4f::zero();
    const V128 one = v4f::splat(1.0f);
    const V128 inv_h = v4f::splat(inv_substep_time);
    const V128 min_bias = v4f::splat(-contact_speed);
    for_each_batch(solver, solver.group_batch_start[group], solver.group_batch_start[group + 1], [&]<StaticBody STATIC>(const ContactBatch &batch) {
        BodyLanes a, b;
        gather_bodies<STATIC>(solver.states, batch, a, b);
        const BatchMotion motion = gather_motion<STATIC>(batch, solver.states);
        const W3 normal = load3(batch.normal);
        const V128 soft_bias_rate = v4f::mul(batch.mass_scale, batch.bias_rate);
        for (uint32_t p = 0; p < batch.num_points; p++) {
            ContactPointBlock &point = solver.points[batch.first_point + p];
            const V128 separation = current_separation<STATIC>(point, motion, normal);
            const V128 speculative = v4f::gt(separation, zero);
            const V128 bias = v4f::select(v4f::mul(separation, inv_h), v4f::max(v4f::mul(soft_bias_rate, separation), min_bias), speculative);
            const V128 mass_scale = v4f::select(one, batch.mass_scale, speculative);
            const V128 impulse_scale = v4f::select(zero, batch.impulse_scale, speculative);

            const V128 vn = normal_velocity(a, b, normal, point);
            const V128 impulse = v4f::sub(v4f::neg(v4f::mul(point.normal_mass, v4f::add(v4f::mul(mass_scale, vn), bias))),
                                          v4f::mul(impulse_scale, point.normal_impulse));
            const V128 total = v4f::max(v4f::add(point.normal_impulse, impulse), zero);
            const V128 applied = v4f::sub(total, point.normal_impulse);
            point.normal_impulse = total;
            apply_normal_impulse(a, b, batch, point, normal, applied);
        }
        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

void relax(ContactSolver &solver, uint32_t group, float inv_substep_time) {
    const V128 zero = v4f::zero();
    const V128 one = v4f::splat(1.0f);
    const V128 inv_h = v4f::splat(inv_substep_time);
    for_each_batch(solver, solver.group_batch_start[group], solver.group_batch_start[group + 1], [&]<StaticBody STATIC>(ContactBatch &batch) {
        BodyLanes a, b;
        gather_bodies<STATIC>(solver.states, batch, a, b);
        const BatchMotion motion = gather_motion<STATIC>(batch, solver.states);
        const W3 normal = load3(batch.normal);

        V128 total_normal_impulse = zero;
        V128 total_twist_limit = zero;
        for (uint32_t p = 0; p < batch.num_points; p++) {
            ContactPointBlock &point = solver.points[batch.first_point + p];
            const V128 separation = current_separation<STATIC>(point, motion, normal);
            const V128 bias = v4f::select(v4f::mul(separation, inv_h), zero, v4f::gt(separation, zero));

            const V128 vn = normal_velocity(a, b, normal, point);
            const V128 impulse = v4f::neg(v4f::mul(point.normal_mass, v4f::add(vn, bias)));
            const V128 total = v4f::max(v4f::add(point.normal_impulse, impulse), zero);
            const V128 applied = v4f::sub(total, point.normal_impulse);
            point.normal_impulse = total;
            point.total_normal_impulse = v4f::add(point.total_normal_impulse, total);
            total_normal_impulse = v4f::add(total_normal_impulse, total);
            total_twist_limit = v4f::add(total_twist_limit, v4f::mul(point.lever_arm, total));
            apply_normal_impulse(a, b, batch, point, normal, applied);
        }

        const V128 twist_speed = v4f::sub(dot(normal, sub(b.angular, a.angular)), batch.twist_velocity);
        const V128 twist_limit = v4f::mul(batch.friction, total_twist_limit);
        const V128 twist_total = v4f::min(v4f::max(v4f::sub(batch.twist_impulse, v4f::mul(batch.twist_mass, twist_speed)), v4f::neg(twist_limit)),
                                          twist_limit);
        const V128 twist_applied = v4f::sub(twist_total, batch.twist_impulse);
        batch.twist_impulse = twist_total;
        a.angular = sub(a.angular, scale(load3(batch.inv_i1_normal), twist_applied));
        b.angular = add(b.angular, scale(load3(batch.inv_i2_normal), twist_applied));

        const W3 tangent_1 = load3(batch.tangent_1);
        const W3 tangent_2 = load3(batch.tangent_2);
        const W3 relative_linear = sub(b.linear, a.linear);
        const V128 tangent_speed_1 =
            v4f::sub(v4f::sub(v4f::add(dot(tangent_1, relative_linear), dot(load3(batch.centre_b_x_tangent_1), b.angular)),
                              dot(load3(batch.centre_a_x_tangent_1), a.angular)),
                     batch.tangent_velocity_1);
        const V128 tangent_speed_2 =
            v4f::sub(v4f::sub(v4f::add(dot(tangent_2, relative_linear), dot(load3(batch.centre_b_x_tangent_2), b.angular)),
                              dot(load3(batch.centre_a_x_tangent_2), a.angular)),
                     batch.tangent_velocity_2);
        V128 total_1 = v4f::sub(batch.friction_impulse_1, v4f::add(v4f::mul(batch.inverse_tangent_mass_11, tangent_speed_1),
                                                                    v4f::mul(batch.inverse_tangent_mass_12, tangent_speed_2)));
        V128 total_2 = v4f::sub(batch.friction_impulse_2, v4f::add(v4f::mul(batch.inverse_tangent_mass_12, tangent_speed_1),
                                                                    v4f::mul(batch.inverse_tangent_mass_22, tangent_speed_2)));
        const V128 friction_limit = v4f::mul(batch.friction, total_normal_impulse);
        const V128 length_squared = v4f::add(v4f::mul(total_1, total_1), v4f::mul(total_2, total_2));
        const V128 over = v4f::gt(length_squared, v4f::mul(friction_limit, friction_limit));
        const V128 clamp = v4f::select(v4f::div(friction_limit, v4f::sqrt(length_squared)), one, over);
        total_1 = v4f::mul(total_1, clamp);
        total_2 = v4f::mul(total_2, clamp);
        const V128 applied_1 = v4f::sub(total_1, batch.friction_impulse_1);
        const V128 applied_2 = v4f::sub(total_2, batch.friction_impulse_2);
        batch.friction_impulse_1 = total_1;
        batch.friction_impulse_2 = total_2;
        apply_linear(a, b, batch, add(scale(tangent_1, applied_1), scale(tangent_2, applied_2)));
        a.angular = sub(a.angular, add(scale(load3(batch.inv_i1_centre_a_x_tangent_1), applied_1), scale(load3(batch.inv_i1_centre_a_x_tangent_2), applied_2)));
        b.angular = add(b.angular, add(scale(load3(batch.inv_i2_centre_b_x_tangent_1), applied_1), scale(load3(batch.inv_i2_centre_b_x_tangent_2), applied_2)));

        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

void apply_restitution(ContactSolver &solver, float inv_substep_time, float threshold) {
    const V128 zero = v4f::zero();
    const V128 inv_h = v4f::splat(inv_substep_time);
    const V128 negative_threshold = v4f::splat(-threshold);
    for_each_batch(solver, 0, solver.batches.length, [&]<StaticBody STATIC>(const ContactBatch &batch) {
        const V128 bouncy = v4f::gt(batch.restitution, zero);
        if (!v4f::any_true(bouncy)) return;
        BodyLanes a, b;
        gather_bodies<STATIC>(solver.states, batch, a, b);
        const BatchMotion motion = gather_motion<STATIC>(batch, solver.states);
        const W3 normal = load3(batch.normal);
        for (uint32_t p = 0; p < batch.num_points; p++) {
            ContactPointBlock &point = solver.points[batch.first_point + p];
            const V128 compression_impulse = v4f::sub(point.total_normal_impulse, point.restitution_impulse);
            const V128 armed = v4f::bit_and(v4f::lt(point.relative_velocity, negative_threshold), v4f::gt(compression_impulse, zero));
            const V128 separation = current_separation<STATIC>(point, motion, normal);
            const V128 speculative_bias = v4f::select(v4f::mul(separation, inv_h), zero, v4f::gt(separation, zero));
            const V128 bias = v4f::select(v4f::mul(batch.restitution, point.relative_velocity), speculative_bias, armed);

            const V128 vn = normal_velocity(a, b, normal, point);
            const V128 unclamped = v4f::neg(v4f::mul(point.normal_mass, v4f::add(vn, bias)));
            V128 impulse = v4f::sub(v4f::max(v4f::add(point.normal_impulse, unclamped), zero), point.normal_impulse);
            const V128 approach_impulse = v4f::min(v4f::max(v4f::neg(v4f::mul(point.normal_mass, vn)), zero), v4f::max(impulse, zero));
            const V128 allowance =
                v4f::sub(v4f::mul(batch.restitution, v4f::add(compression_impulse, approach_impulse)), point.restitution_impulse);
            impulse = v4f::select(v4f::min(impulse, v4f::add(approach_impulse, v4f::max(allowance, zero))), impulse, armed);
            impulse = v4f::select(impulse, zero, bouncy);
            const V128 approach = v4f::select(approach_impulse, zero, bouncy);

            point.normal_impulse = v4f::add(point.normal_impulse, impulse);
            point.restitution_impulse = v4f::add(point.restitution_impulse, v4f::sub(impulse, approach));
            point.total_normal_impulse = v4f::add(point.total_normal_impulse, impulse);
            apply_normal_impulse(a, b, batch, point, normal, impulse);
        }
        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

void store_impulses(const ContactSolver &solver, ContactConstraints &contact_constraints) {
    for (uint32_t i = 0; i < solver.batches.length; i++) {
        const ContactBatch &batch = solver.batches[i];
        for (uint32_t lane = 0; lane < 4; lane++) {
            if (batch.constraint_index[lane] == ~0u) continue;
            ContactConstraints::Constraint &constraint = contact_constraints.pool[batch.constraint_index[lane]];
            for (uint32_t p = 0; p < constraint.num_contact_points; p++) {
                constraint.contact_points[p].normal_lambda = take(solver.points[batch.first_point + p].normal_impulse, lane);
            }
            constraint.friction_lambda_1 = take(batch.friction_impulse_1, lane);
            constraint.friction_lambda_2 = take(batch.friction_impulse_2, lane);
            constraint.twist_lambda = take(batch.twist_impulse, lane);
        }
    }
}

void release(ContactSolver &solver, TempAllocator &temp) {
    temp_allocator::free_span(temp, solver.points);
    temp_allocator::free_span(temp, solver.batches);
    temp_allocator::free_span(temp, solver.order);
    temp_allocator::free_span(temp, solver.buckets);
    temp_allocator::free_span(temp, solver.body_colours);
    solver = {};
}

}  // namespace contact_solver

TUMBLE_NAMESPACE_END
