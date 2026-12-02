#include "tumble/physics/constraints/contact_solver.h"

#include <stddef.h>

#include "tumble/math/mat4f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/simd.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/constraints/joint_solver.h"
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

[[gnu::noinline]] void lock_translation_lanes(const ContactSolver &solver, const ContactBatch &batch) {
    for (uint32_t lane = 0; lane < 4; lane++) {
        if (batch.translation_locked_lanes & (1u << lane)) lock_translation(solver.states[batch.state_a[lane]], solver.allowed_dofs[batch.state_a[lane]]);
        if (batch.translation_locked_lanes & (16u << lane)) lock_translation(solver.states[batch.state_b[lane]], solver.allowed_dofs[batch.state_b[lane]]);
    }
}

template <StaticBody STATIC>
[[gnu::always_inline]] inline void scatter_bodies(const ContactSolver &solver, const ContactBatch &batch, const BodyLanes &a, const BodyLanes &b) {
    if constexpr (STATIC != StaticBody::A) {
        scatter<&BodyState::linear_velocity>(solver.states, batch.state_a, a.linear);
        scatter<&BodyState::angular_velocity>(solver.states, batch.state_a, a.angular);
    }
    if constexpr (STATIC != StaticBody::B) {
        scatter<&BodyState::linear_velocity>(solver.states, batch.state_b, b.linear);
        scatter<&BodyState::angular_velocity>(solver.states, batch.state_b, b.angular);
    }
    if (batch.translation_locked_lanes != 0) lock_translation_lanes(solver, batch);
}

inline void gather_deltas(const BodyState *states, const uint32_t *slots, W3 &position, WQuat &rotation) {
    V128 x, y, z, w;
    transpose(states[slots[0]].position.v, states[slots[1]].position.v, states[slots[2]].position.v, states[slots[3]].position.v, x, y, z, w);
    position = {x, y, z};
    transpose(states[slots[0]].rotation.v, states[slots[1]].rotation.v, states[slots[2]].rotation.v, states[slots[3]].rotation.v, x, y, z, w);
    rotation = {{x, y, z}, w};
}

constexpr float MIN_FRICTION_WEIGHT = 1e-10f;

inline float take(const V128 &v, uint32_t lane) {
    float value;
    __builtin_memcpy(&value, reinterpret_cast<const unsigned char *>(&v) + lane * sizeof(float), sizeof(float));
    return value;
}

inline V128 lanes(const float *values) { return v4f::load4(values); }

inline W3 gather3(Vec3f a, Vec3f b, Vec3f c, Vec3f d) {
    V128 x, y, z, w;
    transpose(a.v, b.v, c.v, d.v, x, y, z, w);
    return {x, y, z};
}

inline W3 select3(const W3 &a, const W3 &b, V128 mask) { return {v4f::select(a.x, b.x, mask), v4f::select(a.y, b.y, mask), v4f::select(a.z, b.z, mask)}; }

inline W3 mask3(const W3 &a, V128 mask) { return {v4f::bit_and(a.x, mask), v4f::bit_and(a.y, mask), v4f::bit_and(a.z, mask)}; }

inline void store3(V128 *out, const W3 &a, V128 mask) {
    out[0] = v4f::bit_and(a.x, mask);
    out[1] = v4f::bit_and(a.y, mask);
    out[2] = v4f::bit_and(a.z, mask);
}

/** a symmetric matrix across the lanes */
struct WSym {
    V128 xx, xy, xz, yy, yz, zz;
};

inline WSym load_sym(const V128 *m) { return {m[0], m[1], m[2], m[3], m[4], m[5]}; }

inline W3 multiply(const WSym &m, const W3 &a) {
    return {v4f::add(v4f::mul(m.xx, a.x), v4f::add(v4f::mul(m.xy, a.y), v4f::mul(m.xz, a.z))),
            v4f::add(v4f::mul(m.xy, a.x), v4f::add(v4f::mul(m.yy, a.y), v4f::mul(m.yz, a.z))),
            v4f::add(v4f::mul(m.xz, a.x), v4f::add(v4f::mul(m.yz, a.y), v4f::mul(m.zz, a.z)))};
}

inline WSym add(const WSym &a, const WSym &b) {
    return {v4f::add(a.xx, b.xx), v4f::add(a.xy, b.xy), v4f::add(a.xz, b.xz), v4f::add(a.yy, b.yy), v4f::add(a.yz, b.yz), v4f::add(a.zz, b.zz)};
}

inline void store_sym(V128 *out, const WSym &m, V128 mask) {
    out[0] = v4f::bit_and(m.xx, mask);
    out[1] = v4f::bit_and(m.xy, mask);
    out[2] = v4f::bit_and(m.xz, mask);
    out[3] = v4f::bit_and(m.yy, mask);
    out[4] = v4f::bit_and(m.yz, mask);
    out[5] = v4f::bit_and(m.zz, mask);
}

/** a by the inverse of the rotation q */
inline W3 inverse_rotate(const WQuat &q, const W3 &a) {
    W3 t = cross(q.xyz, a);
    t = add(t, t);
    const W3 u = cross(q.xyz, t);
    return add(sub(a, scale(t, q.w)), u);
}

inline V128 inverse_or_zero(V128 k) { return v4f::select(v4f::div(v4f::splat(1.0f), k), v4f::zero(), v4f::gt(k, v4f::zero())); }

bool translation_locked(const RigidBody &body) {
    return body.motion_type == MotionType::DYNAMIC && (body.motion_properties.allowed_degrees_of_freedom & 0b111u) != 0b111u;
}

static SolverBody read_body(const RigidBody &body, const Mat4f &inv_inertia) {
    SolverBody out;
    out.inv_inertia_x = {v4f::shuffle2<0, 1, 4, 5>(v4f::shuffle2<0, 4, 0, 4>(inv_inertia.c[0], inv_inertia.c[1]), inv_inertia.c[2])};
    out.inv_inertia_yz = {v4f::shuffle2<1, 5, 6, 6>(inv_inertia.c[1], inv_inertia.c[2])};
    out.motion_type = body.motion_type;
    out.active_index = body.active_index;
    out.translation_locked = translation_locked(body);
    return out;
}

SolverBody read_body(const RigidBody &body) {
    return read_body(body, body.motion_type == MotionType::DYNAMIC
                               ? motion_properties::get_inverse_inertia_for_rotation(body.motion_properties, mat4f::from_quat(body.quaternion))
                               : mat4f::zero());
}

uint32_t slot_of(const SolverBodies &solver_bodies, uint32_t body_index) { return solver_bodies.slots[body_index]; }

const SolverBody &solver_body(const SolverBodies &solver_bodies, uint32_t body_index) { return solver_bodies.bodies[slot_of(solver_bodies, body_index)]; }

/** a lane's contact and its bodies; an empty lane reads zeros */
struct LaneInput {
    const ContactConstraints::Constraint *constraint;
    const SolverBody *body_a;
    const SolverBody *body_b;
};

WSym inverse_inertia_lanes(const SolverBody *const bodies[4], V128 scale_lanes) {
    const W3 x = gather3(bodies[0]->inv_inertia_x, bodies[1]->inv_inertia_x, bodies[2]->inv_inertia_x, bodies[3]->inv_inertia_x);
    const W3 yz = gather3(bodies[0]->inv_inertia_yz, bodies[1]->inv_inertia_yz, bodies[2]->inv_inertia_yz, bodies[3]->inv_inertia_yz);
    float dynamic[4];
    for (uint32_t lane = 0; lane < 4; lane++) dynamic[lane] = bodies[lane]->motion_type == MotionType::DYNAMIC ? __builtin_bit_cast(float, ~0u) : 0.0f;
    const V128 dynamic_mask = lanes(dynamic);
    const W3 sx = mask3(scale(x, scale_lanes), dynamic_mask);
    const W3 syz = mask3(scale(yz, scale_lanes), dynamic_mask);
    return {sx.x, sx.y, sx.z, syz.x, syz.y, syz.z};
}

static_assert(sizeof(ContactConstraintPoint) == 8 * sizeof(float));
static_assert(offsetof(ContactConstraint, inv_mass_b) == offsetof(ContactConstraint, friction) + 3 * sizeof(float));
static_assert(offsetof(ContactConstraint, surface_velocity_2) == offsetof(ContactConstraint, inv_inertia_scale_a) + 3 * sizeof(float));
static_assert(offsetof(ContactConstraint, twist_lambda) == offsetof(ContactConstraint, surface_twist) + 3 * sizeof(float));

void fill_batch(ContactBatch &batch, ContactPointBlock *points, const LaneInput inputs[4], const BodyState *states, uint32_t valid_lanes, float warm_start_ratio,
                Softness contact_softness, Softness static_softness, float inv_speculative_distance) {
    const V128 zero = v4f::zero();
    const float all = __builtin_bit_cast(float, ~0u);
    const ContactConstraints::Constraint *c[4];
    const SolverBody *body_a[4];
    const SolverBody *body_b[4];
    float valid[4], moving_a[4], moving_b[4], against_static[4];
    for (uint32_t lane = 0; lane < 4; lane++) {
        c[lane] = inputs[lane].constraint;
        body_a[lane] = inputs[lane].body_a;
        body_b[lane] = inputs[lane].body_b;
        valid[lane] = (valid_lanes >> lane) & 1u ? all : 0.0f;
        const bool static_a = body_a[lane]->motion_type == MotionType::STATIC;
        const bool static_b = body_b[lane]->motion_type == MotionType::STATIC;
        moving_a[lane] = static_a ? 0.0f : all;
        moving_b[lane] = static_b ? 0.0f : all;
        against_static[lane] = static_a || static_b ? all : 0.0f;
    }
    V128 friction_lanes, restitution_lanes, im_a, im_b, scale_a, scale_b, surface_1, surface_2, surface_twist, lambda_1, lambda_2, twist_lambda;
    transpose(v4f::load4(&c[0]->friction), v4f::load4(&c[1]->friction), v4f::load4(&c[2]->friction), v4f::load4(&c[3]->friction), friction_lanes,
              restitution_lanes, im_a, im_b);
    transpose(v4f::load4(&c[0]->inv_inertia_scale_a), v4f::load4(&c[1]->inv_inertia_scale_a), v4f::load4(&c[2]->inv_inertia_scale_a),
              v4f::load4(&c[3]->inv_inertia_scale_a), scale_a, scale_b, surface_1, surface_2);
    transpose(v4f::load4(&c[0]->surface_twist), v4f::load4(&c[1]->surface_twist), v4f::load4(&c[2]->surface_twist), v4f::load4(&c[3]->surface_twist),
              surface_twist, lambda_1, lambda_2, twist_lambda);
    const V128 mask = lanes(valid);
    const V128 mask_a = lanes(moving_a);
    const V128 mask_b = lanes(moving_b);
    const V128 warm = v4f::splat(warm_start_ratio);
    const WSym ii_a = inverse_inertia_lanes(body_a, scale_a);
    const WSym ii_b = inverse_inertia_lanes(body_b, scale_b);

    const W3 normal = gather3(vec3f::load(c[0]->normal), vec3f::load(c[1]->normal), vec3f::load(c[2]->normal), vec3f::load(c[3]->normal));
    const W3 tangent_1 = gather3(vec3f::load(c[0]->tangent_1), vec3f::load(c[1]->tangent_1), vec3f::load(c[2]->tangent_1), vec3f::load(c[3]->tangent_1));
    const W3 tangent_2 = gather3(vec3f::load(c[0]->tangent_2), vec3f::load(c[1]->tangent_2), vec3f::load(c[2]->tangent_2), vec3f::load(c[3]->tangent_2));
    const W3 still = {zero, zero, zero};

    batch.inv_mass_a = v4f::bit_and(im_a, mask);
    batch.inv_mass_b = v4f::bit_and(im_b, mask);
    store_sym(batch.inv_inertia_a, ii_a, mask);
    store_sym(batch.inv_inertia_b, ii_b, mask);
    store3(batch.normal, normal, mask);
    store3(batch.tangent_1, tangent_1, mask);
    store3(batch.tangent_2, tangent_2, mask);
    batch.friction = v4f::bit_and(friction_lanes, mask);
    batch.restitution = v4f::bit_and(restitution_lanes, mask);
    const V128 static_mask = lanes(against_static);
    batch.bias_rate = v4f::bit_and(v4f::select(v4f::splat(static_softness.bias_rate), v4f::splat(contact_softness.bias_rate), static_mask), mask);
    batch.mass_scale = v4f::bit_and(v4f::select(v4f::splat(static_softness.mass_scale), v4f::splat(contact_softness.mass_scale), static_mask), mask);
    batch.impulse_scale =
        v4f::bit_and(v4f::select(v4f::splat(static_softness.impulse_scale), v4f::splat(contact_softness.impulse_scale), static_mask), mask);

    const V128 inv_mass_sum = v4f::add(im_a, im_b);
    const V128 inv_tau = v4f::splat(inv_speculative_distance);
    const V128 two = v4f::splat(2.0f);
    const V128 one = v4f::splat(1.0f);
    const V128 min_weight = v4f::splat(MIN_FRICTION_WEIGHT);
    W3 centre_a = still;
    W3 centre_b = still;
    V128 total_weight = zero;
    for (uint32_t i = 0; i < batch.num_points; i++) {
        ContactPointBlock &block = points[i];
        const float *p[4];
        for (uint32_t lane = 0; lane < 4; lane++) p[lane] = reinterpret_cast<const float *>(&c[lane]->contact_points[i]);
        W3 anchor_a, anchor_b;
        V128 separation, lambda;
        transpose(v4f::load4(p[0]), v4f::load4(p[1]), v4f::load4(p[2]), v4f::load4(p[3]), anchor_a.x, anchor_a.y, anchor_a.z, anchor_b.x);
        transpose(v4f::load4(p[0] + 4), v4f::load4(p[1] + 4), v4f::load4(p[2] + 4), v4f::load4(p[3] + 4), anchor_b.y, anchor_b.z, separation,
                  lambda);

        const W3 r1_x_normal = cross(anchor_a, normal);
        const W3 r2_x_normal = cross(anchor_b, normal);
        const V128 normal_k = v4f::add(v4f::add(inv_mass_sum, dot(r1_x_normal, multiply(ii_a, r1_x_normal))), dot(r2_x_normal, multiply(ii_b, r2_x_normal)));
        store3(block.anchor_a, anchor_a, mask);
        store3(block.anchor_b, anchor_b, mask);
        block.normal_mass = v4f::bit_and(inverse_or_zero(normal_k), mask);
        block.normal_impulse = v4f::bit_and(v4f::mul(lambda, warm), mask);
        block.total_normal_impulse = zero;
        block.restitution_impulse = zero;
        block.relative_velocity = zero;
        block.base_separation = v4f::bit_and(v4f::sub(separation, dot(sub(anchor_b, anchor_a), normal)), mask);

        // At zero range use the positive-distance limit: touching points retain full weight.
        const V128 weight = inv_speculative_distance == 0.0f ? v4f::select(min_weight, one, v4f::gt(separation, zero))
            : v4f::fmin(v4f::fmax(v4f::sub(two, v4f::mul(separation, inv_tau)), min_weight), one);
        centre_a = add(scale(anchor_a, weight), centre_a);
        centre_b = add(scale(anchor_b, weight), centre_b);
        total_weight = v4f::add(total_weight, weight);
    }
    const V128 inv_total_weight = v4f::div(one, total_weight);
    centre_a = scale(centre_a, inv_total_weight);
    centre_b = scale(centre_b, inv_total_weight);
    store3(batch.centre_a, centre_a, mask);
    store3(batch.centre_b, centre_b, mask);
    for (uint32_t i = 0; i < batch.num_points; i++) {
        const W3 d = sub(centre_a, load3(points[i].anchor_a));
        points[i].lever_arm = v4f::bit_and(v4f::sqrt(dot(d, d)), mask);
    }

    const W3 centre_a_x_tangent_1 = cross(centre_a, tangent_1);
    const W3 centre_a_x_tangent_2 = cross(centre_a, tangent_2);
    const W3 centre_b_x_tangent_1 = cross(centre_b, tangent_1);
    const W3 centre_b_x_tangent_2 = cross(centre_b, tangent_2);
    const W3 inv_i1_centre_a_x_tangent_1 = multiply(ii_a, centre_a_x_tangent_1);
    const W3 inv_i1_centre_a_x_tangent_2 = multiply(ii_a, centre_a_x_tangent_2);
    const W3 inv_i2_centre_b_x_tangent_1 = multiply(ii_b, centre_b_x_tangent_1);
    const W3 inv_i2_centre_b_x_tangent_2 = multiply(ii_b, centre_b_x_tangent_2);
    const V128 k_11 = v4f::add(v4f::add(inv_mass_sum, dot(centre_a_x_tangent_1, inv_i1_centre_a_x_tangent_1)),
                               dot(centre_b_x_tangent_1, inv_i2_centre_b_x_tangent_1));
    const V128 k_22 = v4f::add(v4f::add(inv_mass_sum, dot(centre_a_x_tangent_2, inv_i1_centre_a_x_tangent_2)),
                               dot(centre_b_x_tangent_2, inv_i2_centre_b_x_tangent_2));
    const V128 k_12 = v4f::add(dot(centre_a_x_tangent_1, inv_i1_centre_a_x_tangent_2), dot(centre_b_x_tangent_1, inv_i2_centre_b_x_tangent_2));
    const V128 determinant = v4f::sub(v4f::mul(k_11, k_22), v4f::mul(k_12, k_12));
    const V128 inv_determinant = v4f::select(zero, v4f::div(one, determinant), v4f::eq(determinant, zero));
    batch.inverse_tangent_mass_11 = v4f::bit_and(v4f::mul(inv_determinant, k_22), mask);
    batch.inverse_tangent_mass_12 = v4f::bit_and(v4f::mul(v4f::neg(inv_determinant), k_12), mask);
    batch.inverse_tangent_mass_22 = v4f::bit_and(v4f::mul(inv_determinant, k_11), mask);

    batch.tangent_velocity_1 = v4f::bit_and(v4f::neg(surface_1), mask);
    batch.tangent_velocity_2 = v4f::bit_and(v4f::neg(surface_2), mask);
    batch.friction_impulse_1 = v4f::bit_and(v4f::mul(lambda_1, warm), mask);
    batch.friction_impulse_2 = v4f::bit_and(v4f::mul(lambda_2, warm), mask);

    const V128 twist_k = dot(normal, multiply(add(ii_a, ii_b), normal));
    batch.twist_mass = v4f::bit_and(inverse_or_zero(twist_k), mask);
    batch.twist_velocity = v4f::bit_and(v4f::neg(surface_twist), mask);
    batch.twist_impulse = v4f::bit_and(v4f::mul(twist_lambda, warm), mask);

    if (!v4f::any_true(v4f::gt(v4f::bit_and(restitution_lanes, mask), zero))) return;
    const W3 velocity_a = select3(gather<&BodyState::linear_velocity>(states, batch.state_a), still, mask_a);
    const W3 velocity_b = select3(gather<&BodyState::linear_velocity>(states, batch.state_b), still, mask_b);
    const W3 angular_a = select3(gather<&BodyState::angular_velocity>(states, batch.state_a), still, mask_a);
    const W3 angular_b = select3(gather<&BodyState::angular_velocity>(states, batch.state_b), still, mask_b);
    for (uint32_t i = 0; i < batch.num_points; i++) {
        ContactPointBlock &block = points[i];
        const W3 anchor_a = load3(block.anchor_a);
        const W3 anchor_b = load3(block.anchor_b);
        const W3 relative_velocity = sub(add(velocity_b, cross(angular_b, anchor_b)), add(velocity_a, cross(angular_a, anchor_a)));
        block.relative_velocity = v4f::bit_and(dot(relative_velocity, normal), mask);
    }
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

/** the normal in each body's frame at the start of the step, and the separation the bodies' motion adds along it */
struct MovedNormal {
    V128 separation;
    W3 a;
    W3 b;
};

template <StaticBody STATIC>
MovedNormal moved_normal(const BatchMotion &motion, const W3 &normal) {
    MovedNormal out;
    out.separation = dot(normal, motion.delta_position);
    out.a = STATIC == StaticBody::A ? normal : inverse_rotate(motion.delta_rotation_a, normal);
    out.b = STATIC == StaticBody::B ? normal : inverse_rotate(motion.delta_rotation_b, normal);
    return out;
}

inline V128 current_separation(const MovedNormal &moved, const W3 &anchor_a, const W3 &anchor_b, V128 base_separation) {
    return v4f::add(v4f::add(moved.separation, v4f::sub(dot(moved.b, anchor_b), dot(moved.a, anchor_a))), base_separation);
}

inline W3 multiply_add(const W3 &a, V128 s, const W3 &b) { return add(a, scale(b, s)); }

inline W3 multiply_sub(const W3 &a, V128 s, const W3 &b) { return sub(a, scale(b, s)); }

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

void read_bodies(SolverBodies &out, TempAllocator &temp, Bodies &bodies, const ContactConstraints &contact_constraints, const Contacts &contacts) {
    read_inactive_bodies(out, temp, bodies, contact_constraints, contacts);
    for (uint32_t i = 0; i < bodies.active_body_count; i++) read_solver_body(out, i, *bodies.pool[bodies.active_body_indices[i]]);
}

void read_inactive_bodies(SolverBodies &out, TempAllocator &temp, Bodies &bodies, const ContactConstraints &contact_constraints, const Contacts &contacts) {
    const uint32_t active_count = bodies.active_body_count;
    out.slots = {bodies.solver_slots.data, bodies.solver_slots.length};
    out.slotted_capacity = active_count + 2 * contact_constraints.contact_indices.length;
    out.slotted = temp_allocator::allocate_span<uint32_t>(temp, out.slotted_capacity);
    for (uint32_t i = 0; i < active_count; i++) {
        out.slotted[i] = bodies.active_body_indices[i];
        out.slots[out.slotted[i]] = i;
    }

    uint32_t count = active_count + 2;
    uint32_t num_slotted = active_count;
    for (uint32_t i = 0; i < contact_constraints.contact_indices.length; i++) {
        const Contacts::Contact &contact = contact_constraints::contact_at(contact_constraints, contacts, i);
        if (out.slots[contact.body_index_a] == sleep::INACTIVE_BODY_INDEX) {
            out.slots[contact.body_index_a] = count++;
            out.slotted[num_slotted++] = contact.body_index_a;
        }
        if (out.slots[contact.body_index_b] == sleep::INACTIVE_BODY_INDEX) {
            out.slots[contact.body_index_b] = count++;
            out.slotted[num_slotted++] = contact.body_index_b;
        }
    }
    out.slotted.length = num_slotted;

    out.bodies = temp_allocator::allocate_span<SolverBody>(temp, count);
    out.states = temp_allocator::allocate_span<BodyState>(temp, count);
    out.allowed_dofs = temp_allocator::allocate_span<uint32_t>(temp, count);
    const auto read = [&](uint32_t slot, RigidBody &body) { read_solver_body(out, slot, body); };
    for (uint32_t slot = active_count; slot < active_count + 2; slot++) {
        out.states[slot] = {vec3f::zero(), vec3f::zero(), vec3f::zero(), quatf::identity()};
        out.allowed_dofs[slot] = 0;
    }
    for (uint32_t i = active_count; i < num_slotted; i++) read(i + 2, *bodies.pool[out.slotted[i]]);
}

void read_solver_body(SolverBodies &out, uint32_t slot, const RigidBody &body) {
    out.bodies[slot] = read_body(body);
    out.states[slot] = {body.motion_properties.linear_velocity, body.motion_properties.angular_velocity, vec3f::zero(), quatf::identity()};
    out.allowed_dofs[slot] = body.motion_properties.allowed_degrees_of_freedom;
}

void read_solver_body(SolverBodies &out, uint32_t slot, RigidBody &body, uint32_t step_stamp) {
    out.bodies[slot] = read_body(body, body.motion_type == MotionType::DYNAMIC
                                           ? motion_properties::get_world_inverse_inertia(body.motion_properties, body.quaternion, step_stamp)
                                           : mat4f::zero());
    out.states[slot] = {body.motion_properties.linear_velocity, body.motion_properties.angular_velocity, vec3f::zero(), quatf::identity()};
    out.allowed_dofs[slot] = body.motion_properties.allowed_degrees_of_freedom;
}

void write_velocities(const SolverBodies &solver_bodies, Bodies &bodies) {
    for (uint32_t i = 0; i < bodies.active_body_count; i++) {
        MotionProperties &motion_properties = bodies.pool[bodies.active_body_indices[i]]->motion_properties;
        motion_properties.linear_velocity = solver_bodies.states[i].linear_velocity;
        motion_properties.angular_velocity = solver_bodies.states[i].angular_velocity;
    }
    write_inactive_velocities(solver_bodies, bodies);
}

void write_inactive_velocities(const SolverBodies &solver_bodies, Bodies &bodies) {
    const uint32_t first_inactive = solver_bodies.bodies.length - (solver_bodies.slotted.length - bodies.active_body_count);
    for (uint32_t slot = first_inactive; slot < solver_bodies.bodies.length; slot++) {
        RigidBody &body = *bodies.pool[solver_bodies.slotted[slot - 2]];
        if (body.motion_type == MotionType::STATIC) continue;
        body.motion_properties.linear_velocity = solver_bodies.states[slot].linear_velocity;
        body.motion_properties.angular_velocity = solver_bodies.states[slot].angular_velocity;
    }
}

void release_bodies(SolverBodies &solver_bodies, TempAllocator &temp) {
    temp_allocator::free_span(temp, solver_bodies.allowed_dofs);
    temp_allocator::free_span(temp, solver_bodies.states);
    temp_allocator::free_span(temp, solver_bodies.bodies);
    for (uint32_t i = 0; i < solver_bodies.slotted.length; i++) solver_bodies.slots[solver_bodies.slotted[i]] = sleep::INACTIVE_BODY_INDEX;
    temp_allocator::free(temp, solver_bodies.slotted.data, solver_bodies.slotted_capacity);
}

void begin_colouring(ContactSolver &solver, TempAllocator &temp, const Bodies &bodies) {
    solver.body_colours = temp_allocator::allocate_span<uint32_t>(temp, bodies.active_body_count);
    for (uint32_t i = 0; i < solver.body_colours.length; i++) solver.body_colours[i] = 0;
}

uint32_t colour_group(ContactSolver &solver, const RigidBody &body_a, const RigidBody &body_b) {
    return group_of(assign_colour(solver.body_colours.data, body_a, body_b));
}

struct ColourBody {
    MotionType motion_type;
    uint32_t active_index;
};

static ColourBody colour_body(const JointBody &body, uint32_t active_body_count) {
    return {body.dynamic ? MotionType::DYNAMIC : MotionType::STATIC, body.slot < active_body_count ? body.slot : sleep::INACTIVE_BODY_INDEX};
}

uint32_t colour_group(ContactSolver &solver, const JointBody &body_a, const JointBody &body_b) {
    const uint32_t count = solver.body_colours.length;
    return group_of(assign_colour(solver.body_colours.data, colour_body(body_a, count), colour_body(body_b, count)));
}

[[gnu::noinline]] void prepare(ContactSolver &solver, TempAllocator &temp, ContactConstraints &contact_constraints, Contacts &contacts, Bodies &bodies,
             const SolverBodies &solver_bodies, collections::Span<const uint32_t> constraint_indices, float warm_start_ratio,
             Softness contact_softness, Softness static_softness, float speculative_distance) {
    const uint32_t count = constraint_indices.length;
    constexpr uint32_t BUCKETS = GRAPH_GROUP_COUNT * BUCKETS_PER_GROUP;

    solver.buckets = temp_allocator::allocate_span<uint32_t>(temp, count);
    solver.order = temp_allocator::allocate_span<uint32_t>(temp, count);
    solver.states = solver_bodies.states.data;
    solver.allowed_dofs = solver_bodies.allowed_dofs.data;

    // the contacts that keep their colour are bucketed as they go; the rest, in order, take a colour after
    uint32_t bucket_counts[BUCKETS] = {};
    uint32_t uncoloured = 0;
    for (uint32_t k = 0; k < count; k++) {
        const Contacts::Contact &contact = contacts.contacts[contact_constraints.contact_indices[constraint_indices[k]]];
        const ContactConstraints::Constraint &constraint = contact.constraint;
        const uint32_t colour = contact.colour;
        const SolverBody &body_a = solver_body(solver_bodies, contact.body_index_a);
        const SolverBody &body_b = solver_body(solver_bodies, contact.body_index_b);
        const uint32_t kept = keep_colour(solver.body_colours.data, body_a, body_b, colour);
        if (kept == contacts::NO_COLOUR) {
            solver.order[uncoloured++] = k;
            continue;
        }
        const uint32_t bucket = bucket_of(kept, constraint.num_contact_points, static_body_of(body_a, body_b));
        solver.buckets[k] = bucket;
        bucket_counts[bucket]++;
    }
    for (uint32_t i = 0; i < uncoloured; i++) {
        const uint32_t k = solver.order[i];
        Contacts::Contact &contact = contacts.contacts[contact_constraints.contact_indices[constraint_indices[k]]];
        const ContactConstraints::Constraint &constraint = contact.constraint;
        const SolverBody &body_a = solver_body(solver_bodies, contact.body_index_a);
        const SolverBody &body_b = solver_body(solver_bodies, contact.body_index_b);
        const uint32_t colour = assign_colour(solver.body_colours.data, body_a, body_b);
        contact.colour = colour == OVERFLOW_COLOUR ? contacts::NO_COLOUR : colour;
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

    const float inv_speculative_distance = speculative_distance > 0.0f ? 1.0f / speculative_distance : 0.0f;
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
            batch.translation_locked_lanes = 0;
            batch.static_body = bucket_static_body(bucket);
            batch.first_point = point_index;
            batch.num_points = points_per_lane;
            for (uint32_t lane = 0; lane < 4; lane++) {
                batch.state_a[lane] = padding_slot;
                batch.state_b[lane] = padding_slot;
                batch.contact_index[lane] = ~0u;
            }
            for (uint32_t lane = 0; lane < lanes_per_batch && next < end; lane++, next++) solver.buckets[next] = (batch_index - 1) * 4 + lane;
            point_index += points_per_lane;
        }
    }
    solver.group_batch_start[GRAPH_GROUP_COUNT] = batch_index;

    for (uint32_t k = 0; k < count; k++) {
        const uint32_t slot = solver.buckets[solver.order[k]];
        ContactBatch &batch = solver.batches[slot / 4];
        const uint32_t lane = slot % 4;
        const uint32_t constraint_index = contact_constraints.contact_indices[constraint_indices[k]];
        const Contacts::Contact &contact = contacts.contacts[constraint_index];
        batch.state_a[lane] = slot_of(solver_bodies, contact.body_index_a);
        batch.state_b[lane] = slot_of(solver_bodies, contact.body_index_b);
        batch.contact_index[lane] = constraint_index;
        if (solver_bodies.bodies[batch.state_a[lane]].translation_locked) batch.translation_locked_lanes |= 1u << lane;
        if (solver_bodies.bodies[batch.state_b[lane]].translation_locked) batch.translation_locked_lanes |= 16u << lane;
    }

    static const ContactConstraints::Constraint empty_constraint = {};
    static const SolverBody still_body = {};
    for (uint32_t b = 0; b < num_batches; b++) {
        ContactBatch &batch = solver.batches[b];
        LaneInput inputs[4];
        uint32_t valid_lanes = 0;
        for (uint32_t lane = 0; lane < 4; lane++) {
            if (batch.contact_index[lane] == ~0u) {
                inputs[lane] = {&empty_constraint, &still_body, &still_body};
                continue;
            }
            valid_lanes |= 1u << lane;
            inputs[lane] = {&contacts.contacts[batch.contact_index[lane]].constraint, &solver_bodies.bodies[batch.state_a[lane]],
                            &solver_bodies.bodies[batch.state_b[lane]]};
        }
        fill_batch(batch, &solver.points[batch.first_point], inputs, solver_bodies.states.data, valid_lanes, warm_start_ratio, contact_softness, static_softness,
                   inv_speculative_distance);
    }
}

[[gnu::noinline]] void warm_start(ContactSolver &solver, uint32_t group) {
    const V128 zero = v4f::zero();
    for_each_batch(solver, solver.group_batch_start[group], solver.group_batch_start[group + 1], [&]<StaticBody STATIC>(const ContactBatch &batch) {
        V128 total_normal_impulse = zero;
        W3 moment_a = {zero, zero, zero};
        W3 moment_b = {zero, zero, zero};
        for (uint32_t p = 0; p < batch.num_points; p++) {
            const ContactPointBlock &point = solver.points[batch.first_point + p];
            total_normal_impulse = v4f::add(total_normal_impulse, point.normal_impulse);
            moment_a = multiply_add(moment_a, point.normal_impulse, load3(point.anchor_a));
            moment_b = multiply_add(moment_b, point.normal_impulse, load3(point.anchor_b));
        }
        const W3 normal = load3(batch.normal);
        const W3 friction_impulse = multiply_add(scale(load3(batch.tangent_1), batch.friction_impulse_1), batch.friction_impulse_2, load3(batch.tangent_2));
        const W3 linear = multiply_add(friction_impulse, total_normal_impulse, normal);
        const W3 twist = scale(normal, batch.twist_impulse);
        const W3 angular_a = add(add(cross(moment_a, normal), cross(load3(batch.centre_a), friction_impulse)), twist);
        const W3 angular_b = add(add(cross(moment_b, normal), cross(load3(batch.centre_b), friction_impulse)), twist);

        BodyLanes a, b;
        gather_bodies<STATIC>(solver.states, batch, a, b);
        a.angular = sub(a.angular, multiply(load_sym(batch.inv_inertia_a), angular_a));
        a.linear = multiply_sub(a.linear, batch.inv_mass_a, linear);
        b.angular = add(b.angular, multiply(load_sym(batch.inv_inertia_b), angular_b));
        b.linear = multiply_add(b.linear, batch.inv_mass_b, linear);
        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

[[gnu::noinline]] void push(ContactSolver &solver, uint32_t group, float inv_substep_time, float contact_speed) {
    const V128 zero = v4f::zero();
    const V128 one = v4f::splat(1.0f);
    const V128 inv_h = v4f::splat(inv_substep_time);
    const V128 min_bias = v4f::splat(-contact_speed);
    for_each_batch(solver, solver.group_batch_start[group], solver.group_batch_start[group + 1], [&]<StaticBody STATIC>(const ContactBatch &batch) {
        BodyLanes a, b;
        gather_bodies<STATIC>(solver.states, batch, a, b);
        const BatchMotion motion = gather_motion<STATIC>(batch, solver.states);
        const V128 soft_bias_rate = v4f::mul(batch.mass_scale, batch.bias_rate);
        const V128 inv_mass = v4f::add(batch.inv_mass_a, batch.inv_mass_b);
        const WSym inv_inertia_a = load_sym(batch.inv_inertia_a);
        const WSym inv_inertia_b = load_sym(batch.inv_inertia_b);
        const W3 normal = load3(batch.normal);
        const MovedNormal moved = moved_normal<STATIC>(motion, normal);

        V128 linear_normal_velocity = dot(normal, sub(b.linear, a.linear));
        V128 manifold_impulse = zero;
        for (uint32_t p = 0; p < batch.num_points; p++) {
            ContactPointBlock &point = solver.points[batch.first_point + p];
            const W3 anchor_a = load3(point.anchor_a);
            const W3 anchor_b = load3(point.anchor_b);
            const V128 separation = current_separation(moved, anchor_a, anchor_b, point.base_separation);
            const V128 separated = v4f::gt(separation, zero);
            const V128 bias = v4f::select(v4f::mul(separation, inv_h), v4f::max(v4f::mul(soft_bias_rate, separation), min_bias), separated);
            const V128 mass_scale = v4f::select(one, batch.mass_scale, separated);
            const V128 impulse_scale = v4f::select(zero, batch.impulse_scale, separated);

            const W3 u_a = cross(anchor_a, normal);
            const W3 u_b = cross(anchor_b, normal);
            const V128 vn = v4f::add(linear_normal_velocity, v4f::sub(dot(u_b, b.angular), dot(u_a, a.angular)));
            const V128 negative_impulse =
                v4f::add(v4f::mul(point.normal_mass, v4f::add(v4f::mul(mass_scale, vn), bias)), v4f::mul(impulse_scale, point.normal_impulse));
            const V128 impulse = v4f::max(v4f::neg(negative_impulse), v4f::neg(point.normal_impulse));
            point.normal_impulse = v4f::add(point.normal_impulse, impulse);

            linear_normal_velocity = v4f::add(linear_normal_velocity, v4f::mul(inv_mass, impulse));
            manifold_impulse = v4f::add(manifold_impulse, impulse);
            a.angular = multiply_sub(a.angular, impulse, multiply(inv_inertia_a, u_a));
            b.angular = multiply_add(b.angular, impulse, multiply(inv_inertia_b, u_b));
        }
        const W3 linear = scale(normal, manifold_impulse);
        a.linear = multiply_sub(a.linear, batch.inv_mass_a, linear);
        b.linear = multiply_add(b.linear, batch.inv_mass_b, linear);
        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

[[gnu::noinline]] void relax(ContactSolver &solver, uint32_t group, float inv_substep_time) {
    const V128 zero = v4f::zero();
    const V128 one = v4f::splat(1.0f);
    const V128 epsilon = v4f::splat(scalar::FLOAT_EPSILON);
    const V128 inv_h = v4f::splat(inv_substep_time);
    for_each_batch(solver, solver.group_batch_start[group], solver.group_batch_start[group + 1], [&]<StaticBody STATIC>(ContactBatch &batch) {
        BodyLanes a, b;
        gather_bodies<STATIC>(solver.states, batch, a, b);
        const BatchMotion motion = gather_motion<STATIC>(batch, solver.states);
        const V128 inv_mass = v4f::add(batch.inv_mass_a, batch.inv_mass_b);
        const WSym inv_inertia_a = load_sym(batch.inv_inertia_a);
        const WSym inv_inertia_b = load_sym(batch.inv_inertia_b);
        const W3 normal = load3(batch.normal);
        const MovedNormal moved = moved_normal<STATIC>(motion, normal);

        const W3 tangent_1 = load3(batch.tangent_1);
        const W3 tangent_2 = load3(batch.tangent_2);
        const W3 relative_linear = sub(b.linear, a.linear);
        V128 linear_normal_velocity = dot(normal, relative_linear);
        const V128 linear_tangent_velocity_1 = v4f::sub(dot(tangent_1, relative_linear), batch.tangent_velocity_1);
        const V128 linear_tangent_velocity_2 = v4f::sub(dot(tangent_2, relative_linear), batch.tangent_velocity_2);
        V128 manifold_impulse = zero;
        V128 total_normal_impulse = zero;
        V128 total_twist_limit = zero;
        for (uint32_t p = 0; p < batch.num_points; p++) {
            ContactPointBlock &point = solver.points[batch.first_point + p];
            const W3 anchor_a = load3(point.anchor_a);
            const W3 anchor_b = load3(point.anchor_b);
            const V128 separation = current_separation(moved, anchor_a, anchor_b, point.base_separation);
            const V128 bias = v4f::max(zero, v4f::mul(separation, inv_h));

            const W3 u_a = cross(anchor_a, normal);
            const W3 u_b = cross(anchor_b, normal);
            const V128 vn = v4f::add(linear_normal_velocity, v4f::sub(dot(u_b, b.angular), dot(u_a, a.angular)));
            const V128 negative_impulse = v4f::mul(point.normal_mass, v4f::add(vn, bias));
            const V128 impulse = v4f::max(v4f::neg(negative_impulse), v4f::neg(point.normal_impulse));
            const V128 total = v4f::add(point.normal_impulse, impulse);
            point.normal_impulse = total;
            point.total_normal_impulse = v4f::add(point.total_normal_impulse, total);
            total_normal_impulse = v4f::add(total_normal_impulse, total);
            total_twist_limit = v4f::add(total_twist_limit, v4f::mul(point.lever_arm, total));

            linear_normal_velocity = v4f::add(linear_normal_velocity, v4f::mul(inv_mass, impulse));
            manifold_impulse = v4f::add(manifold_impulse, impulse);
            a.angular = multiply_sub(a.angular, impulse, multiply(inv_inertia_a, u_a));
            b.angular = multiply_add(b.angular, impulse, multiply(inv_inertia_b, u_b));
        }

        {
            const V128 twist_speed = v4f::sub(dot(normal, sub(b.angular, a.angular)), batch.twist_velocity);
            const V128 max_impulse = v4f::mul(batch.friction, total_twist_limit);
            const V128 old_impulse = batch.twist_impulse;
            V128 impulse = v4f::neg(v4f::mul(batch.twist_mass, twist_speed));
            impulse = v4f::max(v4f::sub(v4f::neg(max_impulse), old_impulse), v4f::min(impulse, v4f::sub(max_impulse, old_impulse)));
            batch.twist_impulse = v4f::add(old_impulse, impulse);
            a.angular = multiply_sub(a.angular, impulse, multiply(inv_inertia_a, normal));
            b.angular = multiply_add(b.angular, impulse, multiply(inv_inertia_b, normal));
        }

        {
            const W3 centre_a = load3(batch.centre_a);
            const W3 centre_b = load3(batch.centre_b);
            const W3 angular_relative_velocity = sub(cross(b.angular, centre_b), cross(a.angular, centre_a));
            const V128 tangent_speed_1 = v4f::add(linear_tangent_velocity_1, dot(angular_relative_velocity, tangent_1));
            const V128 tangent_speed_2 = v4f::add(linear_tangent_velocity_2, dot(angular_relative_velocity, tangent_2));
            const V128 delta_1 = v4f::neg(v4f::add(v4f::mul(batch.inverse_tangent_mass_11, tangent_speed_1), v4f::mul(batch.inverse_tangent_mass_12, tangent_speed_2)));
            const V128 delta_2 = v4f::neg(v4f::add(v4f::mul(batch.inverse_tangent_mass_12, tangent_speed_1), v4f::mul(batch.inverse_tangent_mass_22, tangent_speed_2)));
            V128 total_1 = v4f::add(batch.friction_impulse_1, delta_1);
            V128 total_2 = v4f::add(batch.friction_impulse_2, delta_2);
            const V128 max_impulse = v4f::mul(batch.friction, total_normal_impulse);
            const V128 length_squared = v4f::add(v4f::mul(total_1, total_1), v4f::mul(total_2, total_2));
            const V128 over = v4f::gt(length_squared, v4f::mul(max_impulse, max_impulse));
            const V128 clamp = v4f::select(v4f::div(max_impulse, v4f::add(v4f::sqrt(length_squared), epsilon)), one, over);
            total_1 = v4f::mul(clamp, total_1);
            total_2 = v4f::mul(clamp, total_2);
            const V128 applied_1 = v4f::sub(total_1, batch.friction_impulse_1);
            const V128 applied_2 = v4f::sub(total_2, batch.friction_impulse_2);
            batch.friction_impulse_1 = total_1;
            batch.friction_impulse_2 = total_2;

            W3 linear = add(scale(tangent_1, applied_1), scale(tangent_2, applied_2));
            a.angular = sub(a.angular, multiply(inv_inertia_a, cross(centre_a, linear)));
            b.angular = add(b.angular, multiply(inv_inertia_b, cross(centre_b, linear)));
            linear = multiply_add(linear, manifold_impulse, normal);
            a.linear = multiply_sub(a.linear, batch.inv_mass_a, linear);
            b.linear = multiply_add(b.linear, batch.inv_mass_b, linear);
        }
        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

[[gnu::noinline]] void apply_restitution(ContactSolver &solver, float inv_substep_time, float threshold) {
    const V128 zero = v4f::zero();
    const V128 inv_h = v4f::splat(inv_substep_time);
    const V128 negative_threshold = v4f::splat(-threshold);
    for_each_batch(solver, 0, solver.batches.length, [&]<StaticBody STATIC>(const ContactBatch &batch) {
        const V128 bouncy = v4f::gt(batch.restitution, zero);
        if (!v4f::any_true(bouncy)) return;
        BodyLanes a, b;
        gather_bodies<STATIC>(solver.states, batch, a, b);
        const BatchMotion motion = gather_motion<STATIC>(batch, solver.states);
        const WSym inv_inertia_a = load_sym(batch.inv_inertia_a);
        const WSym inv_inertia_b = load_sym(batch.inv_inertia_b);
        const W3 normal = load3(batch.normal);
        const MovedNormal moved = moved_normal<STATIC>(motion, normal);
        for (uint32_t p = 0; p < batch.num_points; p++) {
            ContactPointBlock &point = solver.points[batch.first_point + p];
            const W3 anchor_a = load3(point.anchor_a);
            const W3 anchor_b = load3(point.anchor_b);
            const V128 separation = current_separation(moved, anchor_a, anchor_b, point.base_separation);
            const V128 normal_mass = v4f::select(point.normal_mass, zero, bouncy);
            const V128 compression_impulse = v4f::sub(point.total_normal_impulse, point.restitution_impulse);
            const V128 armed = v4f::bit_and(v4f::bit_and(bouncy, v4f::lt(point.relative_velocity, negative_threshold)), v4f::gt(compression_impulse, zero));
            const V128 speculative_bias = v4f::max(zero, v4f::mul(separation, inv_h));
            const V128 bias = v4f::select(v4f::mul(batch.restitution, point.relative_velocity), speculative_bias, armed);

            const W3 velocity_a = add(a.linear, cross(a.angular, anchor_a));
            const W3 velocity_b = add(b.linear, cross(b.angular, anchor_b));
            const V128 vn = dot(sub(velocity_b, velocity_a), normal);
            const V128 negative_impulse = v4f::mul(normal_mass, v4f::add(vn, bias));
            const V128 total = v4f::max(v4f::sub(point.normal_impulse, negative_impulse), zero);
            V128 impulse = v4f::sub(total, point.normal_impulse);
            const V128 approach_impulse = v4f::min(v4f::max(v4f::neg(v4f::mul(normal_mass, vn)), zero), v4f::max(impulse, zero));
            const V128 allowance = v4f::sub(v4f::mul(batch.restitution, v4f::add(compression_impulse, approach_impulse)), point.restitution_impulse);
            const V128 max_impulse = v4f::add(approach_impulse, v4f::max(allowance, zero));
            impulse = v4f::select(v4f::min(impulse, max_impulse), impulse, armed);

            point.normal_impulse = v4f::add(point.normal_impulse, impulse);
            point.restitution_impulse = v4f::add(point.restitution_impulse, v4f::sub(impulse, approach_impulse));
            point.total_normal_impulse = v4f::add(point.total_normal_impulse, impulse);

            const W3 linear = scale(normal, impulse);
            a.angular = sub(a.angular, multiply(inv_inertia_a, cross(anchor_a, linear)));
            a.linear = multiply_sub(a.linear, batch.inv_mass_a, linear);
            b.angular = add(b.angular, multiply(inv_inertia_b, cross(anchor_b, linear)));
            b.linear = multiply_add(b.linear, batch.inv_mass_b, linear);
        }
        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

[[gnu::noinline]] void store_impulses(const ContactSolver &solver, Contacts &contacts) {
    for (uint32_t i = 0; i < solver.batches.length; i++) {
        const ContactBatch &batch = solver.batches[i];
        for (uint32_t lane = 0; lane < 4; lane++) {
            if (batch.contact_index[lane] == ~0u) continue;
            ContactConstraints::Constraint &constraint = contacts.contacts[batch.contact_index[lane]].constraint;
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
