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
#include "tumble/physics/parallel_for.h"

TUMBLE_NAMESPACE_BEGIN

namespace contact_solver {

/** a body as contact prepare reads it */
struct SolverBody {
    /** the world inverse inertia, zero unless dynamic: its xx, xy and xz, then its yy, yz and zz */
    Vec3f inv_inertia_x;
    Vec3f inv_inertia_yz;
    MotionType motion_type;
    /** sleep::INACTIVE_BODY_INDEX when not in the awake set */
    uint32_t active_index;
    bool translation_locked;
    /** the body's place in the solver's states */
    uint32_t slot;
};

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
        if (batch.translation_locked_lanes & (1u << lane)) lock_translation(solver.states[batch.state_a[lane]], solver.sims[batch.state_a[lane]].motion.allowed_degrees_of_freedom);
        if (batch.translation_locked_lanes & (16u << lane)) lock_translation(solver.states[batch.state_b[lane]], solver.sims[batch.state_b[lane]].motion.allowed_degrees_of_freedom);
    }
}

template <Vec3f BodyState::*FIELD>
inline void scatter_lanes(BodyState *states, const uint32_t *slots, uint32_t lanes, const W3 &v) {
    V128 r0, r1, r2, r3;
    transpose(v.x, v.y, v.z, v.z, r0, r1, r2, r3);
    if (lanes & 1u) (states[slots[0]].*FIELD).v = r0;
    if (lanes & 2u) (states[slots[1]].*FIELD).v = r1;
    if (lanes & 4u) (states[slots[2]].*FIELD).v = r2;
    if (lanes & 8u) (states[slots[3]].*FIELD).v = r3;
}

[[gnu::always_inline]] inline void scatter_side(BodyState *states, const uint32_t *slots, uint32_t lanes, const BodyLanes &body) {
    if (lanes == 0xFu) {
        scatter<&BodyState::linear_velocity>(states, slots, body.linear);
        scatter<&BodyState::angular_velocity>(states, slots, body.angular);
    } else {
        scatter_lanes<&BodyState::linear_velocity>(states, slots, lanes, body.linear);
        scatter_lanes<&BodyState::angular_velocity>(states, slots, lanes, body.angular);
    }
}

template <StaticBody STATIC>
[[gnu::always_inline]] inline void scatter_bodies(const ContactSolver &solver, const ContactBatch &batch, const BodyLanes &a, const BodyLanes &b) {
    if constexpr (STATIC != StaticBody::A) scatter_side(solver.states, batch.state_a, batch.write_lanes & 0xFu, a);
    if constexpr (STATIC != StaticBody::B) scatter_side(solver.states, batch.state_b, batch.write_lanes >> 4 & 0xFu, b);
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


/** the still slot for a static body, the padding slot for a body in no awake set, else the body's place in the awake set */
uint32_t slot_of(const RigidBody &body, uint32_t awake_count) {
    if (bodies::is_active(body)) return body.local_index;
    return body.motion_type == MotionType::STATIC ? awake_count : awake_count + 1;
}

SolverBody read_body(const Bodies &bodies, const RigidBody &body) {
    const BodySim &sim = bodies::sim(bodies, body);
    const bool dynamic = body.motion_type == MotionType::DYNAMIC;
    const Mat4f inv_inertia = dynamic ? sim.motion.world_inverse_inertia : mat4f::zero();
    SolverBody out;
    out.inv_inertia_x = {v4f::shuffle2<0, 1, 4, 5>(v4f::shuffle2<0, 4, 0, 4>(inv_inertia.c[0], inv_inertia.c[1]), inv_inertia.c[2])};
    out.inv_inertia_yz = {v4f::shuffle2<1, 5, 6, 6>(inv_inertia.c[1], inv_inertia.c[2])};
    out.motion_type = body.motion_type;
    out.active_index = bodies::active_index(body);
    out.translation_locked = dynamic && (sim.motion.allowed_degrees_of_freedom & 0b111u) != 0b111u;
    out.slot = slot_of(body, bodies::awake_count(bodies));
    return out;
}

SolverBody solver_body(Bodies &bodies, uint32_t body_index) { return read_body(bodies, *bodies.pool[body_index]); }

/** a lane's contact and its bodies; an empty lane reads zeros */
struct LaneInput {
    const ContactConstraint *constraint;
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
    const ContactConstraint *c[4];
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
constexpr uint32_t WIDE_BUCKETS_PER_GROUP = manifold::MAX_CONTACT_POINTS * STATIC_BODY_KINDS;
constexpr uint32_t BUCKETS_PER_GROUP = WIDE_BUCKETS_PER_GROUP + 1;

template <typename Body>
StaticBody static_body_of(const Body &body_a, const Body &body_b) {
    if (body_a.motion_type == MotionType::STATIC) return StaticBody::A;
    if (body_b.motion_type == MotionType::STATIC) return StaticBody::B;
    return StaticBody::NONE;
}

uint32_t bucket_of(uint32_t colour, uint32_t num_points, StaticBody static_body, bool multiple_rows) {
    const uint32_t group = group_of(colour);
    if (group != 0 && multiple_rows) return group * BUCKETS_PER_GROUP + WIDE_BUCKETS_PER_GROUP;
    const StaticBody kind = group == 0 ? StaticBody::NONE : static_body;
    return group * BUCKETS_PER_GROUP + (num_points - 1) * STATIC_BODY_KINDS + (uint32_t)kind;
}

uint32_t bucket_group(uint32_t bucket) { return bucket / BUCKETS_PER_GROUP; }

uint32_t bucket_points_per_lane(uint32_t bucket) { return bucket % BUCKETS_PER_GROUP / STATIC_BODY_KINDS + 1; }

StaticBody bucket_static_body(uint32_t bucket) { return (StaticBody)(bucket % BUCKETS_PER_GROUP % STATIC_BODY_KINDS); }

bool bucket_is_merged(uint32_t bucket) { return bucket_group(bucket) != 0 && bucket % BUCKETS_PER_GROUP == WIDE_BUCKETS_PER_GROUP; }

struct ManifoldLayout {
    StaticBody side;
    uint32_t point_counts[manifold::MAX_CONTACT_POINTS + 1];
    bool operator==(const ManifoldLayout &) const = default;
};

struct ManifoldRun {
    ManifoldLayout layout;
    uint32_t last_row;
    uint32_t lanes;
};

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

BodyState *reserve_states(Bodies &bodies) {
    SolverSet &awake = bodies.sets.sets[solver_set::AWAKE];
    const uint32_t count = awake.sims.length;
    awake.states.reserve(count + 2);
    BodyState *states = awake.states.data;
    states[count] = body_state::at_rest();
    states[count + 1] = body_state::at_rest();
    return states;
}

BodyState *prepare_states(Bodies &bodies) {
    BodyState *states = reserve_states(bodies);
    const uint32_t count = bodies.sets.sets[solver_set::AWAKE].sims.length;
    for (uint32_t i = 0; i < count; i++) {
        states[i].position = vec3f::zero();
        states[i].rotation = quatf::identity();
    }
    return states;
}

void begin_colouring(ContactSolver &solver, TempAllocator &temp, const Bodies &bodies) {
    solver.body_colours = temp_allocator::allocate_span<uint32_t>(temp, bodies::awake_count(bodies));
    for (uint32_t i = 0; i < solver.body_colours.length; i++) solver.body_colours[i] = 0;
}

struct ColourRigidBody {
    MotionType motion_type;
    uint32_t active_index;
};

uint32_t colour_group(ContactSolver &solver, const RigidBody &body_a, const RigidBody &body_b) {
    return group_of(assign_colour(solver.body_colours.data, ColourRigidBody{body_a.motion_type, bodies::active_index(body_a)},
                                  ColourRigidBody{body_b.motion_type, bodies::active_index(body_b)}));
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

/** a row's manifold's solver row: the points and impulses it starts from, with the bodies' scaled masses and the surface velocities of the contact row */
static void make_constraint(ContactConstraint &c, const Manifold &manifold, const ContactRow &row) {
    const Vec3f normal = vec3f::load(manifold.normal);
    const Vec3f tangent_1 = vec3f::normalized_perpendicular(normal);
    c.normal = manifold.normal;
    vec3f::store(c.tangent_1, tangent_1);
    vec3f::store(c.tangent_2, vec3f::cross(normal, tangent_1));
    c.num_contact_points = manifold.point_count;
    for (uint32_t i = 0; i < manifold.point_count; i++) {
        const ContactPoint &point = manifold.points[i];
        c.contact_points[i] = {point.anchor_a, point.anchor_b, point.separation, point.normal_impulse};
    }
    c.friction = row.friction;
    c.restitution = row.restitution;
    c.inv_mass_a = row.inv_mass_a;
    c.inv_mass_b = row.inv_mass_b;
    c.inv_inertia_scale_a = row.inv_inertia_scale_a;
    c.inv_inertia_scale_b = row.inv_inertia_scale_b;
    c.surface_velocity_1 = row.surface_velocity_1;
    c.surface_velocity_2 = row.surface_velocity_2;
    c.surface_twist = row.surface_twist;
    c.friction_lambda_1 = manifold.friction_impulse_1;
    c.friction_lambda_2 = manifold.friction_impulse_2;
    c.twist_lambda = manifold.twist_impulse;
}

struct BodyTableContext {
    Bodies &bodies;
    SolverBody *table;
};

static void gather_bodies(uint32_t first, uint32_t end, uint32_t, void *context) {
    BodyTableContext &gather = *static_cast<BodyTableContext *>(context);
    for (uint32_t index = first; index < end; index++) {
        if (gather.bodies.sequences[index] == bodies::SLOT_FREE) continue;
        gather.table[index] = solver_body(gather.bodies, index);
    }
}

[[gnu::noinline]] void prepare(ContactSolver &solver, World &world, float warm_start_ratio, Softness contact_softness, Softness static_softness,
             float speculative_distance) {
    TempAllocator &temp = world.temp_allocator;
    ContactConstraints &contact_constraints = world.contact_constraints;
    Contacts &contacts = world.contacts;
    Bodies &bodies = world.bodies;
    const uint32_t item_count = contact_constraints.rows.length;
    ContactRow *rows = contact_constraints.rows.data;
    constexpr uint32_t BUCKETS = GRAPH_GROUP_COUNT * BUCKETS_PER_GROUP;

    // a contact's rows are together; a contact solved a manifold at a time has them in its manifolds' order
    for (uint32_t k = 1; k < item_count; k++) {
        if (rows[k - 1].contact_index != rows[k].contact_index || rows[k - 1].manifold_index <= rows[k].manifold_index) continue;
        const ContactRow row = rows[k];
        uint32_t i = k;
        while (i > 0 && rows[i - 1].contact_index == row.contact_index && rows[i - 1].manifold_index > row.manifold_index) {
            rows[i] = rows[i - 1];
            i--;
        }
        rows[i] = row;
    }
    const auto group_end = [&](uint32_t first) {
        uint32_t end = first + 1;
        while (end < item_count && rows[end].contact_index == rows[first].contact_index) end++;
        return end;
    };

    solver.bodies = temp_allocator::allocate_span<SolverBody>(temp, bodies.pool.length);
    SolverBody *const table = solver.bodies.data;
    solver.buckets = temp_allocator::allocate_span<uint32_t>(temp, item_count);
    solver.order = temp_allocator::allocate_span<uint32_t>(temp, item_count);
    SolverSet &awake = bodies.sets.sets[solver_set::AWAKE];
    solver.states = awake.states.data;
    solver.sims = awake.sims.data;
    solver.rows = rows;
    solver.contacts = &contacts;
    solver.warm_start_ratio = warm_start_ratio;
    solver.contact_softness = contact_softness;
    solver.static_softness = static_softness;
    solver.inv_speculative_distance = speculative_distance > 0.0f ? 1.0f / speculative_distance : 0.0f;

    // the contacts that keep their colour are bucketed as they go; the rest, in order, take a colour after
    uint32_t bucket_counts[BUCKETS] = {};
    uint32_t uncoloured = 0;
    const auto bucket_items = [&](uint32_t first, uint32_t end, uint32_t colour, const SolverBody &body_a, const SolverBody &body_b) {
        const bool multiple_rows = end - first > 1;
        const StaticBody static_body = static_body_of(body_a, body_b);
        for (uint32_t item = first; item < end; item++) {
            const uint32_t points = rows[item].point_count;
            const uint32_t bucket = bucket_of(colour, points, static_body, multiple_rows);
            solver.buckets[item] = bucket;
            bucket_counts[bucket]++;
        }
    };
    // an uncoloured contact is remembered with where its rows start
    collections::Span<uint32_t> uncoloured_contacts = temp_allocator::allocate_span<uint32_t>(temp, 2 * item_count);
    const uint32_t body_count = bodies.pool.length;
    const bool dense = world.workers.length > 1 && world.settings.tasks.enqueue_task && world.settings.tasks.finish_task &&
                       body_count >= 512 && item_count >= body_count;
    if (dense) {
        BodyTableContext gather = {bodies, table};
        parallel_for(world, gather_bodies, body_count, 128, &gather);
    }
    const uint32_t cache_words = dense ? 0 : body_count / 32 + (body_count % 32 != 0);
    auto cached = temp_allocator::allocate_span<uint32_t>(temp, cache_words);
    for (uint32_t i = 0; i < cached.length; i++) cached[i] = 0;
    const auto body_for = [&](uint32_t index) -> const SolverBody & {
        if (dense) return table[index];
        const uint32_t bit = 1u << (index % 32);
        uint32_t &word = cached[index / 32];
        if ((word & bit) == 0) {
            table[index] = solver_body(bodies, index);
            word |= bit;
        }
        return table[index];
    };
    for (uint32_t first = 0, end; first < item_count; first = end) {
        end = group_end(first);
        const ContactRow &row = rows[first];
        TUMBLE_ASSERT(row.colour == contacts.contacts[row.contact_index].colour);
        const SolverBody &body_a = body_for(row.body_index_a);
        const SolverBody &body_b = body_for(row.body_index_b);
        const uint32_t kept = keep_colour(solver.body_colours.data, body_a, body_b, row.colour);
        if (kept == contacts::NO_COLOUR) {
            uncoloured_contacts[2 * uncoloured] = first;
            uncoloured_contacts[2 * uncoloured + 1] = end;
            uncoloured++;
        } else {
            bucket_items(first, end, kept, body_a, body_b);
        }
    }
    for (uint32_t i = 0; i < uncoloured; i++) {
        const ContactRow &row = rows[uncoloured_contacts[2 * i]];
        const SolverBody &body_a = table[row.body_index_a];
        const SolverBody &body_b = table[row.body_index_b];
        const uint32_t colour = assign_colour(solver.body_colours.data, body_a, body_b);
        contacts.contacts[row.contact_index].colour = colour == OVERFLOW_COLOUR ? contacts::NO_COLOUR : colour;
        bucket_items(uncoloured_contacts[2 * i], uncoloured_contacts[2 * i + 1], colour, body_a, body_b);
    }
    temp_allocator::free_span(temp, cached);
    temp_allocator::free_span(temp, uncoloured_contacts);

    uint32_t bucket_starts[BUCKETS];
    uint32_t num_batches = 0;
    uint32_t num_points = 0;
    uint32_t start = 0;
    for (uint32_t bucket = 0; bucket < BUCKETS; bucket++) {
        bucket_starts[bucket] = start;
        start += bucket_counts[bucket];
        if (bucket_is_merged(bucket)) continue;
        const uint32_t points_per_lane = bucket_points_per_lane(bucket);
        const uint32_t batches = bucket_group(bucket) == 0 ? bucket_counts[bucket] : (bucket_counts[bucket] + 3) / 4;
        num_batches += batches;
        num_points += batches * points_per_lane;
    }
    constexpr uint32_t RUN_SLOTS = 8;
    ManifoldRun runs[GRAPH_GROUP_COUNT][RUN_SLOTS];
    uint32_t occupied[GRAPH_GROUP_COUNT] = {};
    for (uint32_t item = 0; item < item_count; item++) {
        const uint32_t bucket = solver.buckets[item];
        if (!bucket_is_merged(bucket)) {
            solver.order[bucket_starts[bucket]++] = item;
            continue;
        }
        const uint32_t end = group_end(item);
        uint32_t next_position[manifold::MAX_CONTACT_POINTS + 1] = {};
        const ContactRow &head = rows[item];
        ManifoldLayout layout = {static_body_of(table[head.body_index_a], table[head.body_index_b]), {}};
        for (uint32_t row = item; row < end; row++) layout.point_counts[rows[row].point_count]++;
        uint32_t hash = (uint32_t)layout.side;
        for (uint32_t points = 1; points <= manifold::MAX_CONTACT_POINTS; points++) hash = 3 * hash + layout.point_counts[points];
        const uint32_t group = bucket_group(bucket);
        const uint32_t slot = hash % RUN_SLOTS;
        ManifoldRun &run = runs[group][slot];
        const uint32_t bit = 1u << slot;
        const bool new_run = (occupied[group] & bit) == 0 || run.lanes == 4 || run.layout != layout;
        occupied[group] |= bit;
        uint32_t running = 0;
        for (uint32_t points = 1; points <= manifold::MAX_CONTACT_POINTS; points++) {
            const uint32_t count = layout.point_counts[points];
            if (new_run) num_points += points * count;
            next_position[points] = running;
            running += count;
        }
        const uint32_t base = bucket_starts[bucket];
        bucket_starts[bucket] += end - item;
        for (uint32_t row = item; row < end; row++) {
            const uint32_t points = rows[row].point_count;
            const uint32_t position = base + next_position[points]++;
            solver.order[position] = row;
        }
        if (new_run) {
            run.layout = layout;
            run.lanes = 0;
            num_batches += end - item;
        } else {
            solver.buckets[run.last_row] = base;
        }
        run.last_row = solver.order[base];
        run.lanes++;
        solver.buckets[run.last_row] = base;
        solver.buckets[solver.order[base + 1]] = end - item;
        item = end - 1;
    }

    solver.batches = temp_allocator::allocate_span<ContactBatch>(temp, num_batches);
    solver.points = temp_allocator::allocate_span<ContactPointBlock>(temp, num_points);

    const uint32_t padding_slot = awake.sims.length + 1;
    uint32_t batch_index = 0;
    uint32_t point_index = 0;
    uint32_t next = 0;
    for (uint32_t bucket = 0; bucket < BUCKETS; bucket++) {
        if (bucket % BUCKETS_PER_GROUP == 0) solver.group_batch_start[bucket_group(bucket)] = batch_index;
        const uint32_t end = next + bucket_counts[bucket];
        const uint32_t width = bucket_group(bucket) == 0 ? 1 : 4;
        while (next < end) {
            const bool merged = bucket_is_merged(bucket);
            uint32_t count = end - next < width ? end - next : width;
            uint32_t lane_starts[4] = {next, next + 1, next + 2, next + 3};
            uint32_t siblings = 1;
            uint32_t advance = count;
            if (merged) {
                siblings = solver.buckets[solver.order[next + 1]];
                advance = siblings;
                if (solver.buckets[solver.order[next]] == ~0u) {
                    next += advance;
                    continue;
                }
                count = 0;
                uint32_t position = next;
                for (;;) {
                    lane_starts[count++] = position;
                    uint32_t &link = solver.buckets[solver.order[position]];
                    const uint32_t following = link;
                    link = ~0u;
                    if (following == position) break;
                    position = following;
                }
            }
            const ContactRow &head = rows[solver.order[next]];
            const StaticBody side = merged ? static_body_of(table[head.body_index_a], table[head.body_index_b]) : bucket_static_body(bucket);
            for (uint32_t sibling = 0; sibling < siblings; sibling++) {
                ContactBatch &batch = solver.batches[batch_index++];
                const uint32_t first = solver.order[next + sibling];
                batch.static_body = side;
                batch.first_point = point_index;
                batch.num_points = rows[first].point_count;
                point_index += batch.num_points;
                for (uint32_t lane = 0; lane < count; lane++) {
                    const uint32_t item = solver.order[lane_starts[lane] + sibling];
                    batch.row_index[lane] = item;
                    batch.contact_index[lane] = rows[item].contact_index;
                }
                for (uint32_t lane = count; lane < 4; lane++) {
                    batch.contact_index[lane] = ~0u;
                    batch.state_a[lane] = padding_slot;
                    batch.state_b[lane] = padding_slot;
                    batch.manifold_index[lane] = 0;
                }
            }
            next += advance;
        }
    }
    solver.group_batch_start[GRAPH_GROUP_COUNT] = batch_index;
}

void fill_batches(ContactSolver &solver, uint32_t first, uint32_t end) {
    static const ContactConstraint empty_constraint = {};
    static const SolverBody still_body = {};
    const ContactRow *rows = solver.rows;
    const SolverBody *table = solver.bodies.data;
    for (uint32_t b = first; b < end; b++) {
        if (b + 2 < end) {
            const ContactBatch &ahead = solver.batches[b + 2];
            for (uint32_t lane = 0; lane < 4; lane++) {
                if (ahead.contact_index[lane] == ~0u) continue;
                const char *manifold = (const char *)&contact_constraints::row_manifold(*solver.contacts, rows[ahead.row_index[lane]]);
                __builtin_prefetch(manifold);
                __builtin_prefetch(manifold + 64);
                __builtin_prefetch(manifold + 128);
                __builtin_prefetch(manifold + 192);
            }
        }
        ContactBatch &batch = solver.batches[b];
        LaneInput inputs[4];
        ContactConstraint lane_constraints[4];
        batch.translation_locked_lanes = 0;
        batch.write_lanes = 0;
        uint32_t valid_lanes = 0;
        for (uint32_t lane = 0; lane < 4; lane++) {
            if (batch.contact_index[lane] == ~0u) {
                inputs[lane] = {&empty_constraint, &still_body, &still_body};
                continue;
            }
            valid_lanes |= 1u << lane;
            const ContactRow &row = rows[batch.row_index[lane]];
            const SolverBody &body_a = table[row.body_index_a];
            const SolverBody &body_b = table[row.body_index_b];
            batch.state_a[lane] = body_a.slot;
            batch.state_b[lane] = body_b.slot;
            batch.manifold_index[lane] = row.manifold_index;
            const bool writes_a = body_a.motion_type == MotionType::DYNAMIC && body_a.slot < solver.body_colours.length;
            const bool writes_b = body_b.motion_type == MotionType::DYNAMIC && body_b.slot < solver.body_colours.length;
            if (writes_a) batch.write_lanes |= 1u << lane;
            if (writes_b) batch.write_lanes |= 16u << lane;
            if (writes_a && body_a.translation_locked) batch.translation_locked_lanes |= 1u << lane;
            if (writes_b && body_b.translation_locked) batch.translation_locked_lanes |= 16u << lane;
            make_constraint(lane_constraints[lane], contact_constraints::row_manifold(*solver.contacts, row), row);
            inputs[lane] = {&lane_constraints[lane], &body_a, &body_b};
        }
        fill_batch(batch, &solver.points[batch.first_point], inputs, solver.states, valid_lanes, solver.warm_start_ratio, solver.contact_softness,
                   solver.static_softness, solver.inv_speculative_distance);
    }
}

[[gnu::noinline]] void warm_start(ContactSolver &solver, uint32_t first, uint32_t end) {
    const V128 zero = v4f::zero();
    for_each_batch(solver, first, end, [&]<StaticBody STATIC>(const ContactBatch &batch) {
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

[[gnu::noinline]] void push(ContactSolver &solver, uint32_t first, uint32_t end, float inv_substep_time, float contact_speed) {
    const V128 zero = v4f::zero();
    const V128 one = v4f::splat(1.0f);
    const V128 inv_h = v4f::splat(inv_substep_time);
    const V128 min_bias = v4f::splat(-contact_speed);
    for_each_batch(solver, first, end, [&]<StaticBody STATIC>(const ContactBatch &batch) {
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

[[gnu::noinline]] void relax(ContactSolver &solver, uint32_t first, uint32_t end, float inv_substep_time) {
    const V128 zero = v4f::zero();
    const V128 one = v4f::splat(1.0f);
    const V128 epsilon = v4f::splat(scalar::FLOAT_EPSILON);
    const V128 inv_h = v4f::splat(inv_substep_time);
    for_each_batch(solver, first, end, [&]<StaticBody STATIC>(ContactBatch &batch) {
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

[[gnu::noinline]] void apply_restitution(ContactSolver &solver, uint32_t first, uint32_t end, float inv_substep_time, float threshold) {
    const V128 zero = v4f::zero();
    const V128 inv_h = v4f::splat(inv_substep_time);
    const V128 negative_threshold = v4f::splat(-threshold);
    for_each_batch(solver, first, end, [&]<StaticBody STATIC>(const ContactBatch &batch) {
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

[[gnu::noinline]] void store_impulses(const ContactSolver &solver, const ContactConstraints &contact_constraints, Contacts &contacts, uint32_t first, uint32_t end) {
    const ContactRow *rows = contact_constraints.rows.data;
    for (uint32_t i = first; i < end; i++) {
        if (i + 2 < end) {
            const ContactBatch &ahead = solver.batches[i + 2];
            for (uint32_t lane = 0; lane < 4; lane++) {
                if (ahead.contact_index[lane] != ~0u) __builtin_prefetch(&contact_constraints::row_manifold(contacts, rows[ahead.row_index[lane]]));
            }
        }
        const ContactBatch &batch = solver.batches[i];
        for (uint32_t lane = 0; lane < 4; lane++) {
            if (batch.contact_index[lane] == ~0u) continue;
            Manifold &manifold = contact_constraints::row_manifold(contacts, rows[batch.row_index[lane]]);
            for (uint32_t p = 0; p < manifold.point_count; p++) {
                manifold.points[p].normal_impulse = take(solver.points[batch.first_point + p].normal_impulse, lane);
            }
            manifold.friction_impulse_1 = take(batch.friction_impulse_1, lane);
            manifold.friction_impulse_2 = take(batch.friction_impulse_2, lane);
            manifold.twist_impulse = take(batch.twist_impulse, lane);
        }
    }
}

void release(ContactSolver &solver, TempAllocator &temp) {
    temp_allocator::free_span(temp, solver.points);
    temp_allocator::free_span(temp, solver.batches);
    temp_allocator::free_span(temp, solver.order);
    temp_allocator::free_span(temp, solver.buckets);
    temp_allocator::free_span(temp, solver.bodies);
    temp_allocator::free_span(temp, solver.body_colours);
    solver = {};
}

}  // namespace contact_solver

TUMBLE_NAMESPACE_END
