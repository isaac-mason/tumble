#include "tumble/physics/constraints/contact_solver.h"

#include "tumble/math/scalar.h"
#include "tumble/math/simd.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/collision/convex_manifold.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/world.h"
#include "tumble/util/bits.h"

TUMBLE_NAMESPACE_BEGIN

namespace contact_solver {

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


template <typename T>
inline V128 gather_scalar(const T *const values[4], float T::*field) {
    return v4f::make(values[0]->*field, values[1]->*field, values[2]->*field, values[3]->*field);
}

template <typename T>
inline W3 gather_vector(const T *const values[4], Float3 T::*field) {
    return gather3(vec3f::load(values[0]->*field), vec3f::load(values[1]->*field), vec3f::load(values[2]->*field), vec3f::load(values[3]->*field));
}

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

inline const SolverBody *fill_body_lane(uint32_t &state, ContactBatch &batch, const ContactSolver &solver, uint32_t index, uint32_t bit) {
    const uint32_t slot = solver.awake_indices[index];
    state = slot != sleep::INACTIVE_BODY_INDEX ? slot : solver.awake_count + 1;
    const SolverBody &body = solver.bodies[state];
    if (body.motion_type == MotionType::DYNAMIC) {
        batch.write_lanes |= bit;
        if (body.translation_locked) batch.translation_locked_lanes |= bit;
    }
    return &body;
}

template <StaticBody STATIC>
inline V128 inverse_mass_sum(const ContactBatch &batch) {
    if constexpr (STATIC == StaticBody::A) {
        return batch.inv_mass_b;
    } else if constexpr (STATIC == StaticBody::B) {
        return batch.inv_mass_a;
    } else {
        return v4f::add(batch.inv_mass_a, batch.inv_mass_b);
    }
}

template <StaticBody STATIC>
inline W3 relative_velocity(const BodyLanes &a, const BodyLanes &b, const W3 &anchor_a, const W3 &anchor_b) {
    const W3 va = STATIC == StaticBody::A ? still_body().linear : add(a.linear, cross(a.angular, anchor_a));
    const W3 vb = STATIC == StaticBody::B ? still_body().linear : add(b.linear, cross(b.angular, anchor_b));
    return sub(vb, va);
}

struct TangentMass {
    V128 k_11, k_12, k_22;
};

inline TangentMass tangent_mass(const WSym &inertia, const W3 &centre, const W3 &tangent_1, const W3 &tangent_2) {
    const W3 u = cross(centre, tangent_1);
    const W3 v = cross(centre, tangent_2);
    const W3 iv = multiply(inertia, v);
    return {dot(u, multiply(inertia, u)), dot(u, iv), dot(v, iv)};
}

template <StaticBody STATIC>
void fill_batch(ContactBatch &batch, ContactPointBlock *points, const ContactSolver &solver) {
    static const ContactRow empty_row = {};
    static const Manifold empty_manifold = {};
    static const SolverBody still_body = {};
    const ContactRow *rows[4];
    const Manifold *manifolds[4];
    const SolverBody *body_a[4];
    const SolverBody *body_b[4];
    Vec3f tangents[4];
    float valid[4];
    float counts[4] = {};
    batch.num_points = 0;
    float rest_offsets[4] = {};
    batch.translation_locked_lanes = 0;
    batch.write_lanes = 0;
    for (uint32_t lane = 0; lane < batch.lane_count; lane++) {
        const ContactRow &row = solver.rows[batch.row_index[lane]];
        const Manifold &manifold = contact_constraints::row_manifold(*solver.contacts, row);
        if constexpr (STATIC != StaticBody::A) body_a[lane] = fill_body_lane(batch.state_a[lane], batch, solver, row.body_index_a, 1u << lane);
        if constexpr (STATIC != StaticBody::B) body_b[lane] = fill_body_lane(batch.state_b[lane], batch, solver, row.body_index_b, 16u << lane);
        counts[lane] = (float)row.point_count;
        if (row.point_count > batch.num_points) batch.num_points = row.point_count;
        rows[lane] = &row;
        manifolds[lane] = &manifold;
        rest_offsets[lane] = manifold.mesh ? convex_manifold::LINEAR_SLOP : 0.0f;
        tangents[lane] = vec3f::normalized_perpendicular(vec3f::load(manifold.normal));
        valid[lane] = __builtin_bit_cast(float, ~0u);
    }
    for (uint32_t lane = batch.lane_count; lane < 4; lane++) {
        rows[lane] = &empty_row;
        manifolds[lane] = &empty_manifold;
        body_a[lane] = body_b[lane] = &still_body;
        tangents[lane] = vec3f::zero();
        valid[lane] = 0.0f;
        batch.state_a[lane] = batch.state_b[lane] = solver.awake_count + 1;
    }

    const V128 zero = v4f::zero();
    const V128 mask = lanes(valid);
    const V128 point_counts = lanes(counts);
    const V128 rest_offset = lanes(rest_offsets);
    const V128 warm = v4f::splat(solver.warm_start_ratio);
    WSym ii_a = {}, ii_b = {};
    if constexpr (STATIC != StaticBody::A) {
        ii_a = inverse_inertia_lanes(body_a, gather_scalar(rows, &ContactRow::inv_inertia_scale_a));
        batch.inv_mass_a = gather_scalar(rows, &ContactRow::inv_mass_a);
        store_sym(batch.inv_inertia_a, ii_a, mask);
    }
    if constexpr (STATIC != StaticBody::B) {
        ii_b = inverse_inertia_lanes(body_b, gather_scalar(rows, &ContactRow::inv_inertia_scale_b));
        batch.inv_mass_b = gather_scalar(rows, &ContactRow::inv_mass_b);
        store_sym(batch.inv_inertia_b, ii_b, mask);
    }
    const W3 normal = gather_vector(manifolds, &Manifold::normal);
    const W3 tangent_1 = gather3(tangents[0], tangents[1], tangents[2], tangents[3]);
    const W3 tangent_2 = cross(normal, tangent_1);
    const W3 still = {zero, zero, zero};

    store3(batch.normal, normal, mask);
    store3(batch.tangent_1, tangent_1, mask);
    store3(batch.tangent_2, tangent_2, mask);
    batch.friction = gather_scalar(rows, &ContactRow::friction);
    batch.restitution = gather_scalar(rows, &ContactRow::restitution);
    const V128 inv_mass_sum = inverse_mass_sum<STATIC>(batch);
    const float inv_speculative_distance = solver.inv_speculative_distance;
    const V128 inv_tau = v4f::splat(inv_speculative_distance);
    const V128 two = v4f::splat(2.0f);
    const V128 one = v4f::splat(1.0f);
    const V128 min_weight = v4f::splat(MIN_FRICTION_WEIGHT);
    W3 centre_a = still;
    W3 centre_b = still;
    V128 total_weight = zero;
    for (uint32_t i = 0; i < batch.num_points; i++) {
        ContactPointBlock &block = points[i];
        const ContactPoint *p[4];
        for (uint32_t lane = 0; lane < 4; lane++) {
            p[lane] = i < rows[lane]->point_count ? &manifolds[lane]->points[i] : &empty_manifold.points[0];
        }
        const V128 point_mask = v4f::gt(point_counts, v4f::splat((float)i));
        const W3 anchor_a = gather_vector(p, &ContactPoint::anchor_a);
        const W3 anchor_b = gather_vector(p, &ContactPoint::anchor_b);
        const V128 separation = v4f::sub(gather_scalar(p, &ContactPoint::separation), rest_offset);
        const V128 lambda = gather_scalar(p, &ContactPoint::normal_impulse);

        V128 normal_k = inv_mass_sum;
        if constexpr (STATIC != StaticBody::A) {
            const W3 u = cross(anchor_a, normal);
            normal_k = v4f::add(normal_k, dot(u, multiply(ii_a, u)));
        }
        if constexpr (STATIC != StaticBody::B) {
            const W3 u = cross(anchor_b, normal);
            normal_k = v4f::add(normal_k, dot(u, multiply(ii_b, u)));
        }
        store3(block.anchor_a, anchor_a, mask);
        store3(block.anchor_b, anchor_b, mask);
        block.normal_mass = v4f::bit_and(inverse_or_zero(normal_k), point_mask);
        block.normal_impulse = v4f::bit_and(v4f::mul(lambda, warm), mask);
        block.total_normal_impulse = zero;
        block.base_separation = v4f::bit_and(v4f::sub(separation, dot(sub(anchor_b, anchor_a), normal)), mask);

        // At zero range use the positive-distance limit: touching points retain full weight.
        const V128 raw_weight = inv_speculative_distance == 0.0f ? v4f::select(min_weight, one, v4f::gt(separation, zero))
            : v4f::fmin(v4f::fmax(v4f::sub(two, v4f::mul(separation, inv_tau)), min_weight), one);
        const V128 weight = v4f::bit_and(raw_weight, point_mask);
        centre_a = add(scale(anchor_a, weight), centre_a);
        centre_b = add(scale(anchor_b, weight), centre_b);
        total_weight = v4f::add(total_weight, weight);
    }
    const V128 inv_total_weight = v4f::div(one, v4f::select(total_weight, one, mask));
    centre_a = scale(centre_a, inv_total_weight);
    centre_b = scale(centre_b, inv_total_weight);
    store3(batch.centre_a, centre_a, mask);
    store3(batch.centre_b, centre_b, mask);
    for (uint32_t i = 0; i < batch.num_points; i++) {
        const W3 delta = sub(load3(points[i].anchor_a), centre_a);
        const W3 radial = sub(delta, scale(normal, dot(delta, normal)));
        points[i].lever_arm = v4f::bit_and(v4f::sqrt(dot(radial, radial)), v4f::gt(point_counts, v4f::splat((float)i)));
    }

    const TangentMass ka = STATIC == StaticBody::A ? TangentMass{} : tangent_mass(ii_a, centre_a, tangent_1, tangent_2);
    const TangentMass kb = STATIC == StaticBody::B ? TangentMass{} : tangent_mass(ii_b, centre_b, tangent_1, tangent_2);
    const V128 k_11 = v4f::add(v4f::add(inv_mass_sum, ka.k_11), kb.k_11);
    const V128 k_12 = v4f::add(ka.k_12, kb.k_12);
    const V128 k_22 = v4f::add(v4f::add(inv_mass_sum, ka.k_22), kb.k_22);
    const V128 determinant = v4f::sub(v4f::mul(k_11, k_22), v4f::mul(k_12, k_12));
    const V128 inv_determinant = v4f::select(zero, v4f::div(one, determinant), v4f::eq(determinant, zero));
    batch.inverse_tangent_mass_11 = v4f::bit_and(v4f::mul(inv_determinant, k_22), mask);
    batch.inverse_tangent_mass_12 = v4f::bit_and(v4f::mul(v4f::neg(inv_determinant), k_12), mask);
    batch.inverse_tangent_mass_22 = v4f::bit_and(v4f::mul(inv_determinant, k_11), mask);

    const W3 surface_angular = gather_vector(rows, &ContactRow::relative_angular_surface_velocity);
    const W3 surface_velocity = add(gather_vector(rows, &ContactRow::relative_linear_surface_velocity), cross(surface_angular, centre_a));
    batch.tangent_velocity_1 = v4f::neg(dot(tangent_1, surface_velocity));
    batch.tangent_velocity_2 = v4f::neg(dot(tangent_2, surface_velocity));
    batch.friction_impulse_1 = v4f::mul(gather_scalar(manifolds, &Manifold::friction_impulse_1), warm);
    batch.friction_impulse_2 = v4f::mul(gather_scalar(manifolds, &Manifold::friction_impulse_2), warm);

    const WSym inertia = STATIC == StaticBody::A ? ii_b : STATIC == StaticBody::B ? ii_a : add(ii_a, ii_b);
    const V128 twist_k = dot(normal, multiply(inertia, normal));
    batch.twist_mass = batch.num_points > 1 ? v4f::bit_and(inverse_or_zero(twist_k), v4f::gt(point_counts, one)) : zero;
    batch.twist_velocity = batch.num_points > 1 ? v4f::neg(dot(surface_angular, normal)) : zero;
    batch.twist_impulse = v4f::mul(gather_scalar(manifolds, &Manifold::twist_impulse), warm);

    if (!v4f::any_true(v4f::gt(batch.restitution, zero))) return;
    BodyLanes a, b;
    gather_bodies<STATIC>(solver.states, batch, a, b);
    for (uint32_t i = 0; i < batch.num_points; i++) {
        const W3 velocity = relative_velocity<STATIC>(a, b, load3(points[i].anchor_a), load3(points[i].anchor_b));
        points[i].initial_normal_velocity = v4f::bit_and(dot(velocity, normal), mask);
    }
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
            case StaticBody::A: solve.template operator()<StaticBody::A>(batch, i); break;
            case StaticBody::B: solve.template operator()<StaticBody::B>(batch, i); break;
            default: solve.template operator()<StaticBody::NONE>(batch, i); break;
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

static uint32_t order_multiple(uint32_t *order, uint32_t *starts, uint32_t max_rows, const Contacts &contacts,
                               const collections::Array<uint32_t> &ids) {
    for (uint32_t i = 0; i <= max_rows; i++) starts[i] = 0;
    for (uint32_t i = 0; i < ids.length; i++) starts[contacts.row_ranges[ids[i]].count]++;
    uint32_t offset = 0;
    for (uint32_t i = max_rows; i > 0; i--) {
        const uint32_t n = starts[i];
        starts[i] = offset;
        offset += n;
    }
    for (uint32_t i = 0; i < ids.length; i++) order[starts[contacts.row_ranges[ids[i]].count]++] = ids[i];
    uint32_t batch_count = 0;
    for (uint32_t i = 0; i < ids.length; i += 4) batch_count += contacts.row_ranges[order[i]].count;
    return batch_count;
}

[[gnu::noinline]] void prepare(ContactSolver &solver, World &world, float warm_start_ratio, Softness contact_softness, Softness static_softness,
             float speculative_distance) {
    TempAllocator &temp = world.temp_allocator;
    ContactConstraints &contact_constraints = world.contact_constraints;
    Contacts &contacts = world.contacts;
    Bodies &bodies = world.bodies;
    ContactRow *rows = contact_constraints.rows.data;

    solver.awake_count = bodies::awake_count(bodies);
    solver.awake_indices = bodies.awake_indices.data;
    solver.bodies = temp_allocator::allocate_span<SolverBody>(temp, solver.awake_count + 2);
    solver.bodies[solver.awake_count] = {};
    solver.bodies[solver.awake_count + 1] = {};
    solver.bodies[solver.awake_count + 1].motion_type = MotionType::KINEMATIC;
    SolverSet &awake = bodies.sets.sets[solver_set::AWAKE];
    solver.states = awake.states.data;
    solver.sims = awake.sims.data;
    solver.rows = rows;
    solver.contacts = &contacts;
    solver.warm_start_ratio = warm_start_ratio;
    solver.contact_softness = contact_softness;
    solver.static_softness = static_softness;
    solver.inv_speculative_distance = speculative_distance > 0.0f ? 1.0f / speculative_distance : 0.0f;

    const ConstraintGraph &graph = world.islands.graph;
    constexpr uint32_t SINGLE_MASK = (1u << constraint_graph::SINGLE_LISTS) - 1;
    uint32_t batch_count = 0;
    uint32_t span_count = 0;
    uint32_t max_rows = 0;
    uint32_t multiple_count = 0;
    for (uint32_t group = 0; group < GRAPH_GROUP_COUNT; group++) {
        const auto &colour = graph.group(group);
        if (!colour.occupied) continue;
        for (uint32_t mask = (colour.occupied >> 1) & SINGLE_MASK; mask; mask &= mask - 1) {
            const auto &ids = colour.singles[bits::count_trailing_zeros(mask)];
            batch_count += (ids.length + 3) / 4;
            span_count++;
        }
        for (uint32_t i = 0; i < colour.contacts.length; i++) batch_count += contacts.row_ranges[colour.contacts[i]].count;
        bool multiple = colour.contacts.length != 0;
        for (const auto &ids : colour.multiple) {
            multiple |= ids.length != 0;
            multiple_count += ids.length;
            for (uint32_t i = 0; i < ids.length; i++) {
                const auto &range = contacts.row_ranges[ids[i]];
                if (range.count > max_rows) max_rows = range.count;
            }
        }
        span_count += multiple;
    }
    solver.spans = temp_allocator::allocate_span<PrepareSpan>(temp, span_count);
    solver.lane_order = temp_allocator::allocate_span<uint32_t>(temp, multiple_count);
    if (multiple_count) {
        auto *starts = temp_allocator::allocate<uint32_t>(temp, max_rows + 1);
        uint32_t *order = solver.lane_order.data;
        for (uint32_t group = 0; group < GRAPH_GROUP_COUNT; group++) {
            const auto &colour = graph.group(group);
            for (const auto &ids : colour.multiple) {
                if (!ids.length) continue;
                batch_count += order_multiple(order, starts, max_rows, contacts, ids);
                order += ids.length;
            }
        }
        temp_allocator::free(temp, starts, max_rows + 1);
    }
    solver.batches = temp_allocator::allocate_span<ContactBatch>(temp, batch_count);
    const uint32_t *order = solver.lane_order.data;
    uint32_t count = 0;
    uint32_t points = 0;
    span_count = 0;
    for (uint32_t group = 0; group < GRAPH_GROUP_COUNT; group++) {
        solver.group_batch_start[group] = count;
        const auto &colour = graph.group(group);
        if (!colour.occupied) {
            solver.group_single_end[group] = count;
            continue;
        }
        for (uint32_t mask = (colour.occupied >> 1) & SINGLE_MASK; mask; mask &= mask - 1) {
            const uint32_t list = bits::count_trailing_zeros(mask);
            const auto &ids = colour.singles[list];
            const uint32_t first = count;
            const uint32_t stride = list / constraint_graph::SIDE_COUNT + 1;
            count += (ids.length + 3) / 4;
            solver.spans[span_count++] = {ids.data, first, ids.length, count, points, stride};
            points += (count - first) * stride;
        }
        solver.group_single_end[group] = count;
        const auto bundle = [&](const uint32_t *ids, uint32_t lanes) {
            const uint32_t end = count + contacts.row_ranges[ids[0]].count;
            for (uint32_t row = 0; count < end; row++, count++) {
                ContactBatch &batch = solver.batches[count];
                batch.bundle_end = end;
                batch.lane_count = 0;
                for (uint32_t lane = 0; lane < lanes; lane++) {
                    const auto &range = contacts.row_ranges[ids[lane]];
                    if (row >= range.count) break;
                    batch.row_index[batch.lane_count++] = range.first + row;
                }
            }
        };
        for (uint32_t i = 0; i < colour.contacts.length; i++) bundle(&colour.contacts[i], 1);
        for (const auto &ids : colour.multiple) {
            if (!ids.length) continue;
            for (uint32_t i = 0; i < ids.length; i += 4) bundle(order + i, ids.length - i < 4 ? ids.length - i : 4);
            order += ids.length;
        }
        const uint32_t first = solver.group_single_end[group];
        if (count > first) {
            solver.spans[span_count++] = {nullptr, first, 0, count, points, manifold::MAX_CONTACT_POINTS};
            points += (count - first) * manifold::MAX_CONTACT_POINTS;
        }
    }
    solver.group_batch_start[GRAPH_GROUP_COUNT] = count;
    TUMBLE_ASSERT(count == batch_count);
    solver.points = temp_allocator::allocate_span<ContactPointBlock>(temp, points);
}

void fill_batches(ContactSolver &solver, uint32_t first, uint32_t end) {
    const ContactRow *rows = solver.rows;
    for (uint32_t s = 0, i = first; i < end; s++) {
        const PrepareSpan &span = solver.spans[s];
        for (; i < end && i < span.end; i++) {
            ContactBatch &batch = solver.batches[i];
            if (span.ids) {
                const uint32_t start = 4 * (i - span.first);
                batch.lane_count = span.count - start < 4 ? span.count - start : 4;
                batch.bundle_end = i + 1;
                for (uint32_t lane = 0; lane < batch.lane_count; lane++) {
                    const auto &range = solver.contacts->row_ranges[span.ids[start + lane]];
                    TUMBLE_ASSERT(range.count == 1 && range.points == span.points);
                    batch.row_index[lane] = range.first;
                }
            }
            batch.static_body = rows[batch.row_index[0]].static_body;
            batch.first_point = span.first_point + (i - span.first) * span.points;
        }
    }
    for_each_batch(solver, first, end, [&]<StaticBody STATIC>(ContactBatch &batch, uint32_t b) {
        if (b + 2 < end) {
            const ContactBatch &ahead = solver.batches[b + 2];
            for (uint32_t lane = 0; lane < ahead.lane_count; lane++) {
                const char *manifold = (const char *)&contact_constraints::row_manifold(*solver.contacts, rows[ahead.row_index[lane]]);
                __builtin_prefetch(manifold);
                __builtin_prefetch(manifold + 64);
                __builtin_prefetch(manifold + 128);
                __builtin_prefetch(manifold + 192);
            }
        }
        fill_batch<STATIC>(batch, &solver.points[batch.first_point], solver);
    });
}

[[gnu::noinline]] void warm_start(ContactSolver &solver, uint32_t first, uint32_t end) {
    const V128 zero = v4f::zero();
    for_each_batch(solver, first, end, [&]<StaticBody STATIC>(const ContactBatch &batch, uint32_t) {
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
        if constexpr (STATIC != StaticBody::A) {
            a.angular = sub(a.angular, multiply(load_sym(batch.inv_inertia_a), angular_a));
            a.linear = multiply_sub(a.linear, batch.inv_mass_a, linear);
        }
        if constexpr (STATIC != StaticBody::B) {
            b.angular = add(b.angular, multiply(load_sym(batch.inv_inertia_b), angular_b));
            b.linear = multiply_add(b.linear, batch.inv_mass_b, linear);
        }
        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

[[gnu::noinline]] void push(ContactSolver &solver, uint32_t first, uint32_t end, float inv_substep_time, float contact_speed) {
    const V128 zero = v4f::zero();
    const V128 one = v4f::splat(1.0f);
    const V128 inv_h = v4f::splat(inv_substep_time);
    const V128 min_bias = v4f::splat(-contact_speed);
    for_each_batch(solver, first, end, [&]<StaticBody STATIC>(const ContactBatch &batch, uint32_t) {
        BodyLanes a, b;
        gather_bodies<STATIC>(solver.states, batch, a, b);
        const BatchMotion motion = gather_motion<STATIC>(batch, solver.states);
        const Softness softness = STATIC == StaticBody::NONE ? solver.contact_softness : solver.static_softness;
        const V128 soft_mass_scale = v4f::splat(softness.mass_scale);
        const V128 soft_impulse_scale = v4f::splat(softness.impulse_scale);
        const V128 soft_bias_rate = v4f::splat(softness.mass_scale * softness.bias_rate);
        const V128 inv_mass = inverse_mass_sum<STATIC>(batch);
        const WSym inv_inertia_a = STATIC == StaticBody::A ? WSym{} : load_sym(batch.inv_inertia_a);
        const WSym inv_inertia_b = STATIC == StaticBody::B ? WSym{} : load_sym(batch.inv_inertia_b);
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
            const V128 mass_scale = v4f::select(one, soft_mass_scale, separated);
            const V128 impulse_scale = v4f::select(zero, soft_impulse_scale, separated);

            const W3 u_a = cross(anchor_a, normal);
            const W3 u_b = cross(anchor_b, normal);
            const V128 spin_a = STATIC == StaticBody::A ? zero : dot(u_a, a.angular);
            const V128 spin_b = STATIC == StaticBody::B ? zero : dot(u_b, b.angular);
            const V128 vn = v4f::add(linear_normal_velocity, v4f::sub(spin_b, spin_a));
            const V128 negative_impulse =
                v4f::add(v4f::mul(point.normal_mass, v4f::add(v4f::mul(mass_scale, vn), bias)), v4f::mul(impulse_scale, point.normal_impulse));
            const V128 impulse = v4f::max(v4f::neg(negative_impulse), v4f::neg(point.normal_impulse));
            point.normal_impulse = v4f::add(point.normal_impulse, impulse);
            point.total_normal_impulse = v4f::add(point.total_normal_impulse, point.normal_impulse);

            linear_normal_velocity = v4f::add(linear_normal_velocity, v4f::mul(inv_mass, impulse));
            manifold_impulse = v4f::add(manifold_impulse, impulse);
            if constexpr (STATIC != StaticBody::A) a.angular = multiply_sub(a.angular, impulse, multiply(inv_inertia_a, u_a));
            if constexpr (STATIC != StaticBody::B) b.angular = multiply_add(b.angular, impulse, multiply(inv_inertia_b, u_b));
        }
        const W3 linear = scale(normal, manifold_impulse);
        if constexpr (STATIC != StaticBody::A) a.linear = multiply_sub(a.linear, batch.inv_mass_a, linear);
        if constexpr (STATIC != StaticBody::B) b.linear = multiply_add(b.linear, batch.inv_mass_b, linear);
        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

[[gnu::noinline]] void relax(ContactSolver &solver, uint32_t first, uint32_t end, float inv_substep_time) {
    const V128 zero = v4f::zero();
    const V128 one = v4f::splat(1.0f);
    const V128 epsilon = v4f::splat(scalar::FLOAT_EPSILON);
    const V128 inv_h = v4f::splat(inv_substep_time);
    for_each_batch(solver, first, end, [&]<StaticBody STATIC>(ContactBatch &batch, uint32_t) {
        BodyLanes a, b;
        gather_bodies<STATIC>(solver.states, batch, a, b);
        const BatchMotion motion = gather_motion<STATIC>(batch, solver.states);
        const V128 inv_mass = inverse_mass_sum<STATIC>(batch);
        const WSym inv_inertia_a = STATIC == StaticBody::A ? WSym{} : load_sym(batch.inv_inertia_a);
        const WSym inv_inertia_b = STATIC == StaticBody::B ? WSym{} : load_sym(batch.inv_inertia_b);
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
            const V128 spin_a = STATIC == StaticBody::A ? zero : dot(u_a, a.angular);
            const V128 spin_b = STATIC == StaticBody::B ? zero : dot(u_b, b.angular);
            const V128 vn = v4f::add(linear_normal_velocity, v4f::sub(spin_b, spin_a));
            const V128 negative_impulse = v4f::mul(point.normal_mass, v4f::add(vn, bias));
            const V128 impulse = v4f::max(v4f::neg(negative_impulse), v4f::neg(point.normal_impulse));
            const V128 total = v4f::add(point.normal_impulse, impulse);
            point.normal_impulse = total;
            point.total_normal_impulse = v4f::add(point.total_normal_impulse, total);
            total_normal_impulse = v4f::add(total_normal_impulse, total);
            total_twist_limit = v4f::add(total_twist_limit, v4f::mul(point.lever_arm, total));

            linear_normal_velocity = v4f::add(linear_normal_velocity, v4f::mul(inv_mass, impulse));
            manifold_impulse = v4f::add(manifold_impulse, impulse);
            if constexpr (STATIC != StaticBody::A) a.angular = multiply_sub(a.angular, impulse, multiply(inv_inertia_a, u_a));
            if constexpr (STATIC != StaticBody::B) b.angular = multiply_add(b.angular, impulse, multiply(inv_inertia_b, u_b));
        }

        {
            const V128 twist_speed = v4f::sub(dot(normal, sub(b.angular, a.angular)), batch.twist_velocity);
            const V128 max_impulse = v4f::mul(batch.friction, total_twist_limit);
            const V128 old_impulse = batch.twist_impulse;
            const V128 delta = v4f::neg(v4f::mul(batch.twist_mass, twist_speed));
            const V128 lower = v4f::sub(v4f::neg(max_impulse), old_impulse);
            const V128 upper = v4f::sub(max_impulse, old_impulse);
            const V128 clamped = v4f::clamp(v4f::select(delta, upper, v4f::eq(delta, delta)), lower, upper);
            const V128 impulse = v4f::select(clamped, zero, v4f::eq(clamped, clamped));
            batch.twist_impulse = v4f::add(old_impulse, impulse);
            if constexpr (STATIC != StaticBody::A) a.angular = multiply_sub(a.angular, impulse, multiply(inv_inertia_a, normal));
            if constexpr (STATIC != StaticBody::B) b.angular = multiply_add(b.angular, impulse, multiply(inv_inertia_b, normal));
        }

        {
            const W3 centre_a = load3(batch.centre_a);
            const W3 centre_b = load3(batch.centre_b);
            const W3 angular_a = STATIC == StaticBody::A ? still_body().angular : cross(a.angular, centre_a);
            const W3 angular_b = STATIC == StaticBody::B ? still_body().angular : cross(b.angular, centre_b);
            const W3 angular_relative_velocity = sub(angular_b, angular_a);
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
            if constexpr (STATIC != StaticBody::A) a.angular = sub(a.angular, multiply(inv_inertia_a, cross(centre_a, linear)));
            if constexpr (STATIC != StaticBody::B) b.angular = add(b.angular, multiply(inv_inertia_b, cross(centre_b, linear)));
            linear = multiply_add(linear, manifold_impulse, normal);
            if constexpr (STATIC != StaticBody::A) a.linear = multiply_sub(a.linear, batch.inv_mass_a, linear);
            if constexpr (STATIC != StaticBody::B) b.linear = multiply_add(b.linear, batch.inv_mass_b, linear);
        }
        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

[[gnu::noinline]] void apply_restitution(ContactSolver &solver, uint32_t first, uint32_t end, float threshold) {
    const V128 zero = v4f::zero();
    const V128 negative_threshold = v4f::splat(-threshold);
    for_each_batch(solver, first, end, [&]<StaticBody STATIC>(const ContactBatch &batch, uint32_t) {
        const V128 bouncy = v4f::gt(batch.restitution, zero);
        if (!v4f::any_true(bouncy)) return;
        BodyLanes a, b;
        gather_bodies<STATIC>(solver.states, batch, a, b);
        const WSym inv_inertia_a = STATIC == StaticBody::A ? WSym{} : load_sym(batch.inv_inertia_a);
        const WSym inv_inertia_b = STATIC == StaticBody::B ? WSym{} : load_sym(batch.inv_inertia_b);
        const W3 normal = load3(batch.normal);
        for (uint32_t p = 0; p < batch.num_points; p++) {
            ContactPointBlock &point = solver.points[batch.first_point + p];
            const W3 anchor_a = load3(point.anchor_a);
            const W3 anchor_b = load3(point.anchor_b);
            const V128 initial_velocity = point.initial_normal_velocity;
            const V128 fast = v4f::le(initial_velocity, negative_threshold);
            const V128 hit = v4f::gt(point.total_normal_impulse, zero);
            const V128 normal_mass = v4f::bit_and(point.normal_mass, v4f::bit_and(bouncy, v4f::bit_and(fast, hit)));
            const V128 bias = v4f::mul(batch.restitution, initial_velocity);

            const V128 vn = dot(relative_velocity<STATIC>(a, b, anchor_a, anchor_b), normal);
            const V128 negative_impulse = v4f::mul(normal_mass, v4f::add(vn, bias));
            const V128 total = v4f::max(v4f::sub(point.normal_impulse, negative_impulse), zero);
            const V128 impulse = v4f::sub(total, point.normal_impulse);
            point.normal_impulse = total;
            point.total_normal_impulse = v4f::add(point.total_normal_impulse, impulse);

            const W3 linear = scale(normal, impulse);
            if constexpr (STATIC != StaticBody::A) {
                a.angular = sub(a.angular, multiply(inv_inertia_a, cross(anchor_a, linear)));
                a.linear = multiply_sub(a.linear, batch.inv_mass_a, linear);
            }
            if constexpr (STATIC != StaticBody::B) {
                b.angular = add(b.angular, multiply(inv_inertia_b, cross(anchor_b, linear)));
                b.linear = multiply_add(b.linear, batch.inv_mass_b, linear);
            }
        }
        scatter_bodies<STATIC>(solver, batch, a, b);
    });
}

[[gnu::noinline]] void store_impulses(const ContactSolver &solver, const ContactConstraints &contact_constraints, Contacts &contacts, uint32_t first, uint32_t end) {
    const ContactRow *rows = contact_constraints.rows.data;
    for (uint32_t i = first; i < end; i++) {
        if (i + 2 < end) {
            const ContactBatch &ahead = solver.batches[i + 2];
            for (uint32_t lane = 0; lane < ahead.lane_count; lane++) {
                __builtin_prefetch(&contact_constraints::row_manifold(contacts, rows[ahead.row_index[lane]]));
            }
        }
        const ContactBatch &batch = solver.batches[i];
        for (uint32_t lane = 0; lane < batch.lane_count; lane++) {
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
    temp_allocator::free_span(temp, solver.lane_order);
    temp_allocator::free_span(temp, solver.spans);
    temp_allocator::free_span(temp, solver.bodies);
    solver = {};
}

}  // namespace contact_solver

TUMBLE_NAMESPACE_END
