#include "tumble/physics/constraints/contact_solver.h"

#include <stddef.h>

#include "tumble/math/scalar.h"
#include "tumble/math/simd.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sleep.h"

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

inline W3 gather(float *const *pointers, uint32_t offset) {
    V128 x, y, z, w;
    transpose(v4f::load4(pointers[0] + offset), v4f::load4(pointers[1] + offset), v4f::load4(pointers[2] + offset),
              v4f::load4(pointers[3] + offset), x, y, z, w);
    return {x, y, z};
}

inline void scatter(float *const *pointers, uint32_t offset, const W3 &v) {
    V128 r0, r1, r2, r3;
    transpose(v.x, v.y, v.z, v.z, r0, r1, r2, r3);
    v4f::store4(pointers[0] + offset, r0);
    v4f::store4(pointers[1] + offset, r1);
    v4f::store4(pointers[2] + offset, r2);
    v4f::store4(pointers[3] + offset, r3);
}

struct BodyLanes {
    W3 linear;
    W3 angular;
};

inline void gather_bodies(const ContactBatch &batch, BodyLanes &a, BodyLanes &b) {
    a.linear = gather(batch.velocity_a, 0);
    a.angular = gather(batch.velocity_a, 4);
    b.linear = gather(batch.velocity_b, 0);
    b.angular = gather(batch.velocity_b, 4);
}

void lock_translation(float *velocity) {
    MotionProperties &motion_properties = *reinterpret_cast<MotionProperties *>(velocity);
    motion_properties.linear_velocity =
        motion_properties::apply_translation_dof_constraint(motion_properties.linear_velocity, motion_properties.allowed_degrees_of_freedom);
}

inline void scatter_bodies(const ContactBatch &batch, const BodyLanes &a, const BodyLanes &b) {
    scatter(batch.velocity_a, 0, a.linear);
    scatter(batch.velocity_a, 4, a.angular);
    scatter(batch.velocity_b, 0, b.linear);
    scatter(batch.velocity_b, 4, b.angular);
    if (batch.locked_lanes == 0) return;
    for (uint32_t lane = 0; lane < 4; lane++) {
        if (batch.locked_lanes & (1u << lane)) lock_translation(batch.velocity_a[lane]);
        if (batch.locked_lanes & (16u << lane)) lock_translation(batch.velocity_b[lane]);
    }
}

inline void gather_deltas(const SolverDelta *deltas, const uint32_t *slots, W3 &position, WQuat &rotation) {
    V128 x, y, z, w;
    transpose(deltas[slots[0]].position.v, deltas[slots[1]].position.v, deltas[slots[2]].position.v, deltas[slots[3]].position.v, x, y, z, w);
    position = {x, y, z};
    transpose(deltas[slots[0]].rotation.v, deltas[slots[1]].rotation.v, deltas[slots[2]].rotation.v, deltas[slots[3]].rotation.v, x, y, z, w);
    rotation = {{x, y, z}, w};
}

inline void apply_linear(BodyLanes &a, BodyLanes &b, const ContactBatch &batch, const W3 &impulse) {
    a.linear = sub(a.linear, scale(impulse, batch.inv_mass_a));
    b.linear = add(b.linear, scale(impulse, batch.inv_mass_b));
}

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

inline void put3(V128 *v, uint32_t lane, const Float3 &value) {
    put(v[0], lane, value.x);
    put(v[1], lane, value.y);
    put(v[2], lane, value.z);
}

void fill_lane(ContactBatch &batch, ContactPointBlock *points, uint32_t lane, ContactConstraints::Constraint &constraint,
               uint32_t constraint_index, Bodies &bodies, float warm_start_ratio, Softness contact_softness, Softness static_softness) {
    RigidBody &body_a = *bodies.pool[constraint.body_index_a];
    RigidBody &body_b = *bodies.pool[constraint.body_index_b];
    const uint32_t static_slot = bodies.active_body_count;
    const bool dynamic_a = body_a.motion_type == MotionType::DYNAMIC;
    const bool dynamic_b = body_b.motion_type == MotionType::DYNAMIC;
    const bool moving_a = body_a.motion_type != MotionType::STATIC;
    const bool moving_b = body_b.motion_type != MotionType::STATIC;

    batch.velocity_a[lane] = reinterpret_cast<float *>(&body_a.motion_properties.linear_velocity);
    batch.velocity_b[lane] = reinterpret_cast<float *>(&body_b.motion_properties.linear_velocity);
    batch.delta_a[lane] = body_a.active_index != sleep::INACTIVE_BODY_INDEX ? body_a.active_index : static_slot;
    batch.delta_b[lane] = body_b.active_index != sleep::INACTIVE_BODY_INDEX ? body_b.active_index : static_slot;
    batch.constraint_index[lane] = constraint_index;
    if (dynamic_a && (body_a.motion_properties.allowed_degrees_of_freedom & 0b111u) != 0b111u) batch.locked_lanes |= 1u << lane;
    if (dynamic_b && (body_b.motion_properties.allowed_degrees_of_freedom & 0b111u) != 0b111u) batch.locked_lanes |= 16u << lane;

    const Vec3f normal = vec3f::load(constraint.normal);
    put(batch.inv_mass_a, lane, constraint.inv_mass_a);
    put(batch.inv_mass_b, lane, constraint.inv_mass_b);
    put3(batch.normal, lane, normal);
    put3(batch.tangent_1, lane, constraint.tangent_1);
    put3(batch.tangent_2, lane, constraint.tangent_2);
    put(batch.friction, lane, constraint.friction);
    put(batch.restitution, lane, constraint.restitution);
    const Softness softness = constraint.inv_mass_a == 0.0f || constraint.inv_mass_b == 0.0f ? static_softness : contact_softness;
    put(batch.bias_rate, lane, softness.bias_rate);
    put(batch.mass_scale, lane, softness.mass_scale);
    put(batch.impulse_scale, lane, softness.impulse_scale);

    const Float3 zero = {0.0f, 0.0f, 0.0f};
    const ContactConstraintPart &friction_1 = constraint.friction_constraint_1;
    const ContactConstraintPart &friction_2 = constraint.friction_constraint_2;
    put3(batch.friction_1_r1_x_axis, lane, moving_a ? friction_1.r1_plus_u_x_axis : zero);
    put3(batch.friction_1_r2_x_axis, lane, moving_b ? friction_1.r2_x_axis : zero);
    put3(batch.friction_1_inv_i1, lane, dynamic_a ? friction_1.inv_i1_r1_plus_u_x_axis : zero);
    put3(batch.friction_1_inv_i2, lane, dynamic_b ? friction_1.inv_i2_r2_x_axis : zero);
    put(batch.friction_1_mass, lane, friction_1.effective_mass);
    put(batch.friction_1_impulse, lane, friction_1.total_lambda * warm_start_ratio);
    put(batch.friction_1_bias, lane, friction_1.bias);
    put3(batch.friction_2_r1_x_axis, lane, moving_a ? friction_2.r1_plus_u_x_axis : zero);
    put3(batch.friction_2_r2_x_axis, lane, moving_b ? friction_2.r2_x_axis : zero);
    put3(batch.friction_2_inv_i1, lane, dynamic_a ? friction_2.inv_i1_r1_plus_u_x_axis : zero);
    put3(batch.friction_2_inv_i2, lane, dynamic_b ? friction_2.inv_i2_r2_x_axis : zero);
    put(batch.friction_2_mass, lane, friction_2.effective_mass);
    put(batch.friction_2_impulse, lane, friction_2.total_lambda * warm_start_ratio);
    put(batch.friction_2_bias, lane, friction_2.bias);

    const AngularFrictionConstraintPart &twist = constraint.angular_friction_constraint;
    put3(batch.twist_inv_i1, lane, dynamic_a ? twist.inv_i1_axis : zero);
    put3(batch.twist_inv_i2, lane, dynamic_b ? twist.inv_i2_axis : zero);
    put(batch.twist_mass, lane, twist.effective_mass);
    put(batch.twist_impulse, lane, twist.total_lambda * warm_start_ratio);
    put(batch.twist_bias, lane, twist.bias);

    const Vec3f velocity_a = moving_a ? body_a.motion_properties.linear_velocity : vec3f::zero();
    const Vec3f velocity_b = moving_b ? body_b.motion_properties.linear_velocity : vec3f::zero();
    const Vec3f angular_a = moving_a ? body_a.motion_properties.angular_velocity : vec3f::zero();
    const Vec3f angular_b = moving_b ? body_b.motion_properties.angular_velocity : vec3f::zero();
    for (uint32_t i = 0; i < constraint.num_contact_points; i++) {
        const ContactConstraints::WorldContactPoint &point = constraint.contact_points[i];
        const ContactConstraintPart &part = point.normal_constraint;
        ContactPointBlock &block = points[i];
        const Vec3f anchor_a = vec3f::subtract(vec3f::load(point.position_a), body_a.center_of_mass_position);
        const Vec3f anchor_b = vec3f::subtract(vec3f::load(point.position_b), body_b.center_of_mass_position);
        const float separation = vec3f::dot(vec3f::subtract(vec3f::load(point.position_b), vec3f::load(point.position_a)), normal);
        const Vec3f relative_velocity = vec3f::subtract(vec3f::add(velocity_b, vec3f::cross(angular_b, anchor_b)),
                                                        vec3f::add(velocity_a, vec3f::cross(angular_a, anchor_a)));

        put3(block.r1_x_normal, lane, moving_a ? part.r1_plus_u_x_axis : zero);
        put3(block.r2_x_normal, lane, moving_b ? part.r2_x_axis : zero);
        put3(block.inv_i1, lane, dynamic_a ? part.inv_i1_r1_plus_u_x_axis : zero);
        put3(block.inv_i2, lane, dynamic_b ? part.inv_i2_r2_x_axis : zero);
        put3(block.anchor_a, lane, anchor_a);
        put3(block.anchor_b, lane, anchor_b);
        put(block.mass, lane, part.effective_mass);
        put(block.impulse, lane, part.total_lambda * warm_start_ratio);
        put(block.max_impulse, lane, 0.0f);
        put(block.adjusted_separation, lane, separation - vec3f::dot(vec3f::subtract(anchor_b, anchor_a), normal));
        put(block.relative_velocity, lane, vec3f::dot(relative_velocity, normal));
        put(block.friction_distance, lane, point.distance_to_friction_center);
    }
}

}  // namespace

void prepare(ContactSolver &solver, TempAllocator &temp, ContactConstraints &contact_constraints, Bodies &bodies,
             collections::Span<const uint32_t> constraint_indices, float warm_start_ratio, Softness contact_softness,
             Softness static_softness) {
    const uint32_t count = constraint_indices.length;
    constexpr uint32_t BUCKETS = (COLOUR_COUNT + 1) * 4;

    solver.body_colours = temp_allocator::allocate_span<uint32_t>(temp, bodies.active_body_count);
    solver.colours = temp_allocator::allocate_span<uint32_t>(temp, count);
    solver.order = temp_allocator::allocate_span<uint32_t>(temp, count);
    for (uint32_t i = 0; i < solver.body_colours.length; i++) solver.body_colours[i] = 0;
    for (uint32_t i = 0; i < 8; i++) solver.static_velocity[i] = 0.0f;

    constexpr uint32_t ALL_COLOURS = (1u << COLOUR_COUNT) - 1u;
    uint32_t bucket_counts[BUCKETS] = {};
    for (uint32_t k = 0; k < count; k++) {
        const ContactConstraints::Constraint &constraint = contact_constraints.pool[constraint_indices[k]];
        const RigidBody &body_a = *bodies.pool[constraint.body_index_a];
        const RigidBody &body_b = *bodies.pool[constraint.body_index_b];
        const bool dynamic_a = body_a.motion_type == MotionType::DYNAMIC;
        const bool dynamic_b = body_b.motion_type == MotionType::DYNAMIC;
        uint32_t colour = COLOUR_COUNT;
        const bool colourable = (!dynamic_a || body_a.active_index != sleep::INACTIVE_BODY_INDEX) &&
                                (!dynamic_b || body_b.active_index != sleep::INACTIVE_BODY_INDEX);
        if (colourable) {
            const uint32_t taken = (dynamic_a ? solver.body_colours[body_a.active_index] : 0u) | (dynamic_b ? solver.body_colours[body_b.active_index] : 0u);
            const uint32_t free = ~taken & ALL_COLOURS;
            if (free != 0) {
                colour = (uint32_t)__builtin_ctz(free);
                if (dynamic_a) solver.body_colours[body_a.active_index] |= 1u << colour;
                if (dynamic_b) solver.body_colours[body_b.active_index] |= 1u << colour;
            }
        }
        const uint32_t bucket = colour * 4 + (constraint.num_contact_points - 1);
        solver.colours[k] = bucket;
        bucket_counts[bucket]++;
    }

    uint32_t bucket_starts[BUCKETS];
    uint32_t num_batches = 0;
    uint32_t num_points = 0;
    uint32_t start = 0;
    for (uint32_t bucket = 0; bucket < BUCKETS; bucket++) {
        bucket_starts[bucket] = start;
        start += bucket_counts[bucket];
        const uint32_t points_per_lane = bucket % 4 + 1;
        const uint32_t batches = bucket / 4 == COLOUR_COUNT ? bucket_counts[bucket] : (bucket_counts[bucket] + 3) / 4;
        num_batches += batches;
        num_points += batches * points_per_lane;
    }
    for (uint32_t k = 0; k < count; k++) solver.order[bucket_starts[solver.colours[k]]++] = constraint_indices[k];

    solver.batches = temp_allocator::allocate_span<ContactBatch>(temp, num_batches);
    solver.points = temp_allocator::allocate_span<ContactPointBlock>(temp, num_points);

    const uint32_t static_slot = bodies.active_body_count;
    uint32_t batch_index = 0;
    uint32_t point_index = 0;
    uint32_t next = 0;
    for (uint32_t bucket = 0; bucket < BUCKETS; bucket++) {
        const uint32_t points_per_lane = bucket % 4 + 1;
        const uint32_t lanes_per_batch = bucket / 4 == COLOUR_COUNT ? 1 : 4;
        const uint32_t end = next + bucket_counts[bucket];
        while (next < end) {
            ContactBatch &batch = solver.batches[batch_index++];
            if (lanes_per_batch == 1 || end - next < 4) {
                __builtin_memset(&batch, 0, sizeof(ContactBatch));
                __builtin_memset(&solver.points[point_index], 0, points_per_lane * sizeof(ContactPointBlock));
            }
            batch.locked_lanes = 0;
            batch.first_point = point_index;
            batch.num_points = points_per_lane;
            for (uint32_t lane = 0; lane < 4; lane++) {
                batch.velocity_a[lane] = solver.static_velocity;
                batch.velocity_b[lane] = solver.static_velocity;
                batch.delta_a[lane] = static_slot;
                batch.delta_b[lane] = static_slot;
                batch.constraint_index[lane] = ~0u;
            }
            for (uint32_t lane = 0; lane < lanes_per_batch && next < end; lane++, next++) {
                const uint32_t constraint_index = solver.order[next];
                fill_lane(batch, &solver.points[point_index], lane, contact_constraints.pool[constraint_index], constraint_index, bodies,
                          warm_start_ratio, contact_softness, static_softness);
            }
            point_index += points_per_lane;
        }
    }
}

void warm_start(ContactSolver &solver, const SolverDelta *deltas) {
    (void)deltas;
    for (uint32_t i = 0; i < solver.batches.length; i++) {
        const ContactBatch &batch = solver.batches[i];
        BodyLanes a, b;
        gather_bodies(batch, a, b);
        const W3 normal = load3(batch.normal);
        for (uint32_t p = 0; p < batch.num_points; p++) {
            const ContactPointBlock &point = solver.points[batch.first_point + p];
            apply_linear(a, b, batch, scale(normal, point.impulse));
            a.angular = sub(a.angular, scale(load3(point.inv_i1), point.impulse));
            b.angular = add(b.angular, scale(load3(point.inv_i2), point.impulse));
        }
        apply_linear(a, b, batch, add(scale(load3(batch.tangent_1), batch.friction_1_impulse), scale(load3(batch.tangent_2), batch.friction_2_impulse)));
        a.angular = sub(a.angular, add(add(scale(load3(batch.friction_1_inv_i1), batch.friction_1_impulse),
                                           scale(load3(batch.friction_2_inv_i1), batch.friction_2_impulse)),
                                       scale(load3(batch.twist_inv_i1), batch.twist_impulse)));
        b.angular = add(b.angular, add(add(scale(load3(batch.friction_1_inv_i2), batch.friction_1_impulse),
                                           scale(load3(batch.friction_2_inv_i2), batch.friction_2_impulse)),
                                       scale(load3(batch.twist_inv_i2), batch.twist_impulse)));
        scatter_bodies(batch, a, b);
    }
}

void solve(ContactSolver &solver, const SolverDelta *deltas, bool use_bias, float inv_substep_time, float max_push_velocity) {
    const V128 zero = v4f::zero();
    const V128 one = v4f::splat(1.0f);
    const V128 inv_h = v4f::splat(inv_substep_time);
    const V128 min_bias = v4f::splat(-max_push_velocity);
    const V128 min_normal = v4f::splat(scalar::FLOAT_MIN_NORMAL);
    for (uint32_t i = 0; i < solver.batches.length; i++) {
        ContactBatch &batch = solver.batches[i];
        BodyLanes a, b;
        gather_bodies(batch, a, b);
        W3 delta_position_a, delta_position_b;
        WQuat delta_rotation_a, delta_rotation_b;
        gather_deltas(deltas, batch.delta_a, delta_position_a, delta_rotation_a);
        gather_deltas(deltas, batch.delta_b, delta_position_b, delta_rotation_b);
        const W3 delta_position = sub(delta_position_b, delta_position_a);
        const W3 normal = load3(batch.normal);

        V128 total_normal_impulse = zero;
        V128 twist_limit = zero;
        for (uint32_t p = 0; p < batch.num_points; p++) {
            ContactPointBlock &point = solver.points[batch.first_point + p];
            const W3 d = add(delta_position, sub(rotate(delta_rotation_b, load3(point.anchor_b)), rotate(delta_rotation_a, load3(point.anchor_a))));
            const V128 separation = v4f::add(dot(d, normal), point.adjusted_separation);

            const V128 speculative = v4f::gt(separation, zero);
            V128 bias = v4f::mul(separation, inv_h);
            V128 mass_scale = one;
            V128 impulse_scale = zero;
            if (use_bias) {
                bias = v4f::select(bias, v4f::max(v4f::mul(batch.bias_rate, separation), min_bias), speculative);
                mass_scale = v4f::select(one, batch.mass_scale, speculative);
                impulse_scale = v4f::select(zero, batch.impulse_scale, speculative);
            } else {
                bias = v4f::select(bias, zero, speculative);
            }

            const V128 jv = v4f::sub(v4f::add(dot(normal, sub(a.linear, b.linear)), dot(load3(point.r1_x_normal), a.angular)),
                                     dot(load3(point.r2_x_normal), b.angular));
            const V128 impulse = v4f::sub(v4f::mul(v4f::mul(point.mass, mass_scale), v4f::sub(jv, bias)), v4f::mul(impulse_scale, point.impulse));
            const V128 total = v4f::max(v4f::add(point.impulse, impulse), zero);
            const V128 applied = v4f::sub(total, point.impulse);
            point.impulse = total;
            point.max_impulse = v4f::max(point.max_impulse, applied);
            total_normal_impulse = v4f::add(total_normal_impulse, total);
            twist_limit = v4f::add(twist_limit, v4f::mul(point.friction_distance, total));

            apply_linear(a, b, batch, scale(normal, applied));
            a.angular = sub(a.angular, scale(load3(point.inv_i1), applied));
            b.angular = add(b.angular, scale(load3(point.inv_i2), applied));
        }

        const W3 tangent_1 = load3(batch.tangent_1);
        const W3 tangent_2 = load3(batch.tangent_2);
        const W3 relative_linear = sub(a.linear, b.linear);
        const V128 jv_1 = v4f::sub(v4f::add(dot(tangent_1, relative_linear), dot(load3(batch.friction_1_r1_x_axis), a.angular)),
                                   dot(load3(batch.friction_1_r2_x_axis), b.angular));
        const V128 jv_2 = v4f::sub(v4f::add(dot(tangent_2, relative_linear), dot(load3(batch.friction_2_r1_x_axis), a.angular)),
                                   dot(load3(batch.friction_2_r2_x_axis), b.angular));
        V128 total_1 = v4f::add(batch.friction_1_impulse, v4f::mul(batch.friction_1_mass, v4f::sub(jv_1, batch.friction_1_bias)));
        V128 total_2 = v4f::add(batch.friction_2_impulse, v4f::mul(batch.friction_2_mass, v4f::sub(jv_2, batch.friction_2_bias)));
        const V128 limit = v4f::mul(batch.friction, total_normal_impulse);
        const V128 length_sq = v4f::add(v4f::mul(total_1, total_1), v4f::mul(total_2, total_2));
        const V128 over = v4f::gt(length_sq, v4f::add(v4f::mul(limit, limit), min_normal));
        const V128 clamp_scale = v4f::select(v4f::div(limit, v4f::sqrt(length_sq)), one, over);
        total_1 = v4f::mul(total_1, clamp_scale);
        total_2 = v4f::mul(total_2, clamp_scale);
        const V128 applied_1 = v4f::sub(total_1, batch.friction_1_impulse);
        const V128 applied_2 = v4f::sub(total_2, batch.friction_2_impulse);
        batch.friction_1_impulse = total_1;
        batch.friction_2_impulse = total_2;
        apply_linear(a, b, batch, add(scale(tangent_1, applied_1), scale(tangent_2, applied_2)));
        a.angular = sub(a.angular, add(scale(load3(batch.friction_1_inv_i1), applied_1), scale(load3(batch.friction_2_inv_i1), applied_2)));
        b.angular = add(b.angular, add(scale(load3(batch.friction_1_inv_i2), applied_1), scale(load3(batch.friction_2_inv_i2), applied_2)));

        const V128 twist_max = v4f::mul(batch.friction, twist_limit);
        const V128 jv_twist = dot(normal, sub(a.angular, b.angular));
        const V128 twist_total = v4f::min(v4f::max(v4f::add(batch.twist_impulse, v4f::mul(batch.twist_mass, v4f::sub(jv_twist, batch.twist_bias))),
                                                   v4f::neg(twist_max)),
                                          twist_max);
        const V128 twist_applied = v4f::sub(twist_total, batch.twist_impulse);
        batch.twist_impulse = twist_total;
        a.angular = sub(a.angular, scale(load3(batch.twist_inv_i1), twist_applied));
        b.angular = add(b.angular, scale(load3(batch.twist_inv_i2), twist_applied));

        scatter_bodies(batch, a, b);
    }
}

void apply_restitution(ContactSolver &solver, float threshold) {
    const V128 zero = v4f::zero();
    const V128 negative_threshold = v4f::splat(-threshold);
    for (uint32_t i = 0; i < solver.batches.length; i++) {
        const ContactBatch &batch = solver.batches[i];
        if (!v4f::any_true(v4f::gt(batch.restitution, zero))) continue;
        BodyLanes a, b;
        gather_bodies(batch, a, b);
        const W3 normal = load3(batch.normal);
        for (uint32_t p = 0; p < batch.num_points; p++) {
            ContactPointBlock &point = solver.points[batch.first_point + p];
            const V128 bouncing = v4f::bit_and(v4f::bit_and(v4f::gt(batch.restitution, zero), v4f::lt(point.relative_velocity, negative_threshold)),
                                               v4f::gt(point.max_impulse, zero));
            if (!v4f::any_true(bouncing)) continue;
            const V128 jv = v4f::sub(v4f::add(dot(normal, sub(a.linear, b.linear)), dot(load3(point.r1_x_normal), a.angular)),
                                     dot(load3(point.r2_x_normal), b.angular));
            const V128 impulse = v4f::mul(point.mass, v4f::sub(jv, v4f::mul(batch.restitution, point.relative_velocity)));
            const V128 total = v4f::max(v4f::add(point.impulse, impulse), zero);
            const V128 applied = v4f::select(v4f::sub(total, point.impulse), zero, bouncing);
            point.impulse = v4f::add(point.impulse, applied);

            apply_linear(a, b, batch, scale(normal, applied));
            a.angular = sub(a.angular, scale(load3(point.inv_i1), applied));
            b.angular = add(b.angular, scale(load3(point.inv_i2), applied));
        }
        scatter_bodies(batch, a, b);
    }
}

void store_impulses(const ContactSolver &solver, ContactConstraints &contact_constraints) {
    for (uint32_t i = 0; i < solver.batches.length; i++) {
        const ContactBatch &batch = solver.batches[i];
        for (uint32_t lane = 0; lane < 4; lane++) {
            if (batch.constraint_index[lane] == ~0u) continue;
            ContactConstraints::Constraint &constraint = contact_constraints.pool[batch.constraint_index[lane]];
            for (uint32_t p = 0; p < constraint.num_contact_points; p++) {
                constraint.contact_points[p].normal_constraint.total_lambda = take(solver.points[batch.first_point + p].impulse, lane);
            }
            constraint.friction_constraint_1.total_lambda = take(batch.friction_1_impulse, lane);
            constraint.friction_constraint_2.total_lambda = take(batch.friction_2_impulse, lane);
            constraint.angular_friction_constraint.total_lambda = take(batch.twist_impulse, lane);
        }
    }
}

void release(ContactSolver &solver, TempAllocator &temp) {
    temp_allocator::free_span(temp, solver.points);
    temp_allocator::free_span(temp, solver.batches);
    temp_allocator::free_span(temp, solver.order);
    temp_allocator::free_span(temp, solver.colours);
    temp_allocator::free_span(temp, solver.body_colours);
    solver = {};
}

}  // namespace contact_solver

TUMBLE_NAMESPACE_END
