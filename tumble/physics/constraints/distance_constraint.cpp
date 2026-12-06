#include "tumble/physics/constraints/distance_constraint.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/motion_type.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/world.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace distance_constraint {


[[maybe_unused]] static bool is_body_live(const Bodies &bodies, uint32_t index) {
    return index < bodies.pool.length && bodies.pool[index] != nullptr && bodies.sequences[index] != bodies::SLOT_FREE;
}

static void zero_impulses(DistanceConstraint &constraint) {
    constraint.impulse = 0.0f;
    constraint.lower_impulse = 0.0f;
    constraint.upper_impulse = 0.0f;
}

/** creates default distance constraint */
static DistanceConstraint make_distance_constraint() {
    DistanceConstraint constraint;
    constraint.base = constraints::make_constraint_base();
    constraint.last_axis = vec3f::axis_y();
    constraint.local_space_position1 = vec3f::zero();
    constraint.local_space_position2 = vec3f::zero();
    constraint.min_distance = 0.0f;
    constraint.max_distance = 0.0f;
    constraint.limits_spring_settings = spring_settings::create();
    constraint.anchor_a = vec3f::zero();
    constraint.anchor_b = vec3f::zero();
    constraint.delta_center = vec3f::zero();
    constraint.axial_mass = 0.0f;
    constraint.limit_softness = softness::rigid();
    zero_impulses(constraint);
    return constraint;
}

/** reset constraint state for pooling reuse */
static void reset_constraint(DistanceConstraint &constraint) {
    constraint.base.enabled = true;
    constraint.base.pooled = false;
    zero_impulses(constraint);
}

ConstraintId create(World &world, BodyId body_id_a, BodyId body_id_b,
                    const DistanceConstraintSettings &settings) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    Constraints &constraints = world.constraints;
    RigidBody *body_a = bodies::get(world.bodies, body_id_a);
    RigidBody *body_b = bodies::get(world.bodies, body_id_b);
    TUMBLE_ASSERT(body_a != nullptr && body_b != nullptr);
    if (body_a == nullptr || body_b == nullptr) return constraint_id::INVALID_CONSTRAINT_ID;
    Constraints::Pool &pool = constraints::ensure_pool(constraints, ConstraintType::DISTANCE);

    const uint32_t index = constraints::allocate_index(pool);
    if (index == ~0u) return constraint_id::INVALID_CONSTRAINT_ID;
    const uint32_t sequence = constraints::next_sequence(pool, index);
    DistanceConstraint &constraint = *reinterpret_cast<DistanceConstraint *>(constraints::base_at(pool, index));
    constraint = make_distance_constraint();
    reset_constraint(constraint);

    constraint.base.id = constraint_id::ser(index, ConstraintType::DISTANCE, sequence);
    constraint.base.index = index;
    constraint.base.sequence = sequence;

    constraints::apply_settings(constraint.base, settings);

    constraint.base.body_index_a = body_a->index;
    constraint.base.body_index_b = body_b->index;

    Vec3f world_point_a;
    Vec3f world_point_b;
    if (settings.space == ConstraintSpace::WORLD) {
        // local = quat^-1 * (world point - center of mass position)
        const Quatf inv_quat_a = quatf::conjugate(bodies::sim(world.bodies, *body_a).quaternion);
        const Quatf inv_quat_b = quatf::conjugate(bodies::sim(world.bodies, *body_b).quaternion);

        constraint.local_space_position1 = vec3f::transform_quat(vec3f::subtract(settings.point_a, bodies::sim(world.bodies, *body_a).center_of_mass_position), inv_quat_a);

        constraint.local_space_position2 = vec3f::transform_quat(vec3f::subtract(settings.point_b, bodies::sim(world.bodies, *body_b).center_of_mass_position), inv_quat_b);

        world_point_a = settings.point_a;
        world_point_b = settings.point_b;
    } else {
        constraint.local_space_position1 = settings.point_a;
        constraint.local_space_position2 = settings.point_b;

        world_point_a = vec3f::add(vec3f::transform_quat(constraint.local_space_position1, bodies::sim(world.bodies, *body_a).quaternion), bodies::sim(world.bodies, *body_a).center_of_mass_position);
        world_point_b = vec3f::add(vec3f::transform_quat(constraint.local_space_position2, bodies::sim(world.bodies, *body_b).quaternion), bodies::sim(world.bodies, *body_b).center_of_mass_position);
    }

    // the initial distance stands in for a limit given as negative
    const float distance = vec3f::distance(world_point_b, world_point_a);
    const float min_distance = settings.min_distance;
    const float max_distance = settings.max_distance;
    if (min_distance < 0.0f && max_distance < 0.0f) {
        set_distance(constraint, distance, distance);
    } else {
        set_distance(constraint, min_distance < 0.0f ? scalar::min(distance, max_distance) : min_distance,
                     max_distance < 0.0f ? scalar::max(distance, min_distance) : max_distance);
    }

    constraint.limits_spring_settings = settings.spring_settings;

    constraints::link(world, constraint.base, *body_a, *body_b);
    return constraint.base.id;
}

DistanceConstraint *get(World &world, ConstraintId id) {
    if (constraint_id::type(id) != ConstraintType::DISTANCE) return nullptr;
    return reinterpret_cast<DistanceConstraint *>(constraints::get(world.constraints, id));
}

static bool is_rigid(const DistanceConstraint &constraint) {
    return constraint.min_distance == constraint.max_distance && !joint_solver::has_spring(constraint.limits_spring_settings);
}

static Vec3f unit_or(Vec3f v, Vec3f fallback) {
    const float length_squared = vec3f::squared_length(v);
    return length_squared > 1000.0f * scalar::FLOAT_MIN_NORMAL ? vec3f::scale(v, 1.0f / scalar::sqrt(length_squared)) : fallback;
}

static float axial_mass_along(const ConstraintBase &base, Vec3f r_a, Vec3f r_b, Vec3f axis) {
    const Vec3f cr_a = vec3f::cross(r_a, axis);
    const Vec3f cr_b = vec3f::cross(r_b, axis);
    const float k = base.inv_mass_a + base.inv_mass_b + vec3f::dot(cr_a, mat4f::multiply3x3_vec(base.inv_inertia_a, cr_a)) +
                    vec3f::dot(cr_b, mat4f::multiply3x3_vec(base.inv_inertia_b, cr_b));
    return k > 0.0f ? 1.0f / k : 0.0f;
}

void prepare(DistanceConstraint &constraint, Bodies &bodies, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const RigidBody &body_a = *bodies.pool[base.body_index_a];
    const RigidBody &body_b = *bodies.pool[base.body_index_b];

    constraint.anchor_a = joint_solver::rotate(bodies::sim(bodies, body_a).quaternion, constraint.local_space_position1);
    constraint.anchor_b = joint_solver::rotate(bodies::sim(bodies, body_b).quaternion, constraint.local_space_position2);
    constraint.delta_center = vec3f::subtract(bodies::sim(bodies, body_b).center_of_mass_position, bodies::sim(bodies, body_a).center_of_mass_position);

    const Vec3f r_a = constraint.anchor_a;
    const Vec3f r_b = constraint.anchor_b;
    const Vec3f axis = unit_or(vec3f::add(vec3f::subtract(r_b, r_a), constraint.delta_center), constraint.last_axis);
    constraint.last_axis = axis;
    constraint.axial_mass = axial_mass_along(base, r_a, r_b, axis);

    constraint.limit_softness = joint_solver::has_spring(constraint.limits_spring_settings)
                                    ? joint_solver::spring_softness(constraint.limits_spring_settings, constraint.axial_mass, context.substep_time)
                                    : base.softness;

    if (!context.warm_starting) {
        zero_impulses(constraint);
    } else if (is_rigid(constraint)) {
        constraint.lower_impulse = 0.0f;
        constraint.upper_impulse = 0.0f;
    } else {
        constraint.impulse = 0.0f;
    }
}

static Vec3f current_separation(const DistanceConstraint &constraint, const BodyState &delta_a, const BodyState &delta_b, Vec3f r_a, Vec3f r_b) {
    const Vec3f moved = vec3f::add(vec3f::subtract(delta_b.position, delta_a.position), vec3f::subtract(r_b, r_a));
    return vec3f::add(constraint.delta_center, moved);
}

static void apply_axial_impulse(JointVelocities &v, const ConstraintBase &base, Vec3f r_a, Vec3f r_b, Vec3f p) {
    v.linear_a = vec3f::scale_and_add(v.linear_a, p, -base.inv_mass_a);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::cross(r_a, p)));
    v.linear_b = vec3f::scale_and_add(v.linear_b, p, base.inv_mass_b);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::cross(r_b, p)));
}

void warm_start(DistanceConstraint &constraint, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const BodyState &delta_a = joint_solver::delta(context, base.body_a);
    const BodyState &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(context, base.body_a, base.body_b);

    const Vec3f r_a = joint_solver::rotate(delta_a.rotation, constraint.anchor_a);
    const Vec3f r_b = joint_solver::rotate(delta_b.rotation, constraint.anchor_b);
    const Vec3f axis = unit_or(current_separation(constraint, delta_a, delta_b, r_a, r_b), constraint.last_axis);

    apply_axial_impulse(v, base, r_a, r_b, vec3f::scale(axis, get_total_lambda(constraint)));
    joint_solver::store_velocities(context, base.body_a, base.body_b, v);
}

static float axial_velocity(const JointVelocities &v, Vec3f r_a, Vec3f r_b, Vec3f axis) {
    const Vec3f relative = vec3f::add(vec3f::subtract(v.linear_b, v.linear_a), vec3f::subtract(vec3f::cross(v.angular_b, r_b), vec3f::cross(v.angular_a, r_a)));
    return vec3f::dot(axis, relative);
}

void solve(DistanceConstraint &constraint, const JointContext &context, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    const BodyState &delta_a = joint_solver::delta(context, base.body_a);
    const BodyState &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(context, base.body_a, base.body_b);

    const Vec3f r_a = joint_solver::rotate(delta_a.rotation, constraint.anchor_a);
    const Vec3f r_b = joint_solver::rotate(delta_b.rotation, constraint.anchor_b);
    const Vec3f separation = current_separation(constraint, delta_a, delta_b, r_a, r_b);
    const float length = vec3f::length(separation);
    const Vec3f axis = unit_or(separation, constraint.last_axis);
    constraint.axial_mass = axial_mass_along(base, r_a, r_b, axis);

    if (!is_rigid(constraint)) {
        const bool soft_limit = use_bias || joint_solver::has_spring(constraint.limits_spring_settings);
        const Softness &softness = constraint.limit_softness;

        {
            const float cdot = axial_velocity(v, r_a, r_b, axis);
            const float c = length - constraint.min_distance;
            float bias = 0.0f;
            float mass_scale = 1.0f;
            float impulse_scale = 0.0f;
            if (c > 0.0f) {
                bias = c * context.inv_substep_time;
            } else if (soft_limit) {
                bias = softness.bias_rate * c;
                mass_scale = softness.mass_scale;
                impulse_scale = softness.impulse_scale;
            }
            const float impulse = -mass_scale * constraint.axial_mass * (cdot + bias) - impulse_scale * constraint.lower_impulse;
            const float new_impulse = scalar::max(0.0f, constraint.lower_impulse + impulse);
            const float delta_impulse = new_impulse - constraint.lower_impulse;
            constraint.lower_impulse = new_impulse;
            apply_axial_impulse(v, base, r_a, r_b, vec3f::scale(axis, delta_impulse));
        }

        {
            const float cdot = -axial_velocity(v, r_a, r_b, axis);
            const float c = constraint.max_distance - length;
            float bias = 0.0f;
            float mass_scale = 1.0f;
            float impulse_scale = 0.0f;
            if (c > 0.0f) {
                bias = c * context.inv_substep_time;
            } else if (soft_limit) {
                bias = softness.bias_rate * c;
                mass_scale = softness.mass_scale;
                impulse_scale = softness.impulse_scale;
            }
            const float impulse = -mass_scale * constraint.axial_mass * (cdot + bias) - impulse_scale * constraint.upper_impulse;
            const float new_impulse = scalar::max(0.0f, constraint.upper_impulse + impulse);
            const float delta_impulse = new_impulse - constraint.upper_impulse;
            constraint.upper_impulse = new_impulse;
            apply_axial_impulse(v, base, r_a, r_b, vec3f::scale(axis, -delta_impulse));
        }
    } else {
        const float cdot = axial_velocity(v, r_a, r_b, axis);
        const float c = length - constraint.min_distance;
        float bias = 0.0f;
        float mass_scale = 1.0f;
        float impulse_scale = 0.0f;
        if (use_bias) {
            bias = base.softness.bias_rate * c;
            mass_scale = base.softness.mass_scale;
            impulse_scale = base.softness.impulse_scale;
        }
        const float impulse = -mass_scale * constraint.axial_mass * (cdot + bias) - impulse_scale * constraint.impulse;
        constraint.impulse += impulse;
        apply_axial_impulse(v, base, r_a, r_b, vec3f::scale(axis, impulse));
    }

    joint_solver::store_velocities(context, base.body_a, base.body_b, v);
}

void notify_shape_changed(DistanceConstraint &constraint, BodyId body_id, Vec3f delta_com) {
    // separate tests, not an else-if: a constraint between a body and itself moves both points
    const uint32_t body_index = body_id::index(body_id);
    if (constraint.base.body_index_a == body_index)
        constraint.local_space_position1 = vec3f::subtract(constraint.local_space_position1, delta_com);
    if (constraint.base.body_index_b == body_index)
        constraint.local_space_position2 = vec3f::subtract(constraint.local_space_position2, delta_com);
}

void reset_warm_start(DistanceConstraint &constraint) { zero_impulses(constraint); }

float get_total_lambda(const DistanceConstraint &constraint) { return constraint.impulse + constraint.lower_impulse - constraint.upper_impulse; }

Vec3f get_linear_impulse(const DistanceConstraint &constraint) { return vec3f::scale(constraint.last_axis, get_total_lambda(constraint)); }

Vec3f get_angular_impulse(const DistanceConstraint &) { return vec3f::zero(); }

void set_distance(DistanceConstraint &constraint, float min_distance, float max_distance) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    TUMBLE_ASSERT(min_distance <= max_distance);
    constraint.min_distance = min_distance;
    constraint.max_distance = max_distance;
    zero_impulses(constraint);
}

}  // namespace distance_constraint

TUMBLE_NAMESPACE_END
