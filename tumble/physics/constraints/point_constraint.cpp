#include "tumble/physics/constraints/point_constraint.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/world.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace point_constraint {


[[maybe_unused]] static bool is_body_live(const Bodies &bodies, uint32_t index) {
    return index < bodies.pool.length && bodies.pool[index] != nullptr && bodies.sequences[index] != bodies::SLOT_FREE;
}

/** a record slot in the pool: the last freed one, else a new one at the end; ~0u (Error::QUOTA) when the pool is at its most */
/** creates default point constraint */
static PointConstraint make_point_constraint() {
    PointConstraint constraint;
    constraint.base = constraints::make_constraint_base();
    constraint.local_space_position1 = vec3f::zero();
    constraint.local_space_position2 = vec3f::zero();
    constraint.anchor_a = vec3f::zero();
    constraint.anchor_b = vec3f::zero();
    constraint.delta_center = vec3f::zero();
    constraint.linear_impulse = vec3f::zero();
    return constraint;
}

/** reset constraint state for pooling reuse */
static void reset_constraint(PointConstraint &constraint) {
    constraint.base.enabled = true;
    constraint.base.sleeping = false;
    constraint.base.pooled = false;
    constraint.linear_impulse = vec3f::zero();
}

ConstraintId create(World &world, RigidBody *body_a, RigidBody *body_b,
                    const PointConstraintSettings &settings) {
    Constraints &constraints = world.constraints;
    TUMBLE_ASSERT(is_body_live(world.bodies, body_a->index) && world.bodies.pool[body_a->index] == body_a);
    TUMBLE_ASSERT(is_body_live(world.bodies, body_b->index) && world.bodies.pool[body_b->index] == body_b);
    Constraints::Pool &pool = constraints::ensure_pool(constraints, ConstraintType::POINT);

    const uint32_t index = constraints::allocate_index(pool);
    if (index == ~0u) return constraint_id::INVALID_CONSTRAINT_ID;
    const uint32_t sequence = constraints::next_sequence(pool, index);
    PointConstraint &constraint = *reinterpret_cast<PointConstraint *>(constraints::base_at(pool, index));
    constraint = make_point_constraint();
    reset_constraint(constraint);

    constraint.base.id = constraint_id::ser(index, ConstraintType::POINT, sequence);
    constraint.base.index = index;
    constraint.base.sequence = sequence;

    constraint.base.num_velocity_steps_override = settings.num_velocity_steps_override;
    constraint.base.num_position_steps_override = settings.num_position_steps_override;

    constraint.base.body_index_a = body_a->index;
    constraint.base.body_index_b = body_b->index;

    if (settings.space == ConstraintSpace::WORLD) {
        // local = quat^-1 * (world point - center of mass position)
        const Quatf inv_quat_a = quatf::conjugate(body_a->quaternion);
        const Quatf inv_quat_b = quatf::conjugate(body_b->quaternion);

        constraint.local_space_position1 = vec3f::transform_quat(vec3f::subtract(settings.point_a, body_a->center_of_mass_position), inv_quat_a);

        constraint.local_space_position2 = vec3f::transform_quat(vec3f::subtract(settings.point_b, body_b->center_of_mass_position), inv_quat_b);
    } else {
        constraint.local_space_position1 = settings.point_a;
        constraint.local_space_position2 = settings.point_b;
    }

    // track constraint on both bodies
    const ConstraintId id = constraint.base.id;
    body_a->constraint_ids.push(id);
    if (body_a != body_b) body_b->constraint_ids.push(id);
    constraints::add_to_list(constraints, constraint.base);

    return id;
}

PointConstraint *get(World &world, ConstraintId id) {
    if (constraint_id::type(id) != ConstraintType::POINT) return nullptr;
    return reinterpret_cast<PointConstraint *>(constraints::get(world.constraints, id));
}

void prepare(PointConstraint &constraint, Bodies &bodies, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const RigidBody &body_a = *bodies.pool[base.body_index_a];
    const RigidBody &body_b = *bodies.pool[base.body_index_b];

    constraint.anchor_a = joint_solver::rotate(body_a.quaternion, constraint.local_space_position1);
    constraint.anchor_b = joint_solver::rotate(body_b.quaternion, constraint.local_space_position2);
    constraint.delta_center = vec3f::subtract(body_b.center_of_mass_position, body_a.center_of_mass_position);

    if (!context.warm_starting) constraint.linear_impulse = vec3f::zero();
}

void warm_start(PointConstraint &constraint, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);
    const Vec3f r_a = joint_solver::rotate(joint_solver::delta(context, base.body_a).rotation, constraint.anchor_a);
    const Vec3f r_b = joint_solver::rotate(joint_solver::delta(context, base.body_b).rotation, constraint.anchor_b);

    v.linear_a = vec3f::scale_and_add(v.linear_a, constraint.linear_impulse, -base.inv_mass_a);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::cross(r_a, constraint.linear_impulse)));
    v.linear_b = vec3f::scale_and_add(v.linear_b, constraint.linear_impulse, base.inv_mass_b);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::cross(r_b, constraint.linear_impulse)));
    joint_solver::store_velocities(base.body_a, base.body_b, v);
}

void solve(PointConstraint &constraint, const JointContext &context, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    const SolverDelta &delta_a = joint_solver::delta(context, base.body_a);
    const SolverDelta &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);

    const Vec3f r_a = joint_solver::rotate(delta_a.rotation, constraint.anchor_a);
    const Vec3f r_b = joint_solver::rotate(delta_b.rotation, constraint.anchor_b);
    const Vec3f cdot = vec3f::subtract(vec3f::add(v.linear_b, vec3f::cross(v.angular_b, r_b)), vec3f::add(v.linear_a, vec3f::cross(v.angular_a, r_a)));

    Vec3f bias = vec3f::zero();
    float mass_scale = 1.0f;
    float impulse_scale = 0.0f;
    if (use_bias) {
        const Vec3f separation =
            vec3f::add(vec3f::add(vec3f::subtract(delta_b.position, delta_a.position), vec3f::subtract(r_b, r_a)), constraint.delta_center);
        bias = vec3f::scale(separation, base.softness.bias_rate);
        mass_scale = base.softness.mass_scale;
        impulse_scale = base.softness.impulse_scale;
    }

    const Vec3f solution =
        joint_solver::solve_point_constraint(base.inv_mass_a, base.inv_mass_b, base.inv_inertia_a, base.inv_inertia_b, r_a, r_b, vec3f::add(cdot, bias));
    const Vec3f impulse = vec3f::subtract(vec3f::scale(solution, -mass_scale), vec3f::scale(constraint.linear_impulse, impulse_scale));
    constraint.linear_impulse = vec3f::add(constraint.linear_impulse, impulse);

    v.linear_a = vec3f::scale_and_add(v.linear_a, impulse, -base.inv_mass_a);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::cross(r_a, impulse)));
    v.linear_b = vec3f::scale_and_add(v.linear_b, impulse, base.inv_mass_b);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::cross(r_b, impulse)));
    joint_solver::store_velocities(base.body_a, base.body_b, v);
}

void notify_shape_changed(PointConstraint &constraint, BodyId body_id, Vec3f delta_com) {
    // separate tests, not an else-if: a constraint between a body and itself moves both points
    const uint32_t body_index = body_id::index(body_id);
    if (constraint.base.body_index_a == body_index)
        constraint.local_space_position1 = vec3f::subtract(constraint.local_space_position1, delta_com);
    if (constraint.base.body_index_b == body_index)
        constraint.local_space_position2 = vec3f::subtract(constraint.local_space_position2, delta_com);
}

void reset_warm_start(PointConstraint &constraint) { constraint.linear_impulse = vec3f::zero(); }

void get_iteration_overrides(Constraints::IterationOverrides &out, const PointConstraint &constraint) {
    out.velocity = constraint.base.num_velocity_steps_override;
    out.position = constraint.base.num_position_steps_override;
}

Vec3f get_total_lambda(const PointConstraint &constraint) { return constraint.linear_impulse; }

}  // namespace point_constraint

TUMBLE_NAMESPACE_END
