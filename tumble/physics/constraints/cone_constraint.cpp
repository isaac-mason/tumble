#include "tumble/physics/constraints/cone_constraint.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/math/vec4f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/constraints/constraint_part/swing_twist_constraint_part.h"
#include "tumble/physics/world.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace cone_constraint {


[[maybe_unused]] static bool is_body_live(const Bodies &bodies, uint32_t index) {
    return index < bodies.pool.length && bodies.pool[index] != nullptr && bodies.sequences[index] != bodies::SLOT_FREE;
}

static void zero_impulses(ConeConstraint &constraint) {
    constraint.linear_impulse = vec3f::zero();
    constraint.swing_impulse = 0.0f;
}

static ConeConstraint make_cone_constraint() {
    ConeConstraint constraint = {};
    constraint.base = constraints::make_constraint_base();
    constraint.local_space_twist_axis1 = vec3f::axis_x();
    constraint.local_space_twist_axis2 = vec3f::axis_x();
    constraint.local_space_frame1 = quatf::identity();
    constraint.local_space_frame2 = quatf::identity();
    constraint.cos_half_cone_angle = 1.0f;
    zero_impulses(constraint);
    return constraint;
}

static void reset_constraint(ConeConstraint &constraint) {
    constraint.base.enabled = true;
    constraint.base.sleeping = false;
    constraint.base.pooled = false;
    zero_impulses(constraint);
}

static Quatf rotation_of_axis_z(Vec3f axis) {
    const Vec3f x = vec3f::perpendicular(axis);
    const Vec3f y = vec3f::cross(axis, x);
    return quatf::normalize(quatf::from_mat4(mat4f::make_columns({x.v}, {y.v}, {axis.v}, vec4f::make(0.0f, 0.0f, 0.0f, 1.0f))));
}

ConstraintId create(World &world, RigidBody *body_a, RigidBody *body_b,
                    const ConeConstraintSettings &settings) {
    Constraints &constraints = world.constraints;
    TUMBLE_ASSERT(is_body_live(world.bodies, body_a->index) && world.bodies.pool[body_a->index] == body_a);
    TUMBLE_ASSERT(is_body_live(world.bodies, body_b->index) && world.bodies.pool[body_b->index] == body_b);
    Constraints::Pool &pool = constraints::ensure_pool(constraints, ConstraintType::CONE);

    const uint32_t index = constraints::allocate_index(pool);
    if (index == ~0u) return constraint_id::INVALID_CONSTRAINT_ID;
    const uint32_t sequence = constraints::next_sequence(pool, index);
    ConeConstraint &constraint = *reinterpret_cast<ConeConstraint *>(constraints::base_at(pool, index));
    constraint = make_cone_constraint();
    reset_constraint(constraint);

    constraint.base.id = constraint_id::ser(index, ConstraintType::CONE, sequence);
    constraint.base.index = index;
    constraint.base.sequence = sequence;

    constraint.base.num_velocity_steps_override = settings.num_velocity_steps_override;
    constraint.base.num_position_steps_override = settings.num_position_steps_override;

    constraint.base.body_index_a = body_a->index;
    constraint.base.body_index_b = body_b->index;

    const Vec3f twist_axis1 = vec3f::normalize(settings.twist_axis_a);
    const Vec3f twist_axis2 = vec3f::normalize(settings.twist_axis_b);

    set_half_cone_angle(constraint, settings.half_cone_angle);

    if (settings.space == ConstraintSpace::WORLD) {
        const Quatf inv_quat_a = quatf::conjugate(body_a->quaternion);
        const Quatf inv_quat_b = quatf::conjugate(body_b->quaternion);

        constraint.local_space_position1 =
            vec3f::transform_quat(vec3f::subtract(settings.point_a, body_a->center_of_mass_position), inv_quat_a);
        constraint.local_space_position2 =
            vec3f::transform_quat(vec3f::subtract(settings.point_b, body_b->center_of_mass_position), inv_quat_b);

        constraint.local_space_twist_axis1 = vec3f::transform_quat(twist_axis1, inv_quat_a);
        constraint.local_space_twist_axis2 = vec3f::transform_quat(twist_axis2, inv_quat_b);
    } else {
        constraint.local_space_position1 = settings.point_a;
        constraint.local_space_position2 = settings.point_b;
        constraint.local_space_twist_axis1 = twist_axis1;
        constraint.local_space_twist_axis2 = twist_axis2;
    }
    constraint.local_space_frame1 = rotation_of_axis_z(constraint.local_space_twist_axis1);
    constraint.local_space_frame2 = rotation_of_axis_z(constraint.local_space_twist_axis2);

    const ConstraintId id = constraint.base.id;
    body_a->constraint_ids.push(id);
    if (body_a != body_b) body_b->constraint_ids.push(id);
    constraints::add_to_list(constraints, constraint.base);

    return id;
}

ConeConstraint *get(World &world, ConstraintId id) {
    if (constraint_id::type(id) != ConstraintType::CONE) return nullptr;
    return reinterpret_cast<ConeConstraint *>(constraints::get(world.constraints, id));
}

void set_half_cone_angle(ConeConstraint &constraint, float half_cone_angle) {
    TUMBLE_ASSERT(half_cone_angle >= 0.0f && half_cone_angle <= scalar::PI);
    constraint.half_cone_angle = half_cone_angle;
    constraint.cos_half_cone_angle = scalar::cos(half_cone_angle);
}

float get_cos_half_cone_angle(const ConeConstraint &constraint) { return constraint.cos_half_cone_angle; }

float get_half_cone_angle(const ConeConstraint &constraint) { return constraint.half_cone_angle; }

static bool has_cone_limit(const ConeConstraint &constraint) { return constraint.half_cone_angle < scalar::PI; }

void prepare(ConeConstraint &constraint, Bodies &bodies, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const RigidBody &body_a = *bodies.pool[base.body_index_a];
    const RigidBody &body_b = *bodies.pool[base.body_index_b];

    constraint.frame_a = quatf::multiply(body_a.quaternion, constraint.local_space_frame1);
    constraint.frame_b = quatf::multiply(body_b.quaternion, constraint.local_space_frame2);
    constraint.anchor_a = joint_solver::rotate(body_a.quaternion, constraint.local_space_position1);
    constraint.anchor_b = joint_solver::rotate(body_b.quaternion, constraint.local_space_position2);
    constraint.delta_center = vec3f::subtract(body_b.center_of_mass_position, body_a.center_of_mass_position);

    const Vec3f cone_axis = joint_solver::rotate(constraint.frame_a, vec3f::axis_z());
    const Vec3f twist_axis = joint_solver::rotate(constraint.frame_b, vec3f::axis_z());

    if (has_cone_limit(constraint)) {
        const Vec3f swing_axis = swing_twist_constraint_part::cone_swing_axis(cone_axis, twist_axis);
        const float k = vec3f::dot(swing_axis, mat4f::multiply3x3_vec(mat4f::add(base.inv_inertia_a, base.inv_inertia_b), swing_axis));
        constraint.swing_mass = k > 0.0f ? 1.0f / k : 0.0f;
        constraint.swing_axis = swing_axis;
    } else {
        constraint.swing_impulse = 0.0f;
    }

    if (!context.warm_starting) {
        zero_impulses(constraint);
    } else if (base.fixed_rotation) {
        constraint.swing_impulse = 0.0f;
    }
}

void warm_start(ConeConstraint &constraint, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);
    const Vec3f r_a = joint_solver::rotate(joint_solver::delta(context, base.body_a).rotation, constraint.anchor_a);
    const Vec3f r_b = joint_solver::rotate(joint_solver::delta(context, base.body_b).rotation, constraint.anchor_b);

    const Vec3f angular_impulse = vec3f::scale(constraint.swing_axis, -constraint.swing_impulse);

    v.linear_a = vec3f::scale_and_add(v.linear_a, constraint.linear_impulse, -base.inv_mass_a);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::add(vec3f::cross(r_a, constraint.linear_impulse), angular_impulse)));
    v.linear_b = vec3f::scale_and_add(v.linear_b, constraint.linear_impulse, base.inv_mass_b);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::add(vec3f::cross(r_b, constraint.linear_impulse), angular_impulse)));
    joint_solver::store_velocities(base.body_a, base.body_b, v);
}

void solve(ConeConstraint &constraint, const JointContext &context, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    const SolverDelta &delta_a = joint_solver::delta(context, base.body_a);
    const SolverDelta &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);

    if (!base.fixed_rotation && has_cone_limit(constraint)) {
        const Quatf quat_a = quatf::multiply(delta_a.rotation, constraint.frame_a);
        const Quatf quat_b = quatf::multiply(delta_b.rotation, constraint.frame_b);
        const float swing_angle = joint_solver::swing_angle(joint_solver::inverse_multiply(quat_a, quat_b));
        const Vec3f swing_axis = constraint.swing_axis;

        const float c = constraint.half_cone_angle - swing_angle;
        float bias = 0.0f;
        float mass_scale = 1.0f;
        float impulse_scale = 0.0f;
        if (c > 0.0f) {
            bias = c * context.inv_substep_time;
        } else if (use_bias) {
            bias = base.softness.bias_rate * c;
            mass_scale = base.softness.mass_scale;
            impulse_scale = base.softness.impulse_scale;
        }

        const float swing_cdot = -vec3f::dot(vec3f::subtract(v.angular_b, v.angular_a), swing_axis);
        const float old_impulse = constraint.swing_impulse;
        const float delta_impulse =
            scalar::max(-mass_scale * constraint.swing_mass * (swing_cdot + bias) - impulse_scale * old_impulse, -old_impulse);
        constraint.swing_impulse = old_impulse + delta_impulse;

        const Vec3f angular_impulse = vec3f::scale(swing_axis, -delta_impulse);
        v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, angular_impulse));
        v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, angular_impulse));
    }

    {
        const Vec3f r_a = joint_solver::rotate(delta_a.rotation, constraint.anchor_a);
        const Vec3f r_b = joint_solver::rotate(delta_b.rotation, constraint.anchor_b);
        const Vec3f cdot = vec3f::subtract(vec3f::add(v.linear_b, vec3f::cross(v.angular_b, r_b)), vec3f::add(v.linear_a, vec3f::cross(v.angular_a, r_a)));

        Vec3f bias = vec3f::zero();
        float mass_scale = 1.0f;
        float impulse_scale = 0.0f;
        if (use_bias) {
            const Vec3f separation = vec3f::add(vec3f::add(vec3f::subtract(delta_b.position, delta_a.position), vec3f::subtract(r_b, r_a)),
                                                constraint.delta_center);
            bias = vec3f::scale(separation, base.softness.bias_rate);
            mass_scale = base.softness.mass_scale;
            impulse_scale = base.softness.impulse_scale;
        }

        const Vec3f solution = joint_solver::solve_point_constraint(base.inv_mass_a, base.inv_mass_b, base.inv_inertia_a, base.inv_inertia_b, r_a,
                                                                    r_b, vec3f::add(cdot, bias));
        const Vec3f impulse = vec3f::subtract(vec3f::scale(solution, -mass_scale), vec3f::scale(constraint.linear_impulse, impulse_scale));
        constraint.linear_impulse = vec3f::add(constraint.linear_impulse, impulse);

        v.linear_a = vec3f::scale_and_add(v.linear_a, impulse, -base.inv_mass_a);
        v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::cross(r_a, impulse)));
        v.linear_b = vec3f::scale_and_add(v.linear_b, impulse, base.inv_mass_b);
        v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::cross(r_b, impulse)));
    }

    joint_solver::store_velocities(base.body_a, base.body_b, v);
}

void notify_shape_changed(ConeConstraint &constraint, BodyId body_id, Vec3f delta_com) {
    const uint32_t body_index = body_id::index(body_id);
    if (constraint.base.body_index_a == body_index)
        constraint.local_space_position1 = vec3f::subtract(constraint.local_space_position1, delta_com);
    if (constraint.base.body_index_b == body_index)
        constraint.local_space_position2 = vec3f::subtract(constraint.local_space_position2, delta_com);
}

void reset_warm_start(ConeConstraint &constraint) { zero_impulses(constraint); }

void get_iteration_overrides(Constraints::IterationOverrides &out, const ConeConstraint &constraint) {
    out.velocity = constraint.base.num_velocity_steps_override;
    out.position = constraint.base.num_position_steps_override;
}

Vec3f get_total_lambda_position(const ConeConstraint &constraint) { return constraint.linear_impulse; }

float get_total_lambda_rotation(const ConeConstraint &constraint) { return constraint.swing_impulse; }

}  // namespace cone_constraint

TUMBLE_NAMESPACE_END
