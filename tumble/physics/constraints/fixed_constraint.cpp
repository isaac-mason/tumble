#include "tumble/physics/constraints/fixed_constraint.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/math/vec4f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/motion_type.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/world.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace fixed_constraint {


[[maybe_unused]] static bool is_body_live(const Bodies &bodies, uint32_t index) {
    return index < bodies.pool.length && bodies.pool[index] != nullptr && bodies.sequences[index] != bodies::SLOT_FREE;
}

static void zero_impulses(FixedConstraint &constraint) {
    constraint.linear_impulse = vec3f::zero();
    constraint.angular_impulse = vec3f::zero();
}

/** creates default fixed constraint */
static FixedConstraint make_fixed_constraint() {
    FixedConstraint constraint;
    constraint.base = constraints::make_constraint_base();
    constraint.local_space_position1 = vec3f::zero();
    constraint.local_space_position2 = vec3f::zero();
    constraint.local_space_frame1 = quatf::identity();
    constraint.local_space_frame2 = quatf::identity();
    constraint.frame_a = quatf::identity();
    constraint.frame_b = quatf::identity();
    constraint.anchor_a = vec3f::zero();
    constraint.anchor_b = vec3f::zero();
    constraint.delta_center = vec3f::zero();
    constraint.angular_mass = mat4f::zero();
    zero_impulses(constraint);
    return constraint;
}

static Quatf rotation_of_axes_xy(Vec3f axis_x, Vec3f axis_y) {
    const Vec3f axis_z = vec3f::cross(axis_x, axis_y);
    return quatf::normalize(quatf::from_mat4(mat4f::make_columns({axis_x.v}, {axis_y.v}, {axis_z.v}, vec4f::make(0.0f, 0.0f, 0.0f, 1.0f))));
}

/** reset constraint state for pooling reuse */
static void reset_constraint(FixedConstraint &constraint) {
    constraint.base.enabled = true;
    constraint.base.sleeping = false;
    constraint.base.pooled = false;
    zero_impulses(constraint);
}

ConstraintId create(World &world, RigidBody *body_a, RigidBody *body_b,
                    const FixedConstraintSettings &settings) {
    Constraints &constraints = world.constraints;
    TUMBLE_ASSERT(is_body_live(world.bodies, body_a->index) && world.bodies.pool[body_a->index] == body_a);
    TUMBLE_ASSERT(is_body_live(world.bodies, body_b->index) && world.bodies.pool[body_b->index] == body_b);
    Constraints::Pool &pool = constraints::ensure_pool(constraints, ConstraintType::FIXED);

    const uint32_t index = constraints::allocate_index(pool);
    if (index == ~0u) return constraint_id::INVALID_CONSTRAINT_ID;
    const uint32_t sequence = constraints::next_sequence(pool, index);
    FixedConstraint &constraint = *reinterpret_cast<FixedConstraint *>(constraints::base_at(pool, index));
    constraint = make_fixed_constraint();
    reset_constraint(constraint);

    constraint.base.id = constraint_id::ser(index, ConstraintType::FIXED, sequence);
    constraint.base.index = index;
    constraint.base.sequence = sequence;

    constraint.base.num_velocity_steps_override = settings.num_velocity_steps_override;
    constraint.base.num_position_steps_override = settings.num_position_steps_override;

    constraint.base.body_index_a = body_a->index;
    constraint.base.body_index_b = body_b->index;

    // normalize axes
    const Vec3f axis_x1 = vec3f::normalize(settings.axis_x_a);
    const Vec3f axis_y1 = vec3f::normalize(settings.axis_y_a);
    const Vec3f axis_x2 = vec3f::normalize(settings.axis_x_b);
    const Vec3f axis_y2 = vec3f::normalize(settings.axis_y_b);

    const Quatf frame1 = rotation_of_axes_xy(axis_x1, axis_y1);
    const Quatf frame2 = rotation_of_axes_xy(axis_x2, axis_y2);

    if (settings.space == ConstraintSpace::WORLD) {
        const Quatf inv_quat_a = quatf::conjugate(body_a->quaternion);
        const Quatf inv_quat_b = quatf::conjugate(body_b->quaternion);

        if (settings.auto_detect_point) {
            // if either body is static, anchor on the other body's center of mass.
            // otherwise weight the anchor towards the lighter body (higher inv mass = more influence)
            const float inv_m1 = body_a->motion_properties.inv_mass;
            const float inv_m2 = body_b->motion_properties.inv_mass;
            const float total_inv_mass = inv_m1 + inv_m2;

            const Vec3f center_of_mass_a = body_a->center_of_mass_position;
            const Vec3f center_of_mass_b = body_b->center_of_mass_position;
            Vec3f anchor;
            if (body_a->motion_type == MotionType::STATIC) {
                anchor = center_of_mass_b;
            } else if (body_b->motion_type == MotionType::STATIC) {
                anchor = center_of_mass_a;
            } else if (total_inv_mass > 0.0f) {
                anchor = vec3f::scale_and_add(vec3f::zero(), center_of_mass_a, inv_m1 / total_inv_mass);
                anchor = vec3f::scale_and_add(anchor, center_of_mass_b, inv_m2 / total_inv_mass);
            } else {
                // both infinite mass: body a's position
                anchor = center_of_mass_a;
            }

            constraint.local_space_position1 = vec3f::transform_quat(vec3f::subtract(anchor, center_of_mass_a), inv_quat_a);
            constraint.local_space_position2 = vec3f::transform_quat(vec3f::subtract(anchor, center_of_mass_b), inv_quat_b);
        } else {
            constraint.local_space_position1 = vec3f::transform_quat(vec3f::subtract(settings.point_a, body_a->center_of_mass_position), inv_quat_a);

            constraint.local_space_position2 = vec3f::transform_quat(vec3f::subtract(settings.point_b, body_b->center_of_mass_position), inv_quat_b);
        }

        constraint.local_space_frame1 = quatf::multiply(inv_quat_a, frame1);
        constraint.local_space_frame2 = quatf::multiply(inv_quat_b, frame2);
    } else {
        constraint.local_space_position1 = settings.point_a;
        constraint.local_space_position2 = settings.point_b;
        constraint.local_space_frame1 = frame1;
        constraint.local_space_frame2 = frame2;
    }

    // track constraint on both bodies
    const ConstraintId id = constraint.base.id;
    body_a->constraint_ids.push(id);
    if (body_a != body_b) body_b->constraint_ids.push(id);
    constraints::add_to_list(constraints, constraint.base);

    return id;
}

FixedConstraint *get(World &world, ConstraintId id) {
    if (constraint_id::type(id) != ConstraintType::FIXED) return nullptr;
    return reinterpret_cast<FixedConstraint *>(constraints::get(world.constraints, id));
}

void prepare(FixedConstraint &constraint, Bodies &bodies, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const RigidBody &body_a = *bodies.pool[base.body_index_a];
    const RigidBody &body_b = *bodies.pool[base.body_index_b];

    constraint.frame_a = quatf::multiply(body_a.quaternion, constraint.local_space_frame1);
    constraint.frame_b = quatf::multiply(body_b.quaternion, constraint.local_space_frame2);
    constraint.anchor_a = joint_solver::rotate(body_a.quaternion, constraint.local_space_position1);
    constraint.anchor_b = joint_solver::rotate(body_b.quaternion, constraint.local_space_position2);
    constraint.delta_center = vec3f::subtract(body_b.center_of_mass_position, body_a.center_of_mass_position);

    constraint.angular_mass = mat4f::zero();
    if (!base.fixed_rotation) mat4f::invert3x3(constraint.angular_mass, mat4f::add(base.inv_inertia_a, base.inv_inertia_b));

    if (!context.warm_starting) {
        zero_impulses(constraint);
    } else if (base.fixed_rotation) {
        constraint.angular_impulse = vec3f::zero();
    }
}

void warm_start(FixedConstraint &constraint, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);
    const Vec3f r_a = joint_solver::rotate(joint_solver::delta(context, base.body_a).rotation, constraint.anchor_a);
    const Vec3f r_b = joint_solver::rotate(joint_solver::delta(context, base.body_b).rotation, constraint.anchor_b);

    v.linear_a = vec3f::scale_and_add(v.linear_a, constraint.linear_impulse, -base.inv_mass_a);
    v.angular_a = vec3f::subtract(
        v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::add(vec3f::cross(r_a, constraint.linear_impulse), constraint.angular_impulse)));
    v.linear_b = vec3f::scale_and_add(v.linear_b, constraint.linear_impulse, base.inv_mass_b);
    v.angular_b = vec3f::add(
        v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::add(vec3f::cross(r_b, constraint.linear_impulse), constraint.angular_impulse)));
    joint_solver::store_velocities(base.body_a, base.body_b, v);
}

static Vec3f delta_rotation_to(Quatf q, Quatf target) {
    const Quatf s = quatf::dot(q, target) < 0.0f ? quatf::scale(q, -1.0f) : q;
    const Quatf difference = {v4f::sub(target.v, s.v)};
    return vec3f::scale(quatf::xyz(quatf::multiply(difference, quatf::conjugate(s))), 2.0f);
}

void solve(FixedConstraint &constraint, const JointContext &context, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    const SolverDelta &delta_a = joint_solver::delta(context, base.body_a);
    const SolverDelta &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);

    const Quatf quat_a = quatf::multiply(delta_a.rotation, constraint.frame_a);
    Quatf quat_b = quatf::multiply(delta_b.rotation, constraint.frame_b);
    if (quatf::dot(quat_a, quat_b) < 0.0f) quat_b = quatf::scale(quat_b, -1.0f);
    const Quatf relative = joint_solver::inverse_multiply(quat_a, quat_b);

    if (!base.fixed_rotation) {
        Vec3f bias = vec3f::zero();
        float mass_scale = 1.0f;
        float impulse_scale = 0.0f;
        if (use_bias) {
            const Vec3f c = vec3f::negate(joint_solver::rotate(quat_a, delta_rotation_to(relative, quatf::identity())));
            bias = vec3f::scale(c, base.softness.bias_rate);
            mass_scale = base.softness.mass_scale;
            impulse_scale = base.softness.impulse_scale;
        }

        const Vec3f cdot = vec3f::subtract(v.angular_b, v.angular_a);
        const Vec3f impulse = vec3f::subtract(vec3f::scale(mat4f::multiply3x3_vec(constraint.angular_mass, vec3f::add(cdot, bias)), -mass_scale),
                                              vec3f::scale(constraint.angular_impulse, impulse_scale));
        constraint.angular_impulse = vec3f::add(constraint.angular_impulse, impulse);

        v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, impulse));
        v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, impulse));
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

void notify_shape_changed(FixedConstraint &constraint, BodyId body_id, Vec3f delta_com) {
    // separate tests, not an else-if: a constraint between a body and itself moves both points
    const uint32_t body_index = body_id::index(body_id);
    if (constraint.base.body_index_a == body_index)
        constraint.local_space_position1 = vec3f::subtract(constraint.local_space_position1, delta_com);
    if (constraint.base.body_index_b == body_index)
        constraint.local_space_position2 = vec3f::subtract(constraint.local_space_position2, delta_com);
}

void reset_warm_start(FixedConstraint &constraint) { zero_impulses(constraint); }

void get_iteration_overrides(Constraints::IterationOverrides &out, const FixedConstraint &constraint) {
    out.velocity = constraint.base.num_velocity_steps_override;
    out.position = constraint.base.num_position_steps_override;
}

Vec3f get_total_lambda_position(const FixedConstraint &constraint) { return constraint.linear_impulse; }

Vec3f get_total_lambda_rotation(const FixedConstraint &constraint) { return constraint.angular_impulse; }

}  // namespace fixed_constraint

TUMBLE_NAMESPACE_END
