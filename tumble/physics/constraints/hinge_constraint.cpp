#include "tumble/physics/constraints/hinge_constraint.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/math/vec4f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/world.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace hinge_constraint {


[[maybe_unused]] static bool is_body_live(const Bodies &bodies, uint32_t index) {
    return index < bodies.pool.length && bodies.pool[index] != nullptr && bodies.sequences[index] != bodies::SLOT_FREE;
}

static void zero_impulses(HingeConstraint &constraint) {
    constraint.linear_impulse = vec3f::zero();
    constraint.perpendicular_impulse_x = 0.0f;
    constraint.perpendicular_impulse_y = 0.0f;
    constraint.drive_impulse = 0.0f;
    constraint.motor_impulse = 0.0f;
    constraint.lower_impulse = 0.0f;
    constraint.upper_impulse = 0.0f;
}

static HingeConstraint make_hinge_constraint() {
    HingeConstraint constraint = {};
    constraint.base = constraints::make_constraint_base();
    constraint.local_space_hinge_axis1 = vec3f::axis_y();
    constraint.local_space_hinge_axis2 = vec3f::axis_y();
    constraint.local_space_normal_axis1 = vec3f::axis_x();
    constraint.local_space_normal_axis2 = vec3f::axis_x();
    constraint.local_space_frame1 = quatf::identity();
    constraint.local_space_frame2 = quatf::identity();
    constraint.limits_min = -scalar::PI;
    constraint.limits_max = scalar::PI;
    constraint.limits_spring_settings = spring_settings::create();
    constraint.motor_state = MotorState::OFF;
    constraint.motor_settings = motor_settings::create();
    zero_impulses(constraint);
    return constraint;
}

static Quatf rotation_of_axes_xz(Vec3f normal_axis, Vec3f hinge_axis) {
    const Vec3f y = vec3f::cross(hinge_axis, normal_axis);
    return quatf::normalize(quatf::from_mat4(mat4f::make_columns({normal_axis.v}, {y.v}, {hinge_axis.v}, vec4f::make(0.0f, 0.0f, 0.0f, 1.0f))));
}

static void reset_constraint(HingeConstraint &constraint) {
    constraint.base.enabled = true;
    constraint.base.sleeping = false;
    constraint.base.pooled = false;
    zero_impulses(constraint);
}

ConstraintId create(World &world, RigidBody *body_a, RigidBody *body_b,
                    const HingeConstraintSettings &settings) {
    Constraints &constraints = world.constraints;
    TUMBLE_ASSERT(is_body_live(world.bodies, body_a->index) && world.bodies.pool[body_a->index] == body_a);
    TUMBLE_ASSERT(is_body_live(world.bodies, body_b->index) && world.bodies.pool[body_b->index] == body_b);
    Constraints::Pool &pool = constraints::ensure_pool(constraints, ConstraintType::HINGE);

    const uint32_t index = constraints::allocate_index(pool);
    if (index == ~0u) return constraint_id::INVALID_CONSTRAINT_ID;
    const uint32_t sequence = constraints::next_sequence(pool, index);
    HingeConstraint &constraint = *reinterpret_cast<HingeConstraint *>(constraints::base_at(pool, index));
    constraint = make_hinge_constraint();
    reset_constraint(constraint);

    constraint.base.id = constraint_id::ser(index, ConstraintType::HINGE, sequence);
    constraint.base.index = index;
    constraint.base.sequence = sequence;

    constraint.base.num_velocity_steps_override = settings.num_velocity_steps_override;
    constraint.base.num_position_steps_override = settings.num_position_steps_override;

    constraint.base.body_index_a = body_a->index;
    constraint.base.body_index_b = body_b->index;

    const Vec3f hinge_axis1 = vec3f::normalize(settings.hinge_axis_a);
    const Vec3f hinge_axis2 = vec3f::normalize(settings.hinge_axis_b);
    const Vec3f normal_axis1 = vec3f::normalize(settings.normal_axis_a);
    const Vec3f normal_axis2 = vec3f::normalize(settings.normal_axis_b);

    if (settings.space == ConstraintSpace::WORLD) {
        const Quatf inv_quat_a = quatf::conjugate(body_a->quaternion);
        const Quatf inv_quat_b = quatf::conjugate(body_b->quaternion);

        // transform positions to local space
        constraint.local_space_position1 = vec3f::transform_quat(vec3f::subtract(settings.point_a, body_a->center_of_mass_position), inv_quat_a);

        constraint.local_space_position2 = vec3f::transform_quat(vec3f::subtract(settings.point_b, body_b->center_of_mass_position), inv_quat_b);

        // transform axes to local space
        constraint.local_space_hinge_axis1 = vec3f::transform_quat(hinge_axis1, inv_quat_a);
        constraint.local_space_hinge_axis2 = vec3f::transform_quat(hinge_axis2, inv_quat_b);
        constraint.local_space_normal_axis1 = vec3f::transform_quat(normal_axis1, inv_quat_a);
        constraint.local_space_normal_axis2 = vec3f::transform_quat(normal_axis2, inv_quat_b);
    } else {
        constraint.local_space_position1 = settings.point_a;
        constraint.local_space_position2 = settings.point_b;
        constraint.local_space_hinge_axis1 = hinge_axis1;
        constraint.local_space_hinge_axis2 = hinge_axis2;
        constraint.local_space_normal_axis1 = normal_axis1;
        constraint.local_space_normal_axis2 = normal_axis2;
    }
    constraint.local_space_frame1 = rotation_of_axes_xz(constraint.local_space_normal_axis1, constraint.local_space_hinge_axis1);
    constraint.local_space_frame2 = rotation_of_axes_xz(constraint.local_space_normal_axis2, constraint.local_space_hinge_axis2);

    TUMBLE_ASSERT(settings.limits_min != settings.limits_max || settings.limits_spring_settings.frequency_or_stiffness > 0.0f);
    set_limits(constraint, settings.limits_min, settings.limits_max);
    constraint.limits_spring_settings = settings.limits_spring_settings;

    constraint.motor_state = MotorState::OFF;
    constraint.target_angular_velocity = 0.0f;
    constraint.target_angle = 0.0f;
    constraint.max_friction_torque = settings.max_friction_torque;
    constraint.motor_settings = settings.motor_settings;

    const ConstraintId id = constraint.base.id;
    body_a->constraint_ids.push(id);
    if (body_a != body_b) body_b->constraint_ids.push(id);
    constraints::add_to_list(constraints, constraint.base);

    return id;
}

HingeConstraint *get(World &world, ConstraintId id) {
    if (constraint_id::type(id) != ConstraintType::HINGE) return nullptr;
    return reinterpret_cast<HingeConstraint *>(constraints::get(world.constraints, id));
}

void set_limits(HingeConstraint &constraint, float min, float max) {
    TUMBLE_ASSERT(min <= 0.0f && min >= -scalar::PI);
    TUMBLE_ASSERT(max >= 0.0f && max <= scalar::PI);
    constraint.limits_min = min;
    constraint.limits_max = max;
    constraint.has_limits = min > -scalar::PI || max < scalar::PI;
}

void set_motor_state(HingeConstraint &constraint, MotorState state) {
    TUMBLE_ASSERT(state == MotorState::OFF || motor_settings::is_valid(constraint.motor_settings));
    constraint.motor_state = state;
}

void set_target_angular_velocity(HingeConstraint &constraint, float velocity) { constraint.target_angular_velocity = velocity; }

void set_target_angle(HingeConstraint &constraint, float angle) {
    constraint.target_angle =
        constraint.has_limits ? scalar::max(constraint.limits_min, scalar::min(constraint.limits_max, angle)) : angle;
}

float get_current_angle(const HingeConstraint &constraint) { return constraint.theta; }

static bool drives_position(const HingeConstraint &constraint) {
    if (constraint.motor_state == MotorState::POSITION) return spring_settings::has_stiffness(constraint.motor_settings.spring);
    return constraint.motor_state == MotorState::POSITION_AND_VELOCITY && spring_settings::has_stiffness_or_damping(constraint.motor_settings.spring);
}

static bool has_motor_row(const HingeConstraint &constraint) {
    return constraint.motor_state == MotorState::VELOCITY || (constraint.motor_state == MotorState::OFF && constraint.max_friction_torque > 0.0f);
}

static Quatf relative_rotation(Quatf frame_a, Quatf frame_b) {
    if (quatf::dot(frame_a, frame_b) < 0.0f) frame_b = quatf::scale(frame_b, -1.0f);
    return joint_solver::inverse_multiply(frame_a, frame_b);
}

static Vec3f perpendicular_axis(Quatf frame_a, Quatf relative, Vec3f axis) {
    const Vec3f relative_vector = quatf::xyz(relative);
    return vec3f::scale(joint_solver::rotate(frame_a, vec3f::add(vec3f::scale(axis, quatf::w(relative)), vec3f::cross(relative_vector, axis))), 0.5f);
}

void prepare(HingeConstraint &constraint, Bodies &bodies, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const RigidBody &body_a = *bodies.pool[base.body_index_a];
    const RigidBody &body_b = *bodies.pool[base.body_index_b];

    constraint.frame_a = quatf::multiply(body_a.quaternion, constraint.local_space_frame1);
    constraint.frame_b = quatf::multiply(body_b.quaternion, constraint.local_space_frame2);
    constraint.anchor_a = joint_solver::rotate(body_a.quaternion, constraint.local_space_position1);
    constraint.anchor_b = joint_solver::rotate(body_b.quaternion, constraint.local_space_position2);
    constraint.delta_center = vec3f::subtract(body_b.center_of_mass_position, body_a.center_of_mass_position);

    const Vec3f rotation_axis = joint_solver::rotate(constraint.frame_a, vec3f::axis_z());
    const float k = vec3f::dot(rotation_axis, mat4f::multiply3x3_vec(mat4f::add(base.inv_inertia_a, base.inv_inertia_b), rotation_axis));
    constraint.axial_mass = k > 0.0f ? 1.0f / k : 0.0f;
    constraint.rotation_axis = rotation_axis;

    const Quatf relative = relative_rotation(constraint.frame_a, constraint.frame_b);
    constraint.perpendicular_axis_x = perpendicular_axis(constraint.frame_a, relative, vec3f::axis_x());
    constraint.perpendicular_axis_y = perpendicular_axis(constraint.frame_a, relative, vec3f::axis_y());
    constraint.theta = joint_solver::twist_angle(relative);

    constraint.drive_softness = drives_position(constraint)
                                    ? joint_solver::spring_softness(constraint.motor_settings.spring, constraint.axial_mass, context.substep_time)
                                    : Softness{0.0f, 0.0f, 0.0f};
    constraint.limit_softness = joint_solver::has_spring(constraint.limits_spring_settings)
                                    ? joint_solver::spring_softness(constraint.limits_spring_settings, constraint.axial_mass, context.substep_time)
                                    : base.softness;

    if (!drives_position(constraint)) constraint.drive_impulse = 0.0f;
    if (!has_motor_row(constraint)) constraint.motor_impulse = 0.0f;
    if (!constraint.has_limits) {
        constraint.lower_impulse = 0.0f;
        constraint.upper_impulse = 0.0f;
    }

    if (!context.warm_starting) {
        zero_impulses(constraint);
    } else if (base.fixed_rotation) {
        const Vec3f linear_impulse = constraint.linear_impulse;
        zero_impulses(constraint);
        constraint.linear_impulse = linear_impulse;
    }
}

void warm_start(HingeConstraint &constraint, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);
    const Vec3f r_a = joint_solver::rotate(joint_solver::delta(context, base.body_a).rotation, constraint.anchor_a);
    const Vec3f r_b = joint_solver::rotate(joint_solver::delta(context, base.body_b).rotation, constraint.anchor_b);

    const float axial_impulse = constraint.drive_impulse + constraint.motor_impulse + constraint.lower_impulse - constraint.upper_impulse;
    Vec3f angular_impulse = vec3f::add(vec3f::scale(constraint.perpendicular_axis_x, constraint.perpendicular_impulse_x),
                                       vec3f::scale(constraint.perpendicular_axis_y, constraint.perpendicular_impulse_y));
    angular_impulse = vec3f::scale_and_add(angular_impulse, constraint.rotation_axis, axial_impulse);

    v.linear_a = vec3f::scale_and_add(v.linear_a, constraint.linear_impulse, -base.inv_mass_a);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::add(vec3f::cross(r_a, constraint.linear_impulse), angular_impulse)));
    v.linear_b = vec3f::scale_and_add(v.linear_b, constraint.linear_impulse, base.inv_mass_b);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::add(vec3f::cross(r_b, constraint.linear_impulse), angular_impulse)));
    joint_solver::store_velocities(base.body_a, base.body_b, v);
}

static float solve_limit(float &accumulated, float c, float cdot, float axial_mass, const Softness &softness, bool soft, float inv_substep_time) {
    float bias = 0.0f;
    float mass_scale = 1.0f;
    float impulse_scale = 0.0f;
    if (c > 0.0f) {
        bias = c * inv_substep_time;
    } else if (soft) {
        bias = softness.bias_rate * c;
        mass_scale = softness.mass_scale;
        impulse_scale = softness.impulse_scale;
    }
    const float old_impulse = accumulated;
    const float delta_impulse = scalar::max(-mass_scale * axial_mass * (cdot + bias) - impulse_scale * old_impulse, -old_impulse);
    accumulated = old_impulse + delta_impulse;
    return delta_impulse;
}

void solve(HingeConstraint &constraint, const JointContext &context, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    const SolverDelta &delta_a = joint_solver::delta(context, base.body_a);
    const SolverDelta &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);

    const Quatf quat_a = quatf::multiply(delta_a.rotation, constraint.frame_a);
    const Quatf relative = relative_rotation(quat_a, quatf::multiply(delta_b.rotation, constraint.frame_b));

    if (!base.fixed_rotation && (drives_position(constraint) || has_motor_row(constraint) || constraint.has_limits)) {
        const Vec3f axis = constraint.rotation_axis;
        const Vec3f g_a = mat4f::multiply3x3_vec(base.inv_inertia_a, axis);
        const Vec3f g_b = mat4f::multiply3x3_vec(base.inv_inertia_b, axis);
        const float k = vec3f::dot(axis, vec3f::add(g_a, g_b));
        float axial_cdot = vec3f::dot(vec3f::subtract(v.angular_b, v.angular_a), axis);
        float axial_impulse = 0.0f;
        const float min_impulse = constraint.motor_settings.min_torque_limit * context.substep_time;
        const float max_impulse = constraint.motor_settings.max_torque_limit * context.substep_time;

        if (drives_position(constraint)) {
            const float c = joint_solver::unwind_angle(joint_solver::twist_angle(relative) - constraint.target_angle);
            const float target_velocity = constraint.motor_state == MotorState::POSITION_AND_VELOCITY ? constraint.target_angular_velocity : 0.0f;
            const Softness &softness = constraint.drive_softness;
            const float old_impulse = constraint.drive_impulse;
            const float unclamped = old_impulse - softness.mass_scale * constraint.axial_mass * (axial_cdot - target_velocity + softness.bias_rate * c) -
                                    softness.impulse_scale * old_impulse;
            constraint.drive_impulse = scalar::min(scalar::max(unclamped, min_impulse), max_impulse);
            const float delta_impulse = constraint.drive_impulse - old_impulse;
            axial_cdot += k * delta_impulse;
            axial_impulse += delta_impulse;
        }

        if (has_motor_row(constraint)) {
            const bool friction = constraint.motor_state == MotorState::OFF;
            const float speed = friction ? 0.0f : constraint.target_angular_velocity;
            const float lower = friction ? -constraint.max_friction_torque * context.substep_time : min_impulse;
            const float upper = friction ? constraint.max_friction_torque * context.substep_time : max_impulse;
            const float old_impulse = constraint.motor_impulse;
            constraint.motor_impulse = scalar::min(scalar::max(old_impulse - constraint.axial_mass * (axial_cdot - speed), lower), upper);
            const float delta_impulse = constraint.motor_impulse - old_impulse;
            axial_cdot += k * delta_impulse;
            axial_impulse += delta_impulse;
        }

        if (constraint.has_limits) {
            const float angle = joint_solver::twist_angle(relative);
            const bool soft_limit = use_bias || joint_solver::has_spring(constraint.limits_spring_settings);
            const float lower = solve_limit(constraint.lower_impulse, angle - constraint.limits_min, axial_cdot, constraint.axial_mass,
                                            constraint.limit_softness, soft_limit, context.inv_substep_time);
            axial_cdot += k * lower;
            axial_impulse += lower;
            const float upper = solve_limit(constraint.upper_impulse, constraint.limits_max - angle, -axial_cdot, constraint.axial_mass,
                                            constraint.limit_softness, soft_limit, context.inv_substep_time);
            axial_impulse -= upper;
        }

        v.angular_a = vec3f::scale_and_add(v.angular_a, g_a, -axial_impulse);
        v.angular_b = vec3f::scale_and_add(v.angular_b, g_b, axial_impulse);
    }

    if (!base.fixed_rotation) {
        float bias_x = 0.0f;
        float bias_y = 0.0f;
        float mass_scale = 1.0f;
        float impulse_scale = 0.0f;
        if (use_bias) {
            bias_x = base.softness.bias_rate * quatf::x(relative);
            bias_y = base.softness.bias_rate * quatf::y(relative);
            mass_scale = base.softness.mass_scale;
            impulse_scale = base.softness.impulse_scale;
        }

        const Vec3f axis_x = perpendicular_axis(quat_a, relative, vec3f::axis_x());
        const Vec3f axis_y = perpendicular_axis(quat_a, relative, vec3f::axis_y());
        constraint.perpendicular_axis_x = axis_x;
        constraint.perpendicular_axis_y = axis_y;

        const Mat4f inv_inertia_sum = mat4f::add(base.inv_inertia_a, base.inv_inertia_b);
        const float kxx = vec3f::dot(axis_x, mat4f::multiply3x3_vec(inv_inertia_sum, axis_x));
        const float kyy = vec3f::dot(axis_y, mat4f::multiply3x3_vec(inv_inertia_sum, axis_y));
        const float kxy = vec3f::dot(axis_x, mat4f::multiply3x3_vec(inv_inertia_sum, axis_y));

        const Vec3f relative_angular = vec3f::subtract(v.angular_b, v.angular_a);
        const joint_solver::Vec2Solve solution =
            joint_solver::solve2(kxx, kxy, kyy, vec3f::dot(relative_angular, axis_x) + bias_x, vec3f::dot(relative_angular, axis_y) + bias_y);
        const float delta_x = -mass_scale * solution.x - impulse_scale * constraint.perpendicular_impulse_x;
        const float delta_y = -mass_scale * solution.y - impulse_scale * constraint.perpendicular_impulse_y;
        constraint.perpendicular_impulse_x += delta_x;
        constraint.perpendicular_impulse_y += delta_y;

        const Vec3f angular_impulse = vec3f::add(vec3f::scale(axis_x, delta_x), vec3f::scale(axis_y, delta_y));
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

void notify_shape_changed(HingeConstraint &constraint, BodyId body_id, Vec3f delta_com) {
    // separate tests, not an else-if: a constraint between a body and itself moves both points
    const uint32_t body_index = body_id::index(body_id);
    if (constraint.base.body_index_a == body_index)
        constraint.local_space_position1 = vec3f::subtract(constraint.local_space_position1, delta_com);
    if (constraint.base.body_index_b == body_index)
        constraint.local_space_position2 = vec3f::subtract(constraint.local_space_position2, delta_com);
}

void reset_warm_start(HingeConstraint &constraint) { zero_impulses(constraint); }

void get_iteration_overrides(Constraints::IterationOverrides &out, const HingeConstraint &constraint) {
    out.velocity = constraint.base.num_velocity_steps_override;
    out.position = constraint.base.num_position_steps_override;
}

}  // namespace hinge_constraint

TUMBLE_NAMESPACE_END
