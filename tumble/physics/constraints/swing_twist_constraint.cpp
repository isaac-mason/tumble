#include "tumble/physics/constraints/swing_twist_constraint.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/math/vec4f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/constraints/joint_rows.h"
#include "tumble/physics/world.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace swing_twist_constraint {


[[maybe_unused]] static bool is_body_live(const Bodies &bodies, uint32_t index) {
    return index < bodies.pool.length && bodies.pool[index] != nullptr && bodies.sequences[index] != bodies::SLOT_FREE;
}

static void zero_motor_impulses(SwingTwistConstraint &constraint, uint32_t first, uint32_t last) {
    for (uint32_t i = first; i <= last; i++) {
        constraint.drive_impulses[i] = 0.0f;
        constraint.motor_impulses[i] = 0.0f;
    }
}

static void zero_impulses(SwingTwistConstraint &constraint) {
    constraint.linear_impulse = vec3f::zero();
    zero_motor_impulses(constraint, 0, 2);
    swing_twist_constraint_part::zero_impulses(constraint.limit_rows);
}

static SwingTwistConstraint make_swing_twist_constraint() {
    SwingTwistConstraint constraint = {};
    constraint.base = constraints::make_constraint_base();
    constraint.constraint_to_body1 = quatf::identity();
    constraint.constraint_to_body2 = quatf::identity();
    constraint.local_space_frame1 = quatf::identity();
    constraint.local_space_frame2 = quatf::identity();
    constraint.swing_type = SwingType::CONE;
    constraint.swing_motor_state = MotorState::OFF;
    constraint.twist_motor_state = MotorState::OFF;
    constraint.target_orientation = quatf::identity();
    constraint.swing_motor_settings = motor_settings::create();
    constraint.twist_motor_settings = motor_settings::create();
    zero_impulses(constraint);
    return constraint;
}

static void reset_constraint(SwingTwistConstraint &constraint) {
    constraint.base.enabled = true;
    constraint.base.pooled = false;
    zero_impulses(constraint);
}

static SwingTwistConstraintPart limits_part(const SwingTwistConstraint &constraint) {
    SwingTwistConstraintPart part = swing_twist_constraint_part::create();
    part.swing_type = constraint.swing_type;
    swing_twist_constraint_part::set_limits(part, constraint.twist_min_angle, constraint.twist_max_angle, -constraint.plane_half_cone_angle,
                                            constraint.plane_half_cone_angle, -constraint.normal_half_cone_angle,
                                            constraint.normal_half_cone_angle);
    return part;
}

static void update_limits(SwingTwistConstraint &constraint) { constraint.rotation_flags = limits_part(constraint).rotation_flags; }

static Quatf constraint_to_body(Vec3f twist_axis, Vec3f plane_axis) {
    const Vec3f normal_axis = vec3f::cross(plane_axis, twist_axis);
    return quatf::from_mat4(mat4f::make_columns({twist_axis.v}, {normal_axis.v}, {plane_axis.v}, vec4f::make(0.0f, 0.0f, 0.0f, 1.0f)));
}

ConstraintId create(World &world, BodyId body_id_a, BodyId body_id_b,
                    const SwingTwistConstraintSettings &settings) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    Constraints &constraints = world.constraints;
    RigidBody *body_a = bodies::get(world.bodies, body_id_a);
    RigidBody *body_b = bodies::get(world.bodies, body_id_b);
    TUMBLE_ASSERT(body_a != nullptr && body_b != nullptr);
    if (body_a == nullptr || body_b == nullptr) return constraint_id::INVALID_CONSTRAINT_ID;
    Constraints::Pool &pool = constraints::ensure_pool(constraints, ConstraintType::SWING_TWIST);

    const uint32_t index = constraints::allocate_index(pool);
    if (index == ~0u) return constraint_id::INVALID_CONSTRAINT_ID;
    const uint32_t sequence = constraints::next_sequence(pool, index);
    SwingTwistConstraint &constraint = *reinterpret_cast<SwingTwistConstraint *>(constraints::base_at(pool, index));
    constraint = make_swing_twist_constraint();
    reset_constraint(constraint);

    constraint.base.id = constraint_id::ser(index, ConstraintType::SWING_TWIST, sequence);
    constraint.base.index = index;
    constraint.base.sequence = sequence;

    constraints::apply_settings(constraint.base, settings);

    constraint.base.body_index_a = body_a->index;
    constraint.base.body_index_b = body_b->index;

    const Vec3f twist_axis1 = vec3f::normalize(settings.twist_axis_a);
    const Vec3f twist_axis2 = vec3f::normalize(settings.twist_axis_b);
    const Vec3f plane_axis1 = vec3f::normalize(settings.plane_axis_a);
    const Vec3f plane_axis2 = vec3f::normalize(settings.plane_axis_b);

    constraint.constraint_to_body1 = constraint_to_body(twist_axis1, plane_axis1);
    constraint.constraint_to_body2 = constraint_to_body(twist_axis2, plane_axis2);

    if (settings.space == ConstraintSpace::WORLD) {
        const Quatf inv_quat_a = quatf::conjugate(bodies::sim(world.bodies, *body_a).quaternion);
        const Quatf inv_quat_b = quatf::conjugate(bodies::sim(world.bodies, *body_b).quaternion);

        constraint.local_space_position1 = vec3f::transform_quat(vec3f::subtract(settings.point_a, bodies::sim(world.bodies, *body_a).center_of_mass_position), inv_quat_a);
        constraint.local_space_position2 = vec3f::transform_quat(vec3f::subtract(settings.point_b, bodies::sim(world.bodies, *body_b).center_of_mass_position), inv_quat_b);

        constraint.constraint_to_body1 = quatf::multiply(inv_quat_a, constraint.constraint_to_body1);
        constraint.constraint_to_body2 = quatf::multiply(inv_quat_b, constraint.constraint_to_body2);
    } else {
        constraint.local_space_position1 = settings.point_a;
        constraint.local_space_position2 = settings.point_b;
    }
    const Quatf onto_z = swing_twist_constraint_part::twist_axis_onto_z();
    constraint.local_space_frame1 = quatf::normalize(quatf::multiply(constraint.constraint_to_body1, onto_z));
    constraint.local_space_frame2 = quatf::normalize(quatf::multiply(constraint.constraint_to_body2, onto_z));

    constraint.normal_half_cone_angle = settings.normal_half_cone_angle;
    constraint.plane_half_cone_angle = settings.plane_half_cone_angle;
    constraint.twist_min_angle = settings.twist_min_angle;
    constraint.twist_max_angle = settings.twist_max_angle;
    constraint.swing_type = settings.swing_type;
    update_limits(constraint);

    constraint.max_friction_torque = settings.max_friction_torque;

    constraint.swing_motor_state = MotorState::OFF;
    constraint.twist_motor_state = MotorState::OFF;
    constraint.target_angular_velocity = vec3f::zero();
    constraint.target_orientation = quatf::identity();
    constraint.swing_motor_settings = settings.swing_motor_settings;
    constraint.twist_motor_settings = settings.twist_motor_settings;

    constraints::link(world, constraint.base, *body_a, *body_b);
    return constraint.base.id;
}

SwingTwistConstraint *get(World &world, ConstraintId id) {
    if (constraint_id::type(id) != ConstraintType::SWING_TWIST) return nullptr;
    return reinterpret_cast<SwingTwistConstraint *>(constraints::get(world.constraints, id));
}

void set_normal_half_cone_angle(SwingTwistConstraint &constraint, float angle) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.normal_half_cone_angle = angle;
    update_limits(constraint);
}

void set_plane_half_cone_angle(SwingTwistConstraint &constraint, float angle) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.plane_half_cone_angle = angle;
    update_limits(constraint);
}

void set_twist_min_angle(SwingTwistConstraint &constraint, float angle) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.twist_min_angle = angle;
    update_limits(constraint);
}

void set_twist_max_angle(SwingTwistConstraint &constraint, float angle) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.twist_max_angle = angle;
    update_limits(constraint);
}

void set_max_friction_torque(SwingTwistConstraint &constraint, float torque) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.max_friction_torque = torque;
}

void set_swing_motor_state(SwingTwistConstraint &constraint, MotorState state) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    TUMBLE_ASSERT(state == MotorState::OFF || motor_settings::is_valid(constraint.swing_motor_settings));
    if (constraint.swing_motor_state != state) {
        constraint.swing_motor_state = state;
        zero_motor_impulses(constraint, 1, 2);
    }
}

void set_twist_motor_state(SwingTwistConstraint &constraint, MotorState state) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    TUMBLE_ASSERT(state == MotorState::OFF || motor_settings::is_valid(constraint.twist_motor_settings));
    if (constraint.twist_motor_state != state) {
        constraint.twist_motor_state = state;
        zero_motor_impulses(constraint, 0, 0);
    }
}

void set_target_angular_velocity_cs(SwingTwistConstraint &constraint, Vec3f velocity) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.target_angular_velocity = velocity;
}

void set_target_orientation_cs(SwingTwistConstraint &constraint, Quatf orientation) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    Quatf q_swing;
    Quatf q_twist;
    swing_twist_constraint_part::get_swing_twist(q_swing, q_twist, orientation);
    const uint32_t clamped_axis = swing_twist_constraint_part::clamp_swing_twist(limits_part(constraint), q_swing, q_twist);

    constraint.target_orientation = clamped_axis != 0 ? quatf::multiply(q_swing, q_twist) : orientation;
}

void set_target_orientation_bs(SwingTwistConstraint &constraint, Quatf orientation) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    set_target_orientation_cs(
        constraint, quatf::multiply(quatf::multiply(quatf::conjugate(constraint.constraint_to_body1), orientation), constraint.constraint_to_body2));
}

Quatf get_rotation_in_constraint_space(const SwingTwistConstraint &constraint, const Bodies &bodies) {
    const RigidBody &body_a = *bodies.pool[constraint.base.body_index_a];
    const RigidBody &body_b = *bodies.pool[constraint.base.body_index_b];

    const Quatf q1 = quatf::multiply(bodies::sim(bodies, body_a).quaternion, constraint.constraint_to_body1);
    const Quatf q2 = quatf::multiply(bodies::sim(bodies, body_b).quaternion, constraint.constraint_to_body2);
    return quatf::multiply(quatf::conjugate(q1), q2);
}

static SwingTwistLimits limits_of(const SwingTwistConstraint &constraint) {
    return swing_twist_constraint_part::make_limits(constraint.rotation_flags, constraint.swing_type, constraint.twist_min_angle, constraint.twist_max_angle,
                                                    -constraint.plane_half_cone_angle, constraint.plane_half_cone_angle,
                                                    -constraint.normal_half_cone_angle, constraint.normal_half_cone_angle);
}

static MotorState motor_state(const SwingTwistConstraint &constraint, uint32_t motor_axis) {
    return motor_axis == 0 ? constraint.twist_motor_state : constraint.swing_motor_state;
}

static const MotorSettings &motor_settings_of(const SwingTwistConstraint &constraint, uint32_t motor_axis) {
    return motor_axis == 0 ? constraint.twist_motor_settings : constraint.swing_motor_settings;
}

static bool drives_position(const SwingTwistConstraint &constraint, uint32_t motor_axis) {
    const MotorState state = motor_state(constraint, motor_axis);
    return (state == MotorState::POSITION || state == MotorState::POSITION_AND_VELOCITY) &&
           joint_solver::has_spring(motor_settings_of(constraint, motor_axis).spring);
}

static bool has_motor_row(const SwingTwistConstraint &constraint, uint32_t motor_axis) {
    const MotorState state = motor_state(constraint, motor_axis);
    return state == MotorState::VELOCITY || (state == MotorState::OFF && constraint.max_friction_torque > 0.0f);
}

static bool has_angular_rows(const SwingTwistConstraint &constraint) {
    for (uint32_t i = 0; i < 3; i++) {
        if (drives_position(constraint, i) || has_motor_row(constraint, i)) return true;
    }
    const SwingTwistLimits limits = limits_of(constraint);
    return limits.twist || limits.swing != SwingRows::NONE;
}

static Vec3f frame_axis_of_motor(uint32_t motor_axis) {
    return motor_axis == 0 ? vec3f::axis_z() : (motor_axis == 1 ? vec3f::axis_x() : vec3f::axis_y());
}

static Quatf target_in_frame(const SwingTwistConstraint &constraint) {
    const Quatf onto_z = swing_twist_constraint_part::twist_axis_onto_z();
    return quatf::multiply(quatf::multiply(quatf::conjugate(onto_z), constraint.target_orientation), onto_z);
}

void prepare(SwingTwistConstraint &constraint, Bodies &bodies, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const RigidBody &body_a = *bodies.pool[base.body_index_a];
    const RigidBody &body_b = *bodies.pool[base.body_index_b];

    constraint.frame_a = quatf::multiply(bodies::sim(bodies, body_a).quaternion, constraint.local_space_frame1);
    constraint.frame_b = quatf::multiply(bodies::sim(bodies, body_b).quaternion, constraint.local_space_frame2);
    constraint.anchor_a = joint_solver::rotate(bodies::sim(bodies, body_a).quaternion, constraint.local_space_position1);
    constraint.anchor_b = joint_solver::rotate(bodies::sim(bodies, body_b).quaternion, constraint.local_space_position2);
    constraint.delta_center = vec3f::subtract(bodies::sim(bodies, body_b).center_of_mass_position, bodies::sim(bodies, body_a).center_of_mass_position);

    const Mat4f inv_inertia_sum = mat4f::add(base.inv_inertia_a, base.inv_inertia_b);

    for (uint32_t i = 0; i < 3; i++) {
        const Vec3f axis = joint_solver::rotate(constraint.frame_b, frame_axis_of_motor(i));
        constraint.motor_axes[i] = axis;
        constraint.motor_masses[i] = joint_rows::angular_mass(inv_inertia_sum, axis);
        constraint.drive_softness[i] =
            drives_position(constraint, i)
                ? joint_solver::spring_softness(motor_settings_of(constraint, i).spring, constraint.motor_masses[i], context.substep_time)
                : Softness{0.0f, 0.0f, 0.0f};
        if (!drives_position(constraint, i)) constraint.drive_impulses[i] = 0.0f;
        if (!has_motor_row(constraint, i)) constraint.motor_impulses[i] = 0.0f;
    }

    swing_twist_constraint_part::prepare_rows(constraint.limit_rows, limits_of(constraint), constraint.frame_a, constraint.frame_b, inv_inertia_sum);

    if (!context.warm_starting) {
        zero_impulses(constraint);
    } else if (base.fixed_rotation) {
        zero_motor_impulses(constraint, 0, 2);
        swing_twist_constraint_part::zero_impulses(constraint.limit_rows);
    }
}

Vec3f get_linear_impulse(const SwingTwistConstraint &constraint) { return constraint.linear_impulse; }

Vec3f get_angular_impulse(const SwingTwistConstraint &constraint) {
    Vec3f impulse = swing_twist_constraint_part::accumulated_impulse(constraint.limit_rows);
    for (uint32_t i = 0; i < 3; i++) {
        impulse = vec3f::scale_and_add(impulse, constraint.motor_axes[i], constraint.drive_impulses[i] + constraint.motor_impulses[i]);
    }
    return impulse;
}

void warm_start(SwingTwistConstraint &constraint, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    JointVelocities v = joint_solver::load_velocities(context, base.body_a, base.body_b);
    const Vec3f r_a = joint_solver::rotate(joint_solver::delta(context, base.body_a).rotation, constraint.anchor_a);
    const Vec3f r_b = joint_solver::rotate(joint_solver::delta(context, base.body_b).rotation, constraint.anchor_b);

    const Vec3f angular_impulse = get_angular_impulse(constraint);

    v.linear_a = vec3f::scale_and_add(v.linear_a, constraint.linear_impulse, -base.inv_mass_a);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::add(vec3f::cross(r_a, constraint.linear_impulse), angular_impulse)));
    v.linear_b = vec3f::scale_and_add(v.linear_b, constraint.linear_impulse, base.inv_mass_b);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::add(vec3f::cross(r_b, constraint.linear_impulse), angular_impulse)));
    joint_solver::store_velocities(context, base.body_a, base.body_b, v);
}

void solve(SwingTwistConstraint &constraint, const JointContext &context, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    const BodyState &delta_a = joint_solver::delta(context, base.body_a);
    const BodyState &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(context, base.body_a, base.body_b);

    const Quatf quat_a = quatf::multiply(delta_a.rotation, constraint.frame_a);
    const Quatf quat_b = quatf::multiply(delta_b.rotation, constraint.frame_b);
    const Quatf relative = joint_solver::inverse_multiply(quat_a, quat_b);

    if (!base.fixed_rotation && has_angular_rows(constraint)) {
        AngularRows rows = joint_rows::angular_rows(base, v);
        const float target_velocities[3] = {vec3f::x(constraint.target_angular_velocity), vec3f::y(constraint.target_angular_velocity),
                                            vec3f::z(constraint.target_angular_velocity)};

        bool any_drive = false;
        for (uint32_t i = 0; i < 3; i++) any_drive = any_drive || drives_position(constraint, i);
        if (any_drive) {
            const Vec3f c = vec3f::negate(joint_solver::rotate(quat_a, joint_solver::delta_rotation_to(relative, target_in_frame(constraint))));
            for (uint32_t i = 0; i < 3; i++) {
                if (!drives_position(constraint, i)) continue;
                const Vec3f axis = constraint.motor_axes[i];
                const MotorSettings &settings = motor_settings_of(constraint, i);
                const float target_velocity = motor_state(constraint, i) == MotorState::POSITION_AND_VELOCITY ? target_velocities[i] : 0.0f;
                joint_rows::solve_angular_drive(rows, constraint.drive_impulses[i], axis, constraint.motor_masses[i], constraint.drive_softness[i],
                                                vec3f::dot(c, axis), target_velocity, settings.min_torque_limit * context.substep_time,
                                                settings.max_torque_limit * context.substep_time);
            }
        }

        for (uint32_t i = 0; i < 3; i++) {
            if (!has_motor_row(constraint, i)) continue;
            const MotorSettings &settings = motor_settings_of(constraint, i);
            const bool friction = motor_state(constraint, i) == MotorState::OFF;
            const float speed = friction ? 0.0f : target_velocities[i];
            const float lower = friction ? -constraint.max_friction_torque * context.substep_time : settings.min_torque_limit * context.substep_time;
            const float upper = friction ? constraint.max_friction_torque * context.substep_time : settings.max_torque_limit * context.substep_time;
            joint_rows::solve_angular_motor(rows, constraint.motor_impulses[i], constraint.motor_axes[i], constraint.motor_masses[i], speed, lower, upper);
        }

        swing_twist_constraint_part::solve_rows(constraint.limit_rows, rows, limits_of(constraint), relative, base.softness, use_bias,
                                                context.inv_substep_time);
        joint_rows::apply_angular_rows(v, base, rows);
    }

    {
        const Vec3f r_a = joint_solver::rotate(delta_a.rotation, constraint.anchor_a);
        const Vec3f r_b = joint_solver::rotate(delta_b.rotation, constraint.anchor_b);
        joint_rows::solve_point_lock(v, base, delta_a, delta_b, r_a, r_b, constraint.delta_center, constraint.linear_impulse, use_bias);
    }

    joint_solver::store_velocities(context, base.body_a, base.body_b, v);
}

void notify_shape_changed(SwingTwistConstraint &constraint, BodyId body_id, Vec3f delta_com) {
    const uint32_t body_index = body_id::index(body_id);
    if (constraint.base.body_index_a == body_index)
        constraint.local_space_position1 = vec3f::subtract(constraint.local_space_position1, delta_com);
    if (constraint.base.body_index_b == body_index)
        constraint.local_space_position2 = vec3f::subtract(constraint.local_space_position2, delta_com);
}

void reset_warm_start(SwingTwistConstraint &constraint) { zero_impulses(constraint); }

Vec3f get_total_lambda_position(const SwingTwistConstraint &constraint) { return constraint.linear_impulse; }

float get_total_lambda_twist(const SwingTwistConstraint &constraint) {
    return constraint.limit_rows.lower_twist_impulse - constraint.limit_rows.upper_twist_impulse;
}

static float swing_impulse_about(const SwingTwistConstraint &constraint, uint32_t frame_axis) {
    const SwingTwistRows &rows = constraint.limit_rows;
    const Vec3f axis = joint_solver::rotate(constraint.frame_a, frame_axis == 0 ? vec3f::axis_x() : vec3f::axis_y());
    return rows.lower_swing_impulses[frame_axis] - rows.upper_swing_impulses[frame_axis] - rows.swing_impulse * vec3f::dot(rows.swing_axis, axis);
}

float get_total_lambda_swing_y(const SwingTwistConstraint &constraint) { return swing_impulse_about(constraint, 0); }

float get_total_lambda_swing_z(const SwingTwistConstraint &constraint) { return swing_impulse_about(constraint, 1); }

Vec3f get_total_lambda_motor(const SwingTwistConstraint &constraint) {
    return vec3f::make(constraint.drive_impulses[0] + constraint.motor_impulses[0], constraint.drive_impulses[1] + constraint.motor_impulses[1],
                       constraint.drive_impulses[2] + constraint.motor_impulses[2]);
}

}  // namespace swing_twist_constraint

TUMBLE_NAMESPACE_END
