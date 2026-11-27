#include "tumble/physics/constraints/swing_twist_constraint.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/math/vec4f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/world.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace swing_twist_constraint {


[[maybe_unused]] static bool is_body_live(const Bodies &bodies, uint32_t index) {
    return index < bodies.pool.length && bodies.pool[index] != nullptr && bodies.sequences[index] != bodies::SLOT_FREE;
}

enum class SwingRows : uint32_t {
    NONE = 0,
    CONE = 1,
    PYRAMID = 2,
};

static void zero_motor_impulses(SwingTwistConstraint &constraint, uint32_t first, uint32_t last) {
    for (uint32_t i = first; i <= last; i++) {
        constraint.drive_impulses[i] = 0.0f;
        constraint.motor_impulses[i] = 0.0f;
    }
}

static void zero_limit_impulses(SwingTwistConstraint &constraint) {
    constraint.lower_twist_impulse = 0.0f;
    constraint.upper_twist_impulse = 0.0f;
    constraint.swing_impulse = 0.0f;
    for (uint32_t k = 0; k < 2; k++) {
        constraint.lower_swing_impulses[k] = 0.0f;
        constraint.upper_swing_impulses[k] = 0.0f;
    }
}

static void zero_impulses(SwingTwistConstraint &constraint) {
    constraint.linear_impulse = vec3f::zero();
    zero_motor_impulses(constraint, 0, 2);
    zero_limit_impulses(constraint);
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
    constraint.base.sleeping = false;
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

static Quatf twist_axis_onto_z() { return quatf::make(0.5f, 0.5f, 0.5f, 0.5f); }

ConstraintId create(World &world, RigidBody *body_a, RigidBody *body_b,
                    const SwingTwistConstraintSettings &settings) {
    Constraints &constraints = world.constraints;
    TUMBLE_ASSERT(is_body_live(world.bodies, body_a->index) && world.bodies.pool[body_a->index] == body_a);
    TUMBLE_ASSERT(is_body_live(world.bodies, body_b->index) && world.bodies.pool[body_b->index] == body_b);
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

    constraint.base.num_velocity_steps_override = settings.num_velocity_steps_override;
    constraint.base.num_position_steps_override = settings.num_position_steps_override;

    constraint.base.body_index_a = body_a->index;
    constraint.base.body_index_b = body_b->index;

    const Vec3f twist_axis1 = vec3f::normalize(settings.twist_axis_a);
    const Vec3f twist_axis2 = vec3f::normalize(settings.twist_axis_b);
    const Vec3f plane_axis1 = vec3f::normalize(settings.plane_axis_a);
    const Vec3f plane_axis2 = vec3f::normalize(settings.plane_axis_b);

    constraint.constraint_to_body1 = constraint_to_body(twist_axis1, plane_axis1);
    constraint.constraint_to_body2 = constraint_to_body(twist_axis2, plane_axis2);

    if (settings.space == ConstraintSpace::WORLD) {
        const Quatf inv_quat_a = quatf::conjugate(body_a->quaternion);
        const Quatf inv_quat_b = quatf::conjugate(body_b->quaternion);

        constraint.local_space_position1 = vec3f::transform_quat(vec3f::subtract(settings.point_a, body_a->center_of_mass_position), inv_quat_a);
        constraint.local_space_position2 = vec3f::transform_quat(vec3f::subtract(settings.point_b, body_b->center_of_mass_position), inv_quat_b);

        constraint.constraint_to_body1 = quatf::multiply(inv_quat_a, constraint.constraint_to_body1);
        constraint.constraint_to_body2 = quatf::multiply(inv_quat_b, constraint.constraint_to_body2);
    } else {
        constraint.local_space_position1 = settings.point_a;
        constraint.local_space_position2 = settings.point_b;
    }
    constraint.local_space_frame1 = quatf::normalize(quatf::multiply(constraint.constraint_to_body1, twist_axis_onto_z()));
    constraint.local_space_frame2 = quatf::normalize(quatf::multiply(constraint.constraint_to_body2, twist_axis_onto_z()));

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

    const ConstraintId id = constraint.base.id;
    body_a->constraint_ids.push(id);
    if (body_a != body_b) body_b->constraint_ids.push(id);
    constraints::add_to_list(constraints, constraint.base);

    return id;
}

SwingTwistConstraint *get(World &world, ConstraintId id) {
    if (constraint_id::type(id) != ConstraintType::SWING_TWIST) return nullptr;
    return reinterpret_cast<SwingTwistConstraint *>(constraints::get(world.constraints, id));
}

void set_normal_half_cone_angle(SwingTwistConstraint &constraint, float angle) {
    constraint.normal_half_cone_angle = angle;
    update_limits(constraint);
}

void set_plane_half_cone_angle(SwingTwistConstraint &constraint, float angle) {
    constraint.plane_half_cone_angle = angle;
    update_limits(constraint);
}

void set_twist_min_angle(SwingTwistConstraint &constraint, float angle) {
    constraint.twist_min_angle = angle;
    update_limits(constraint);
}

void set_twist_max_angle(SwingTwistConstraint &constraint, float angle) {
    constraint.twist_max_angle = angle;
    update_limits(constraint);
}

void set_max_friction_torque(SwingTwistConstraint &constraint, float torque) { constraint.max_friction_torque = torque; }

void set_swing_motor_state(SwingTwistConstraint &constraint, MotorState state) {
    TUMBLE_ASSERT(state == MotorState::OFF || motor_settings::is_valid(constraint.swing_motor_settings));
    if (constraint.swing_motor_state != state) {
        constraint.swing_motor_state = state;
        zero_motor_impulses(constraint, 1, 2);
    }
}

void set_twist_motor_state(SwingTwistConstraint &constraint, MotorState state) {
    TUMBLE_ASSERT(state == MotorState::OFF || motor_settings::is_valid(constraint.twist_motor_settings));
    if (constraint.twist_motor_state != state) {
        constraint.twist_motor_state = state;
        zero_motor_impulses(constraint, 0, 0);
    }
}

void set_target_angular_velocity_cs(SwingTwistConstraint &constraint, Vec3f velocity) { constraint.target_angular_velocity = velocity; }

void set_target_orientation_cs(SwingTwistConstraint &constraint, Quatf orientation) {
    Quatf q_swing;
    Quatf q_twist;
    swing_twist_constraint_part::get_swing_twist(q_swing, q_twist, orientation);
    const uint32_t clamped_axis = swing_twist_constraint_part::clamp_swing_twist(limits_part(constraint), q_swing, q_twist);

    constraint.target_orientation = clamped_axis != 0 ? quatf::multiply(q_swing, q_twist) : orientation;
}

void set_target_orientation_bs(SwingTwistConstraint &constraint, Quatf orientation) {
    set_target_orientation_cs(
        constraint, quatf::multiply(quatf::multiply(quatf::conjugate(constraint.constraint_to_body1), orientation), constraint.constraint_to_body2));
}

Quatf get_rotation_in_constraint_space(const SwingTwistConstraint &constraint, const Bodies &bodies) {
    const RigidBody &body_a = *bodies.pool[constraint.base.body_index_a];
    const RigidBody &body_b = *bodies.pool[constraint.base.body_index_b];

    const Quatf q1 = quatf::multiply(body_a.quaternion, constraint.constraint_to_body1);
    const Quatf q2 = quatf::multiply(body_b.quaternion, constraint.constraint_to_body2);
    return quatf::multiply(quatf::conjugate(q1), q2);
}

static bool has_flag(const SwingTwistConstraint &constraint, uint32_t flag) { return (constraint.rotation_flags & flag) != 0; }

static bool has_twist_limit(const SwingTwistConstraint &constraint) {
    return !has_flag(constraint, SwingTwistConstraintPart::RotationFlags::TWIST_X_FREE);
}

static float lower_twist_angle(const SwingTwistConstraint &constraint) {
    return has_flag(constraint, SwingTwistConstraintPart::RotationFlags::TWIST_X_LOCKED) ? 0.0f : constraint.twist_min_angle;
}

static float upper_twist_angle(const SwingTwistConstraint &constraint) {
    return has_flag(constraint, SwingTwistConstraintPart::RotationFlags::TWIST_X_LOCKED) ? 0.0f : constraint.twist_max_angle;
}

static uint32_t swing_locked_flag(uint32_t frame_axis) {
    return frame_axis == 0 ? SwingTwistConstraintPart::RotationFlags::SWING_Y_LOCKED : SwingTwistConstraintPart::RotationFlags::SWING_Z_LOCKED;
}

static uint32_t swing_free_flag(uint32_t frame_axis) {
    return frame_axis == 0 ? SwingTwistConstraintPart::RotationFlags::SWING_Y_FREE : SwingTwistConstraintPart::RotationFlags::SWING_Z_FREE;
}

static SwingRows swing_rows(const SwingTwistConstraint &constraint) {
    if ((constraint.rotation_flags & SwingTwistConstraintPart::RotationFlags::SWING_YZ_FREE) == SwingTwistConstraintPart::RotationFlags::SWING_YZ_FREE)
        return SwingRows::NONE;
    if (constraint.swing_type == SwingType::PYRAMID || has_flag(constraint, swing_locked_flag(0)) || has_flag(constraint, swing_locked_flag(1)))
        return SwingRows::PYRAMID;
    return SwingRows::CONE;
}

static bool has_pyramid_row(const SwingTwistConstraint &constraint, uint32_t frame_axis) {
    return swing_rows(constraint) == SwingRows::PYRAMID && !has_flag(constraint, swing_free_flag(frame_axis));
}

static float swing_half_angle(const SwingTwistConstraint &constraint, uint32_t frame_axis) {
    if (has_flag(constraint, swing_locked_flag(frame_axis))) return 0.0f;
    return frame_axis == 0 ? constraint.plane_half_cone_angle : constraint.normal_half_cone_angle;
}

static bool is_circular_cone(const SwingTwistConstraint &constraint) {
    return constraint.plane_half_cone_angle == constraint.normal_half_cone_angle;
}

static float cone_margin(const SwingTwistConstraint &constraint, Quatf relative) {
    if (is_circular_cone(constraint)) return constraint.plane_half_cone_angle - joint_solver::swing_angle(relative);
    return swing_twist_constraint_part::elliptical_cone_margin(relative, constraint.plane_half_cone_angle, constraint.normal_half_cone_angle).margin;
}

static SwingAngle pyramid_swing(Quatf relative, uint32_t frame_axis) {
    return frame_axis == 0 ? swing_twist_constraint_part::pyramid_swing_x(relative) : swing_twist_constraint_part::pyramid_swing_y(relative);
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
    return has_twist_limit(constraint) || swing_rows(constraint) != SwingRows::NONE;
}

static Vec3f frame_axis_of_motor(uint32_t motor_axis) {
    return motor_axis == 0 ? vec3f::axis_z() : (motor_axis == 1 ? vec3f::axis_x() : vec3f::axis_y());
}

static Vec3f normalize_or_zero(Vec3f v) {
    const float squared = vec3f::squared_length(v);
    return squared > 1000.0f * scalar::FLOAT_MIN_NORMAL ? vec3f::scale(v, 1.0f / scalar::sqrt(squared)) : vec3f::zero();
}

static float effective_mass(const Mat4f &inv_inertia_sum, Vec3f axis) {
    const float k = vec3f::dot(axis, mat4f::multiply3x3_vec(inv_inertia_sum, axis));
    return k > 0.0f ? 1.0f / k : 0.0f;
}

static Quatf target_in_frame(const SwingTwistConstraint &constraint) {
    return quatf::multiply(quatf::multiply(quatf::conjugate(twist_axis_onto_z()), constraint.target_orientation), twist_axis_onto_z());
}

static Vec3f delta_rotation(Quatf q, Quatf target) {
    if (quatf::dot(q, target) < 0.0f) q = quatf::scale(q, -1.0f);
    const Quatf difference = quatf::make(quatf::x(target) - quatf::x(q), quatf::y(target) - quatf::y(q), quatf::z(target) - quatf::z(q),
                                         quatf::w(target) - quatf::w(q));
    return vec3f::scale(quatf::xyz(quatf::multiply(difference, quatf::conjugate(q))), 2.0f);
}

void prepare(SwingTwistConstraint &constraint, Bodies &bodies, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const RigidBody &body_a = *bodies.pool[base.body_index_a];
    const RigidBody &body_b = *bodies.pool[base.body_index_b];

    constraint.frame_a = quatf::multiply(body_a.quaternion, constraint.local_space_frame1);
    constraint.frame_b = quatf::multiply(body_b.quaternion, constraint.local_space_frame2);
    constraint.anchor_a = joint_solver::rotate(body_a.quaternion, constraint.local_space_position1);
    constraint.anchor_b = joint_solver::rotate(body_b.quaternion, constraint.local_space_position2);
    constraint.delta_center = vec3f::subtract(body_b.center_of_mass_position, body_a.center_of_mass_position);

    const Mat4f inv_inertia_sum = mat4f::add(base.inv_inertia_a, base.inv_inertia_b);
    const Vec3f cone_axis = joint_solver::rotate(constraint.frame_a, vec3f::axis_z());
    const Vec3f twist_axis = joint_solver::rotate(constraint.frame_b, vec3f::axis_z());
    const Quatf relative = joint_solver::inverse_multiply(constraint.frame_a, constraint.frame_b);

    for (uint32_t i = 0; i < 3; i++) {
        const Vec3f axis = joint_solver::rotate(constraint.frame_b, frame_axis_of_motor(i));
        constraint.motor_axes[i] = axis;
        constraint.motor_masses[i] = effective_mass(inv_inertia_sum, axis);
        constraint.drive_softness[i] =
            drives_position(constraint, i)
                ? joint_solver::spring_softness(motor_settings_of(constraint, i).spring, constraint.motor_masses[i], context.substep_time)
                : Softness{0.0f, 0.0f, 0.0f};
        if (!drives_position(constraint, i)) constraint.drive_impulses[i] = 0.0f;
        if (!has_motor_row(constraint, i)) constraint.motor_impulses[i] = 0.0f;
    }

    if (has_twist_limit(constraint)) {
        const float x = quatf::x(relative);
        const float y = quatf::y(relative);
        const float z = quatf::z(relative);
        const float w = quatf::w(relative);
        const float twist_squared = z * z + w * w;
        const float tan_half_swing = twist_squared > 0.0f ? scalar::sqrt((x * x + y * y) / twist_squared) : 0.0f;
        const Vec3f swing_axis = normalize_or_zero(vec3f::cross(cone_axis, twist_axis));
        const Vec3f perpendicular_axis = vec3f::cross(swing_axis, cone_axis);
        constraint.twist_jacobian = vec3f::scale_and_add(cone_axis, perpendicular_axis, tan_half_swing);
        constraint.twist_mass = effective_mass(inv_inertia_sum, constraint.twist_jacobian);
    } else {
        constraint.lower_twist_impulse = 0.0f;
        constraint.upper_twist_impulse = 0.0f;
    }

    const SwingRows rows = swing_rows(constraint);
    if (rows == SwingRows::CONE) {
        constraint.swing_axis = is_circular_cone(constraint)
                                    ? swing_twist_constraint_part::cone_swing_axis(cone_axis, twist_axis)
                                    : joint_solver::rotate(constraint.frame_a, swing_twist_constraint_part::elliptical_cone_margin(
                                                                                   relative, constraint.plane_half_cone_angle,
                                                                                   constraint.normal_half_cone_angle)
                                                                                   .swing_axis);
        constraint.swing_mass = effective_mass(inv_inertia_sum, constraint.swing_axis);
    } else {
        constraint.swing_axis = vec3f::zero();
        constraint.swing_impulse = 0.0f;
    }

    for (uint32_t k = 0; k < 2; k++) {
        if (has_pyramid_row(constraint, k)) {
            constraint.pyramid_jacobians[k] = joint_solver::rotate(constraint.frame_a, pyramid_swing(relative, k).jacobian);
            constraint.pyramid_masses[k] = effective_mass(inv_inertia_sum, constraint.pyramid_jacobians[k]);
        } else {
            constraint.pyramid_jacobians[k] = vec3f::zero();
            constraint.lower_swing_impulses[k] = 0.0f;
            constraint.upper_swing_impulses[k] = 0.0f;
        }
    }

    if (!context.warm_starting) {
        zero_impulses(constraint);
    } else if (base.fixed_rotation) {
        zero_motor_impulses(constraint, 0, 2);
        zero_limit_impulses(constraint);
    }
}

static Vec3f accumulated_angular_impulse(const SwingTwistConstraint &constraint) {
    Vec3f impulse = vec3f::scale(constraint.swing_axis, -constraint.swing_impulse);
    for (uint32_t i = 0; i < 3; i++) {
        impulse = vec3f::scale_and_add(impulse, constraint.motor_axes[i], constraint.drive_impulses[i] + constraint.motor_impulses[i]);
    }
    impulse = vec3f::scale_and_add(impulse, constraint.twist_jacobian, constraint.lower_twist_impulse - constraint.upper_twist_impulse);
    for (uint32_t k = 0; k < 2; k++) {
        impulse = vec3f::scale_and_add(impulse, constraint.pyramid_jacobians[k],
                                       constraint.lower_swing_impulses[k] - constraint.upper_swing_impulses[k]);
    }
    return impulse;
}

void warm_start(SwingTwistConstraint &constraint, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);
    const Vec3f r_a = joint_solver::rotate(joint_solver::delta(context, base.body_a).rotation, constraint.anchor_a);
    const Vec3f r_b = joint_solver::rotate(joint_solver::delta(context, base.body_b).rotation, constraint.anchor_b);

    const Vec3f angular_impulse = accumulated_angular_impulse(constraint);

    v.linear_a = vec3f::scale_and_add(v.linear_a, constraint.linear_impulse, -base.inv_mass_a);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::add(vec3f::cross(r_a, constraint.linear_impulse), angular_impulse)));
    v.linear_b = vec3f::scale_and_add(v.linear_b, constraint.linear_impulse, base.inv_mass_b);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::add(vec3f::cross(r_b, constraint.linear_impulse), angular_impulse)));
    joint_solver::store_velocities(base.body_a, base.body_b, v);
}

static float solve_limit(float &accumulated, float c, float cdot, float mass, const Softness &softness, bool use_bias, float inv_substep_time) {
    float bias = 0.0f;
    float mass_scale = 1.0f;
    float impulse_scale = 0.0f;
    if (c > 0.0f) {
        bias = c * inv_substep_time;
    } else if (use_bias) {
        bias = softness.bias_rate * c;
        mass_scale = softness.mass_scale;
        impulse_scale = softness.impulse_scale;
    }
    const float old_impulse = accumulated;
    const float delta_impulse = scalar::max(-mass_scale * mass * (cdot + bias) - impulse_scale * old_impulse, -old_impulse);
    accumulated = old_impulse + delta_impulse;
    return delta_impulse;
}

struct AngularRows {
    Mat4f inv_inertia_sum;
    Vec3f cdot;
    Vec3f impulse;
};

static void apply_angular(AngularRows &rows, Vec3f axis, float delta_impulse) {
    rows.cdot = vec3f::scale_and_add(rows.cdot, mat4f::multiply3x3_vec(rows.inv_inertia_sum, axis), delta_impulse);
    rows.impulse = vec3f::scale_and_add(rows.impulse, axis, delta_impulse);
}

static void solve_limit_pair(AngularRows &rows, float &lower_impulse, float &upper_impulse, float angle, float lower_angle, float upper_angle,
                             Vec3f jacobian, float mass, const Softness &softness, bool use_bias, float inv_substep_time) {
    const float lower = solve_limit(lower_impulse, angle - lower_angle, vec3f::dot(rows.cdot, jacobian), mass, softness, use_bias, inv_substep_time);
    apply_angular(rows, jacobian, lower);
    const float upper = solve_limit(upper_impulse, upper_angle - angle, -vec3f::dot(rows.cdot, jacobian), mass, softness, use_bias, inv_substep_time);
    apply_angular(rows, jacobian, -upper);
}

void solve(SwingTwistConstraint &constraint, const JointContext &context, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    const SolverDelta &delta_a = joint_solver::delta(context, base.body_a);
    const SolverDelta &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);

    const Quatf quat_a = quatf::multiply(delta_a.rotation, constraint.frame_a);
    const Quatf quat_b = quatf::multiply(delta_b.rotation, constraint.frame_b);
    const Quatf relative = joint_solver::inverse_multiply(quat_a, quat_b);

    if (!base.fixed_rotation && has_angular_rows(constraint)) {
        AngularRows rows = {mat4f::add(base.inv_inertia_a, base.inv_inertia_b), vec3f::subtract(v.angular_b, v.angular_a), vec3f::zero()};
        const float target_velocities[3] = {vec3f::x(constraint.target_angular_velocity), vec3f::y(constraint.target_angular_velocity),
                                            vec3f::z(constraint.target_angular_velocity)};

        bool any_drive = false;
        for (uint32_t i = 0; i < 3; i++) any_drive = any_drive || drives_position(constraint, i);
        if (any_drive) {
            const Vec3f c = vec3f::negate(joint_solver::rotate(quat_a, delta_rotation(relative, target_in_frame(constraint))));
            for (uint32_t i = 0; i < 3; i++) {
                if (!drives_position(constraint, i)) continue;
                const Vec3f axis = constraint.motor_axes[i];
                const MotorSettings &settings = motor_settings_of(constraint, i);
                const float target_velocity = motor_state(constraint, i) == MotorState::POSITION_AND_VELOCITY ? target_velocities[i] : 0.0f;
                const Softness &softness = constraint.drive_softness[i];
                const float old_impulse = constraint.drive_impulses[i];
                const float unclamped = old_impulse -
                                        softness.mass_scale * constraint.motor_masses[i] *
                                            (vec3f::dot(rows.cdot, axis) - target_velocity + softness.bias_rate * vec3f::dot(c, axis)) -
                                        softness.impulse_scale * old_impulse;
                constraint.drive_impulses[i] = scalar::min(scalar::max(unclamped, settings.min_torque_limit * context.substep_time),
                                                           settings.max_torque_limit * context.substep_time);
                apply_angular(rows, axis, constraint.drive_impulses[i] - old_impulse);
            }
        }

        for (uint32_t i = 0; i < 3; i++) {
            if (!has_motor_row(constraint, i)) continue;
            const Vec3f axis = constraint.motor_axes[i];
            const MotorSettings &settings = motor_settings_of(constraint, i);
            const bool friction = motor_state(constraint, i) == MotorState::OFF;
            const float speed = friction ? 0.0f : target_velocities[i];
            const float lower = friction ? -constraint.max_friction_torque * context.substep_time : settings.min_torque_limit * context.substep_time;
            const float upper = friction ? constraint.max_friction_torque * context.substep_time : settings.max_torque_limit * context.substep_time;
            const float old_impulse = constraint.motor_impulses[i];
            constraint.motor_impulses[i] =
                scalar::min(scalar::max(old_impulse - constraint.motor_masses[i] * (vec3f::dot(rows.cdot, axis) - speed), lower), upper);
            apply_angular(rows, axis, constraint.motor_impulses[i] - old_impulse);
        }

        if (has_twist_limit(constraint)) {
            solve_limit_pair(rows, constraint.lower_twist_impulse, constraint.upper_twist_impulse, joint_solver::twist_angle(relative),
                             lower_twist_angle(constraint), upper_twist_angle(constraint), constraint.twist_jacobian, constraint.twist_mass,
                             base.softness, use_bias, context.inv_substep_time);
        }

        const SwingRows swing = swing_rows(constraint);
        if (swing == SwingRows::CONE) {
            const float delta_impulse = solve_limit(constraint.swing_impulse, cone_margin(constraint, relative), -vec3f::dot(rows.cdot, constraint.swing_axis),
                                                    constraint.swing_mass, base.softness, use_bias, context.inv_substep_time);
            apply_angular(rows, constraint.swing_axis, -delta_impulse);
        } else if (swing == SwingRows::PYRAMID) {
            for (uint32_t k = 0; k < 2; k++) {
                if (!has_pyramid_row(constraint, k)) continue;
                const float half_angle = swing_half_angle(constraint, k);
                solve_limit_pair(rows, constraint.lower_swing_impulses[k], constraint.upper_swing_impulses[k], pyramid_swing(relative, k).angle,
                                 -half_angle, half_angle, constraint.pyramid_jacobians[k], constraint.pyramid_masses[k], base.softness, use_bias,
                                 context.inv_substep_time);
            }
        }

        v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, rows.impulse));
        v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, rows.impulse));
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

void notify_shape_changed(SwingTwistConstraint &constraint, BodyId body_id, Vec3f delta_com) {
    const uint32_t body_index = body_id::index(body_id);
    if (constraint.base.body_index_a == body_index)
        constraint.local_space_position1 = vec3f::subtract(constraint.local_space_position1, delta_com);
    if (constraint.base.body_index_b == body_index)
        constraint.local_space_position2 = vec3f::subtract(constraint.local_space_position2, delta_com);
}

void reset_warm_start(SwingTwistConstraint &constraint) { zero_impulses(constraint); }

void get_iteration_overrides(Constraints::IterationOverrides &out, const SwingTwistConstraint &constraint) {
    out.velocity = constraint.base.num_velocity_steps_override;
    out.position = constraint.base.num_position_steps_override;
}

Vec3f get_total_lambda_position(const SwingTwistConstraint &constraint) { return constraint.linear_impulse; }

float get_total_lambda_twist(const SwingTwistConstraint &constraint) { return constraint.lower_twist_impulse - constraint.upper_twist_impulse; }

static float swing_impulse_about(const SwingTwistConstraint &constraint, uint32_t frame_axis) {
    const Vec3f axis = joint_solver::rotate(constraint.frame_a, frame_axis == 0 ? vec3f::axis_x() : vec3f::axis_y());
    return constraint.lower_swing_impulses[frame_axis] - constraint.upper_swing_impulses[frame_axis] -
           constraint.swing_impulse * vec3f::dot(constraint.swing_axis, axis);
}

float get_total_lambda_swing_y(const SwingTwistConstraint &constraint) { return swing_impulse_about(constraint, 0); }

float get_total_lambda_swing_z(const SwingTwistConstraint &constraint) { return swing_impulse_about(constraint, 1); }

Vec3f get_total_lambda_motor(const SwingTwistConstraint &constraint) {
    return vec3f::make(constraint.drive_impulses[0] + constraint.motor_impulses[0], constraint.drive_impulses[1] + constraint.motor_impulses[1],
                       constraint.drive_impulses[2] + constraint.motor_impulses[2]);
}

}  // namespace swing_twist_constraint

TUMBLE_NAMESPACE_END
