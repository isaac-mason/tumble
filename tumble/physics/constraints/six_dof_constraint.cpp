#include "tumble/physics/constraints/six_dof_constraint.h"

#include "tumble/math/eulerf.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/math/vec4f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/constraints/joint_rows.h"
#include "tumble/physics/world.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace six_dof_constraint {


[[maybe_unused]] static bool is_body_live(const Bodies &bodies, uint32_t index) {
    return index < bodies.pool.length && bodies.pool[index] != nullptr && bodies.sequences[index] != bodies::SLOT_FREE;
}

static float component(Vec3f v, uint32_t i) { return i == 0 ? vec3f::x(v) : (i == 1 ? vec3f::y(v) : vec3f::z(v)); }

static void zero_axis_impulses(SixDOFConstraint &constraint, uint32_t axis) {
    constraint.drive_impulses[axis] = 0.0f;
    constraint.motor_impulses[axis] = 0.0f;
}

static void zero_impulses(SixDOFConstraint &constraint) {
    constraint.linear_impulse = vec3f::zero();
    constraint.angular_impulse = vec3f::zero();
    for (uint32_t i = 0; i < 3; i++) {
        constraint.translation_impulses[i] = 0.0f;
        constraint.lower_impulses[i] = 0.0f;
        constraint.upper_impulses[i] = 0.0f;
    }
    for (uint32_t i = 0; i < SixDOFConstraint::Axis::NUM; i++) zero_axis_impulses(constraint, i);
    swing_twist_constraint_part::zero_impulses(constraint.limit_rows);
}

static SixDOFConstraint make_six_dof_constraint() {
    SixDOFConstraint constraint = {};
    constraint.base = constraints::make_constraint_base();
    constraint.constraint_to_body1 = quatf::identity();
    constraint.constraint_to_body2 = quatf::identity();
    constraint.local_space_frame1 = quatf::identity();
    constraint.local_space_frame2 = quatf::identity();
    for (uint32_t i = 0; i < SixDOFConstraint::Axis::NUM; i++) {
        const bool rotation = i >= SixDOFConstraint::Axis::NUM_TRANSLATION;
        constraint.limit_min[i] = rotation ? -scalar::PI : -scalar::FLOAT_MAX;
        constraint.limit_max[i] = rotation ? scalar::PI : scalar::FLOAT_MAX;
        constraint.motor_state[i] = MotorState::OFF;
        constraint.motor_settings[i] = motor_settings::create();
    }
    for (uint32_t i = 0; i < SixDOFConstraint::Axis::NUM_TRANSLATION; i++) constraint.limits_spring_settings[i] = spring_settings::create();
    constraint.target_orientation = quatf::identity();
    constraint.swing_type = SwingType::CONE;
    constraint.swing_twist_constraint_part = swing_twist_constraint_part::create();
    zero_impulses(constraint);
    return constraint;
}

static void reset_constraint(SixDOFConstraint &constraint) {
    constraint.base.enabled = true;
    constraint.base.pooled = false;
    zero_impulses(constraint);
}

static bool is_fixed_axis(const SixDOFConstraint &constraint, uint32_t axis) { return (constraint.fixed_axis & (1u << axis)) != 0; }

static bool is_free_axis(const SixDOFConstraint &constraint, uint32_t axis) { return (constraint.free_axis & (1u << axis)) != 0; }

static bool is_rotation_fully_constrained(const SixDOFConstraint &constraint) {
    return (constraint.fixed_axis & 0b111000) == 0b111000;
}

static bool has_friction(const SixDOFConstraint &constraint, uint32_t axis) {
    return !is_fixed_axis(constraint, axis) && constraint.max_friction[axis] > 0.0f;
}

static void update_translation_limits(SixDOFConstraint &constraint) {
    for (uint32_t i = SixDOFConstraint::Axis::TRANSLATION_X; i <= SixDOFConstraint::Axis::TRANSLATION_Z; i++) {
        if (constraint.limit_min[i] > constraint.limit_max[i]) constraint.limit_min[i] = constraint.limit_max[i] = 0.0f;
    }
}

static void update_rotation_limits(SixDOFConstraint &constraint) {
    if (constraint.swing_type == SwingType::CONE) {
        constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Y] = scalar::max(0.0f, constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Y]);
        constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Z] = scalar::max(0.0f, constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Z]);
        constraint.limit_min[SixDOFConstraint::Axis::ROTATION_Y] = -constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Y];
        constraint.limit_min[SixDOFConstraint::Axis::ROTATION_Z] = -constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Z];
    }
    for (uint32_t i = SixDOFConstraint::Axis::ROTATION_X; i <= SixDOFConstraint::Axis::ROTATION_Z; i++) {
        constraint.limit_min[i] = scalar::max(-scalar::PI, scalar::min(scalar::PI, constraint.limit_min[i]));
        constraint.limit_max[i] = scalar::max(-scalar::PI, scalar::min(scalar::PI, constraint.limit_max[i]));
        if (constraint.limit_min[i] > constraint.limit_max[i]) constraint.limit_min[i] = constraint.limit_max[i] = 0.0f;
    }
    swing_twist_constraint_part::set_limits(constraint.swing_twist_constraint_part, constraint.limit_min[SixDOFConstraint::Axis::ROTATION_X],
                                            constraint.limit_max[SixDOFConstraint::Axis::ROTATION_X], constraint.limit_min[SixDOFConstraint::Axis::ROTATION_Y],
                                            constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Y], constraint.limit_min[SixDOFConstraint::Axis::ROTATION_Z],
                                            constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Z]);
}

static void update_fixed_free_axis(SixDOFConstraint &constraint) {
    const uint32_t old_free_axis = constraint.free_axis;
    const uint32_t old_fixed_axis = constraint.fixed_axis;

    constraint.free_axis = 0;
    constraint.fixed_axis = 0;
    for (uint32_t a = 0; a < SixDOFConstraint::Axis::NUM; a++) {
        const float limit = a >= SixDOFConstraint::Axis::ROTATION_X ? scalar::PI : scalar::FLOAT_MAX;
        if (constraint.limit_min[a] >= constraint.limit_max[a]) {
            constraint.fixed_axis |= 1u << a;
        } else if (constraint.limit_min[a] <= -limit && constraint.limit_max[a] >= limit) {
            constraint.free_axis |= 1u << a;
        }
    }

    if (old_free_axis != constraint.free_axis || old_fixed_axis != constraint.fixed_axis) zero_impulses(constraint);
}

static void cache_translation_motor_active(SixDOFConstraint &constraint) {
    constraint.translation_motor_active =
        constraint.motor_state[SixDOFConstraint::Axis::TRANSLATION_X] != MotorState::OFF || constraint.motor_state[SixDOFConstraint::Axis::TRANSLATION_Y] != MotorState::OFF ||
        constraint.motor_state[SixDOFConstraint::Axis::TRANSLATION_Z] != MotorState::OFF || has_friction(constraint, SixDOFConstraint::Axis::TRANSLATION_X) ||
        has_friction(constraint, SixDOFConstraint::Axis::TRANSLATION_Y) || has_friction(constraint, SixDOFConstraint::Axis::TRANSLATION_Z);
}

static void cache_rotation_motor_active(SixDOFConstraint &constraint) {
    constraint.rotation_motor_active =
        constraint.motor_state[SixDOFConstraint::Axis::ROTATION_X] != MotorState::OFF || constraint.motor_state[SixDOFConstraint::Axis::ROTATION_Y] != MotorState::OFF ||
        constraint.motor_state[SixDOFConstraint::Axis::ROTATION_Z] != MotorState::OFF || has_friction(constraint, SixDOFConstraint::Axis::ROTATION_X) ||
        has_friction(constraint, SixDOFConstraint::Axis::ROTATION_Y) || has_friction(constraint, SixDOFConstraint::Axis::ROTATION_Z);
}

static Quatf constraint_to_body(Vec3f axis_x, Vec3f axis_y) {
    const Vec3f axis_z = vec3f::cross(axis_x, axis_y);
    return quatf::from_mat4(mat4f::make_columns({axis_x.v}, {axis_y.v}, {axis_z.v}, vec4f::make(0.0f, 0.0f, 0.0f, 1.0f)));
}

ConstraintId create(World &world, BodyId body_id_a, BodyId body_id_b,
                    const SixDOFConstraintSettings &settings) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    Constraints &constraints = world.constraints;
    RigidBody *body_a = bodies::get(world.bodies, body_id_a);
    RigidBody *body_b = bodies::get(world.bodies, body_id_b);
    TUMBLE_ASSERT(body_a != nullptr && body_b != nullptr);
    if (body_a == nullptr || body_b == nullptr) return constraint_id::INVALID_CONSTRAINT_ID;
    Constraints::Pool &pool = constraints::ensure_pool(constraints, ConstraintType::SIX_DOF);

    const uint32_t index = constraints::allocate_index(pool);
    if (index == ~0u) return constraint_id::INVALID_CONSTRAINT_ID;
    const uint32_t sequence = constraints::next_sequence(pool, index);
    SixDOFConstraint &constraint = *reinterpret_cast<SixDOFConstraint *>(constraints::base_at(pool, index));
    constraint = make_six_dof_constraint();
    reset_constraint(constraint);

    constraint.base.id = constraint_id::ser(index, ConstraintType::SIX_DOF, sequence);
    constraint.base.index = index;
    constraint.base.sequence = sequence;

    constraints::apply_settings(constraint.base, settings);

    constraint.base.body_index_a = body_a->index;
    constraint.base.body_index_b = body_b->index;

    constraint.swing_type = settings.swing_type;
    constraint.swing_twist_constraint_part.swing_type = settings.swing_type;

    const Vec3f axis_x1 = vec3f::normalize(settings.axis_x_a);
    const Vec3f axis_y1 = vec3f::normalize(settings.axis_y_a);
    const Vec3f axis_x2 = vec3f::normalize(settings.axis_x_b);
    const Vec3f axis_y2 = vec3f::normalize(settings.axis_y_b);
    constraint.constraint_to_body1 = constraint_to_body(axis_x1, axis_y1);
    constraint.constraint_to_body2 = constraint_to_body(axis_x2, axis_y2);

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

    for (uint32_t i = 0; i < SixDOFConstraint::Axis::NUM; i++) {
        constraint.limit_min[i] = settings.limit_min[i];
        constraint.limit_max[i] = settings.limit_max[i];
        constraint.max_friction[i] = settings.max_friction[i];
        constraint.motor_settings[i] = settings.motor_settings[i];
    }
    for (uint32_t i = 0; i < SixDOFConstraint::Axis::NUM_TRANSLATION; i++) constraint.limits_spring_settings[i] = settings.limits_spring_settings[i];

    update_translation_limits(constraint);
    update_rotation_limits(constraint);
    update_fixed_free_axis(constraint);
    cache_translation_motor_active(constraint);
    cache_rotation_motor_active(constraint);

    constraints::link(world, constraint.base, *body_a, *body_b);
    return constraint.base.id;
}

SixDOFConstraint *get(World &world, ConstraintId id) {
    if (constraint_id::type(id) != ConstraintType::SIX_DOF) return nullptr;
    return reinterpret_cast<SixDOFConstraint *>(constraints::get(world.constraints, id));
}

static Vec3f frame_axis_of(uint32_t constraint_axis) {
    return constraint_axis == 0 ? vec3f::axis_z() : (constraint_axis == 1 ? vec3f::axis_x() : vec3f::axis_y());
}

static Quatf in_frame(Quatf constraint_space_rotation) {
    const Quatf onto_z = swing_twist_constraint_part::twist_axis_onto_z();
    return quatf::multiply(quatf::multiply(quatf::conjugate(onto_z), constraint_space_rotation), onto_z);
}

static bool has_limit_spring(const SixDOFConstraint &constraint, uint32_t axis) {
    return joint_solver::has_spring(constraint.limits_spring_settings[axis]);
}

static bool is_point_locked(const SixDOFConstraint &constraint) {
    for (uint32_t i = 0; i < 3; i++) {
        if (!is_fixed_axis(constraint, i) || has_limit_spring(constraint, i)) return false;
    }
    return true;
}

static bool has_locked_row(const SixDOFConstraint &constraint, uint32_t axis) {
    return is_fixed_axis(constraint, axis) && !has_limit_spring(constraint, axis);
}

static bool has_spring_row(const SixDOFConstraint &constraint, uint32_t axis) {
    return is_fixed_axis(constraint, axis) && has_limit_spring(constraint, axis);
}

static bool has_limit_rows(const SixDOFConstraint &constraint, uint32_t axis) {
    return !is_fixed_axis(constraint, axis) && !is_free_axis(constraint, axis);
}

static bool drives_position(const SixDOFConstraint &constraint, uint32_t axis) {
    if (is_fixed_axis(constraint, axis)) return false;
    const SpringSettings &spring = constraint.motor_settings[axis].spring;
    if (constraint.motor_state[axis] == MotorState::POSITION) return spring_settings::has_stiffness(spring);
    return constraint.motor_state[axis] == MotorState::POSITION_AND_VELOCITY && spring_settings::has_stiffness_or_damping(spring);
}

static bool has_motor_row(const SixDOFConstraint &constraint, uint32_t axis) {
    if (is_fixed_axis(constraint, axis)) return false;
    return constraint.motor_state[axis] == MotorState::VELOCITY || (constraint.motor_state[axis] == MotorState::OFF && constraint.max_friction[axis] > 0.0f);
}

static float target_velocity_of(const SixDOFConstraint &constraint, uint32_t axis) {
    return axis < SixDOFConstraint::Axis::NUM_TRANSLATION ? component(constraint.target_velocity, axis)
                                                          : component(constraint.target_angular_velocity, axis - SixDOFConstraint::Axis::ROTATION_X);
}

static float min_motor_impulse(const SixDOFConstraint &constraint, uint32_t axis, float substep_time) {
    const MotorSettings &settings = constraint.motor_settings[axis];
    return (axis < SixDOFConstraint::Axis::NUM_TRANSLATION ? settings.min_force_limit : settings.min_torque_limit) * substep_time;
}

static float max_motor_impulse(const SixDOFConstraint &constraint, uint32_t axis, float substep_time) {
    const MotorSettings &settings = constraint.motor_settings[axis];
    return (axis < SixDOFConstraint::Axis::NUM_TRANSLATION ? settings.max_force_limit : settings.max_torque_limit) * substep_time;
}

static SwingTwistLimits rotation_limits(const SixDOFConstraint &constraint) {
    if (is_rotation_fully_constrained(constraint)) {
        const uint32_t free = SwingTwistConstraintPart::RotationFlags::TWIST_X_FREE | SwingTwistConstraintPart::RotationFlags::SWING_YZ_FREE;
        return swing_twist_constraint_part::make_limits(free, constraint.swing_type, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    return swing_twist_constraint_part::make_limits(
        constraint.swing_twist_constraint_part.rotation_flags, constraint.swing_type, constraint.limit_min[SixDOFConstraint::Axis::ROTATION_X],
        constraint.limit_max[SixDOFConstraint::Axis::ROTATION_X], constraint.limit_min[SixDOFConstraint::Axis::ROTATION_Y],
        constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Y], constraint.limit_min[SixDOFConstraint::Axis::ROTATION_Z],
        constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Z]);
}

static bool has_angular_rows(const SixDOFConstraint &constraint, const SwingTwistLimits &limits) {
    for (uint32_t axis = SixDOFConstraint::Axis::ROTATION_X; axis <= SixDOFConstraint::Axis::ROTATION_Z; axis++) {
        if (drives_position(constraint, axis) || has_motor_row(constraint, axis)) return true;
    }
    return limits.twist || limits.swing != SwingRows::NONE;
}

static Vec3f locked_local_space_position1(const SixDOFConstraint &constraint) {
    const Vec3f offset = vec3f::make(constraint.limit_min[SixDOFConstraint::Axis::TRANSLATION_X], constraint.limit_min[SixDOFConstraint::Axis::TRANSLATION_Y],
                                     constraint.limit_min[SixDOFConstraint::Axis::TRANSLATION_Z]);
    return vec3f::add(constraint.local_space_position1, vec3f::transform_quat(offset, constraint.constraint_to_body1));
}

static Quatf locked_rotation(const SixDOFConstraint &constraint) {
    Eulerf offset;
    eulerf::set(offset, constraint.limit_min[SixDOFConstraint::Axis::ROTATION_X], constraint.limit_min[SixDOFConstraint::Axis::ROTATION_Y],
                constraint.limit_min[SixDOFConstraint::Axis::ROTATION_Z], EulerOrder::ZYX);
    return in_frame(quatf::from_euler(offset));
}

void prepare(SixDOFConstraint &constraint, Bodies &bodies, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const RigidBody &body_a = *bodies.pool[base.body_index_a];
    const RigidBody &body_b = *bodies.pool[base.body_index_b];
    const bool point_locked = is_point_locked(constraint);
    const bool rotation_locked = is_rotation_fully_constrained(constraint);

    constraint.frame_a = quatf::multiply(bodies::sim(bodies, body_a).quaternion, constraint.local_space_frame1);
    constraint.frame_b = quatf::multiply(bodies::sim(bodies, body_b).quaternion, constraint.local_space_frame2);
    constraint.anchor_a =
        joint_solver::rotate(bodies::sim(bodies, body_a).quaternion, point_locked ? locked_local_space_position1(constraint) : constraint.local_space_position1);
    constraint.anchor_b = joint_solver::rotate(bodies::sim(bodies, body_b).quaternion, constraint.local_space_position2);
    constraint.delta_center = vec3f::subtract(bodies::sim(bodies, body_b).center_of_mass_position, bodies::sim(bodies, body_a).center_of_mass_position);

    const Vec3f d = vec3f::add(constraint.delta_center, vec3f::subtract(constraint.anchor_b, constraint.anchor_a));
    const Vec3f r_a_plus_d = vec3f::add(constraint.anchor_a, d);
    for (uint32_t i = 0; i < 3; i++) {
        const Vec3f axis = joint_solver::rotate(constraint.frame_a, frame_axis_of(i));
        constraint.translation_axes[i] = axis;
        constraint.displacement[i] = vec3f::dot(d, axis);
        const float mass = joint_rows::axial_mass(base, vec3f::cross(r_a_plus_d, axis), vec3f::cross(constraint.anchor_b, axis));
        constraint.drive_softness[i] = drives_position(constraint, i)
                                           ? joint_solver::spring_softness(constraint.motor_settings[i].spring, mass, context.substep_time)
                                           : Softness{0.0f, 0.0f, 0.0f};
        constraint.limit_softness[i] = has_limit_spring(constraint, i)
                                           ? joint_solver::spring_softness(constraint.limits_spring_settings[i], mass, context.substep_time)
                                           : base.softness;
        const bool translation_row = has_spring_row(constraint, i) || (has_locked_row(constraint, i) && !point_locked);
        if (!translation_row) constraint.translation_impulses[i] = 0.0f;
        if (!has_limit_rows(constraint, i)) {
            constraint.lower_impulses[i] = 0.0f;
            constraint.upper_impulses[i] = 0.0f;
        }
    }
    if (!point_locked) constraint.linear_impulse = vec3f::zero();

    const Mat4f inv_inertia_sum = mat4f::add(base.inv_inertia_a, base.inv_inertia_b);
    constraint.rotation_mass = mat4f::zero();
    if (rotation_locked) {
        constraint.rotation_mass = joint_solver::invert_on_turning_axes(inv_inertia_sum);
        constraint.rotation_target = locked_rotation(constraint);
    } else {
        constraint.angular_impulse = vec3f::zero();
    }

    for (uint32_t i = 0; i < 3; i++) {
        const uint32_t axis = SixDOFConstraint::Axis::ROTATION_X + i;
        const Vec3f motor_axis = joint_solver::rotate(constraint.frame_b, frame_axis_of(i));
        constraint.motor_axes[i] = motor_axis;
        constraint.motor_masses[i] = joint_rows::angular_mass(inv_inertia_sum, motor_axis);
        constraint.drive_softness[axis] = drives_position(constraint, axis)
                                              ? joint_solver::spring_softness(constraint.motor_settings[axis].spring, constraint.motor_masses[i],
                                                                              context.substep_time)
                                              : Softness{0.0f, 0.0f, 0.0f};
    }
    for (uint32_t axis = 0; axis < SixDOFConstraint::Axis::NUM; axis++) {
        if (!drives_position(constraint, axis)) constraint.drive_impulses[axis] = 0.0f;
        if (!has_motor_row(constraint, axis)) constraint.motor_impulses[axis] = 0.0f;
    }

    swing_twist_constraint_part::prepare_rows(constraint.limit_rows, rotation_limits(constraint), constraint.frame_a, constraint.frame_b, inv_inertia_sum);

    if (!context.warm_starting) {
        zero_impulses(constraint);
    } else if (base.fixed_rotation) {
        constraint.angular_impulse = vec3f::zero();
        for (uint32_t axis = SixDOFConstraint::Axis::ROTATION_X; axis <= SixDOFConstraint::Axis::ROTATION_Z; axis++) zero_axis_impulses(constraint, axis);
        swing_twist_constraint_part::zero_impulses(constraint.limit_rows);
    }
}

struct TranslationFrame {
    Vec3f r_a;
    Vec3f r_b;
    Vec3f d;
    Vec3f r_a_plus_d;
    Vec3f axes[3];
};

static TranslationFrame translation_frame(const SixDOFConstraint &constraint, const BodyState &delta_a, const BodyState &delta_b) {
    TranslationFrame frame;
    frame.r_a = joint_solver::rotate(delta_a.rotation, constraint.anchor_a);
    frame.r_b = joint_solver::rotate(delta_b.rotation, constraint.anchor_b);
    frame.d = vec3f::add(vec3f::add(vec3f::subtract(delta_b.position, delta_a.position), constraint.delta_center), vec3f::subtract(frame.r_b, frame.r_a));
    frame.r_a_plus_d = vec3f::add(frame.r_a, frame.d);
    for (uint32_t i = 0; i < 3; i++) frame.axes[i] = joint_solver::rotate(delta_a.rotation, constraint.translation_axes[i]);
    return frame;
}

static Vec3f axial_impulse_along(const SixDOFConstraint &constraint, const Vec3f axes[3]) {
    Vec3f axial_impulse = vec3f::zero();
    for (uint32_t i = 0; i < 3; i++) {
        const float impulse = constraint.drive_impulses[i] + constraint.motor_impulses[i] + constraint.lower_impulses[i] - constraint.upper_impulses[i] +
                              constraint.translation_impulses[i];
        axial_impulse = vec3f::scale_and_add(axial_impulse, axes[i], impulse);
    }
    return axial_impulse;
}

Vec3f get_linear_impulse(const SixDOFConstraint &constraint) {
    return vec3f::add(constraint.linear_impulse, axial_impulse_along(constraint, constraint.translation_axes));
}

Vec3f get_angular_impulse(const SixDOFConstraint &constraint) {
    Vec3f angular_impulse = vec3f::add(constraint.angular_impulse, swing_twist_constraint_part::accumulated_impulse(constraint.limit_rows));
    for (uint32_t i = 0; i < 3; i++) {
        const uint32_t axis = SixDOFConstraint::Axis::ROTATION_X + i;
        angular_impulse = vec3f::scale_and_add(angular_impulse, constraint.motor_axes[i], constraint.drive_impulses[axis] + constraint.motor_impulses[axis]);
    }
    return angular_impulse;
}

void warm_start(SixDOFConstraint &constraint, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const BodyState &delta_a = joint_solver::delta(context, base.body_a);
    const BodyState &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(context, base.body_a, base.body_b);
    const TranslationFrame frame = translation_frame(constraint, delta_a, delta_b);

    const Vec3f axial_impulse = axial_impulse_along(constraint, frame.axes);
    const Vec3f angular_impulse = get_angular_impulse(constraint);

    const Vec3f linear_impulse = vec3f::add(constraint.linear_impulse, axial_impulse);
    const Vec3f angular_impulse_a =
        vec3f::add(vec3f::add(vec3f::cross(frame.r_a, constraint.linear_impulse), vec3f::cross(frame.r_a_plus_d, axial_impulse)), angular_impulse);
    const Vec3f angular_impulse_b = vec3f::add(vec3f::cross(frame.r_b, linear_impulse), angular_impulse);

    v.linear_a = vec3f::scale_and_add(v.linear_a, linear_impulse, -base.inv_mass_a);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, angular_impulse_a));
    v.linear_b = vec3f::scale_and_add(v.linear_b, linear_impulse, base.inv_mass_b);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, angular_impulse_b));
    joint_solver::store_velocities(context, base.body_a, base.body_b, v);
}

static void solve_axial_lock(JointVelocities &v, const ConstraintBase &base, const AxialRow &row, float mass, float &accumulated, float c,
                             const Softness &softness, bool soft) {
    float bias = 0.0f;
    float mass_scale = 1.0f;
    float impulse_scale = 0.0f;
    if (soft) {
        bias = softness.bias_rate * c;
        mass_scale = softness.mass_scale;
        impulse_scale = softness.impulse_scale;
    }
    const float impulse = -mass_scale * mass * (joint_rows::axial_speed(v, row) + bias) - impulse_scale * accumulated;
    accumulated += impulse;
    joint_rows::apply_axial_impulse(v, base, row, impulse);
}

static void solve_translation(SixDOFConstraint &constraint, JointVelocities &v, const TranslationFrame &frame, const JointContext &context, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    for (uint32_t i = 0; i < 3; i++) {
        const bool drive = drives_position(constraint, i);
        const bool motor = has_motor_row(constraint, i);
        const bool limits = has_limit_rows(constraint, i);
        const bool spring = has_spring_row(constraint, i);
        if (!drive && !motor && !limits && !spring) continue;

        const AxialRow row = joint_rows::axial_row(frame.axes[i], frame.r_a_plus_d, frame.r_b);
        const float translation = vec3f::dot(frame.d, row.axis);
        const float mass = joint_rows::axial_mass(base, row.s_a, row.s_b);
        const float min_impulse = min_motor_impulse(constraint, i, context.substep_time);
        const float max_impulse = max_motor_impulse(constraint, i, context.substep_time);

        if (drive) {
            const float target_velocity = constraint.motor_state[i] == MotorState::POSITION_AND_VELOCITY ? target_velocity_of(constraint, i) : 0.0f;
            joint_rows::solve_axial_drive(v, base, row, mass, constraint.drive_impulses[i], translation - component(constraint.target_position, i),
                                          target_velocity, constraint.drive_softness[i], min_impulse, max_impulse);
        }

        if (motor) {
            const bool friction = constraint.motor_state[i] == MotorState::OFF;
            const float speed = friction ? 0.0f : target_velocity_of(constraint, i);
            const float lower = friction ? -constraint.max_friction[i] * context.substep_time : min_impulse;
            const float upper = friction ? constraint.max_friction[i] * context.substep_time : max_impulse;
            joint_rows::solve_axial_motor(v, base, row, mass, constraint.motor_impulses[i], speed, lower, upper);
        }

        if (limits) {
            joint_rows::solve_axial_limits(v, base, row, mass, constraint.lower_impulses[i], constraint.upper_impulses[i], translation,
                                           constraint.limit_min[i], constraint.limit_max[i], constraint.limit_softness[i],
                                           use_bias || has_limit_spring(constraint, i), context.inv_substep_time);
        }

        if (spring) {
            solve_axial_lock(v, base, row, mass, constraint.translation_impulses[i], translation - constraint.limit_min[i], constraint.limit_softness[i],
                             true);
        }
    }
}

static void solve_rotation(SixDOFConstraint &constraint, JointVelocities &v, const BodyState &delta_a, const BodyState &delta_b,
                           const JointContext &context, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    if (base.fixed_rotation) return;

    const Quatf quat_a = quatf::multiply(delta_a.rotation, constraint.frame_a);
    const Quatf quat_b = quatf::multiply(delta_b.rotation, constraint.frame_b);
    const Quatf relative = joint_solver::inverse_multiply(quat_a, quat_b);

    if (is_rotation_fully_constrained(constraint)) {
        joint_rows::solve_rotation_lock(v, base, constraint.rotation_mass, constraint.angular_impulse, quat_a, relative, constraint.rotation_target,
                                        use_bias);
        return;
    }

    const SwingTwistLimits limits = rotation_limits(constraint);
    if (!has_angular_rows(constraint, limits)) return;

    AngularRows rows = joint_rows::angular_rows(base, v);

    bool any_drive = false;
    for (uint32_t axis = SixDOFConstraint::Axis::ROTATION_X; axis <= SixDOFConstraint::Axis::ROTATION_Z; axis++) {
        any_drive = any_drive || drives_position(constraint, axis);
    }
    if (any_drive) {
        const Vec3f c = vec3f::negate(joint_solver::rotate(quat_a, joint_solver::delta_rotation_to(relative, in_frame(constraint.target_orientation))));
        for (uint32_t i = 0; i < 3; i++) {
            const uint32_t axis = SixDOFConstraint::Axis::ROTATION_X + i;
            if (!drives_position(constraint, axis)) continue;
            const Vec3f motor_axis = constraint.motor_axes[i];
            const float target_velocity = constraint.motor_state[axis] == MotorState::POSITION_AND_VELOCITY ? target_velocity_of(constraint, axis) : 0.0f;
            joint_rows::solve_angular_drive(rows, constraint.drive_impulses[axis], motor_axis, constraint.motor_masses[i], constraint.drive_softness[axis],
                                            vec3f::dot(c, motor_axis), target_velocity, min_motor_impulse(constraint, axis, context.substep_time),
                                            max_motor_impulse(constraint, axis, context.substep_time));
        }
    }

    for (uint32_t i = 0; i < 3; i++) {
        const uint32_t axis = SixDOFConstraint::Axis::ROTATION_X + i;
        if (!has_motor_row(constraint, axis)) continue;
        const bool friction = constraint.motor_state[axis] == MotorState::OFF;
        const float speed = friction ? 0.0f : target_velocity_of(constraint, axis);
        const float lower = friction ? -constraint.max_friction[axis] * context.substep_time : min_motor_impulse(constraint, axis, context.substep_time);
        const float upper = friction ? constraint.max_friction[axis] * context.substep_time : max_motor_impulse(constraint, axis, context.substep_time);
        joint_rows::solve_angular_motor(rows, constraint.motor_impulses[axis], constraint.motor_axes[i], constraint.motor_masses[i], speed, lower, upper);
    }

    swing_twist_constraint_part::solve_rows(constraint.limit_rows, rows, limits, relative, base.softness, use_bias, context.inv_substep_time);
    joint_rows::apply_angular_rows(v, base, rows);
}

static void solve_translation_lock(SixDOFConstraint &constraint, JointVelocities &v, const TranslationFrame &frame, const BodyState &delta_a,
                                   const BodyState &delta_b, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    if (is_point_locked(constraint)) {
        joint_rows::solve_point_lock(v, base, delta_a, delta_b, frame.r_a, frame.r_b, constraint.delta_center, constraint.linear_impulse, use_bias);
        return;
    }

    uint32_t locked[3];
    uint32_t count = 0;
    for (uint32_t i = 0; i < 3; i++) {
        if (has_locked_row(constraint, i)) locked[count++] = i;
    }

    if (count == 2) {
        const uint32_t y = locked[0];
        const uint32_t z = locked[1];
        joint_rows::solve_axis_pair_lock(v, base, frame.axes[y], frame.axes[z], vec3f::dot(frame.d, frame.axes[y]) - constraint.limit_min[y],
                                         vec3f::dot(frame.d, frame.axes[z]) - constraint.limit_min[z], frame.r_a_plus_d, frame.r_b,
                                         constraint.translation_impulses[y], constraint.translation_impulses[z], use_bias);
    } else if (count == 1) {
        const uint32_t i = locked[0];
        const AxialRow row = joint_rows::axial_row(frame.axes[i], frame.r_a_plus_d, frame.r_b);
        solve_axial_lock(v, base, row, joint_rows::axial_mass(base, row.s_a, row.s_b), constraint.translation_impulses[i],
                         vec3f::dot(frame.d, row.axis) - constraint.limit_min[i], base.softness, use_bias);
    }
}

void solve(SixDOFConstraint &constraint, const JointContext &context, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    const BodyState &delta_a = joint_solver::delta(context, base.body_a);
    const BodyState &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(context, base.body_a, base.body_b);

    const TranslationFrame frame = translation_frame(constraint, delta_a, delta_b);
    solve_translation(constraint, v, frame, context, use_bias);
    solve_rotation(constraint, v, delta_a, delta_b, context, use_bias);
    solve_translation_lock(constraint, v, frame, delta_a, delta_b, use_bias);

    joint_solver::store_velocities(context, base.body_a, base.body_b, v);
}

void notify_shape_changed(SixDOFConstraint &constraint, BodyId body_id, Vec3f delta_com) {
    const uint32_t body_index = body_id::index(body_id);
    if (constraint.base.body_index_a == body_index)
        constraint.local_space_position1 = vec3f::subtract(constraint.local_space_position1, delta_com);
    if (constraint.base.body_index_b == body_index)
        constraint.local_space_position2 = vec3f::subtract(constraint.local_space_position2, delta_com);
}

void reset_warm_start(SixDOFConstraint &constraint) { zero_impulses(constraint); }

void set_translation_limits(SixDOFConstraint &constraint, Vec3f limit_min, Vec3f limit_max) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.limit_min[SixDOFConstraint::Axis::TRANSLATION_X] = vec3f::x(limit_min);
    constraint.limit_min[SixDOFConstraint::Axis::TRANSLATION_Y] = vec3f::y(limit_min);
    constraint.limit_min[SixDOFConstraint::Axis::TRANSLATION_Z] = vec3f::z(limit_min);
    constraint.limit_max[SixDOFConstraint::Axis::TRANSLATION_X] = vec3f::x(limit_max);
    constraint.limit_max[SixDOFConstraint::Axis::TRANSLATION_Y] = vec3f::y(limit_max);
    constraint.limit_max[SixDOFConstraint::Axis::TRANSLATION_Z] = vec3f::z(limit_max);
    update_translation_limits(constraint);
    update_fixed_free_axis(constraint);
}

void set_rotation_limits(SixDOFConstraint &constraint, Vec3f limit_min, Vec3f limit_max) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.limit_min[SixDOFConstraint::Axis::ROTATION_X] = vec3f::x(limit_min);
    constraint.limit_min[SixDOFConstraint::Axis::ROTATION_Y] = vec3f::y(limit_min);
    constraint.limit_min[SixDOFConstraint::Axis::ROTATION_Z] = vec3f::z(limit_min);
    constraint.limit_max[SixDOFConstraint::Axis::ROTATION_X] = vec3f::x(limit_max);
    constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Y] = vec3f::y(limit_max);
    constraint.limit_max[SixDOFConstraint::Axis::ROTATION_Z] = vec3f::z(limit_max);
    update_rotation_limits(constraint);
    update_fixed_free_axis(constraint);
}

void set_motor_state(SixDOFConstraint &constraint, SixDOFConstraint::Axis axis, MotorState state) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    TUMBLE_ASSERT(state == MotorState::OFF || motor_settings::is_valid(constraint.motor_settings[axis]));
    if (constraint.motor_state[axis] == state) return;
    constraint.motor_state[axis] = state;
    zero_axis_impulses(constraint, axis);
    if (axis <= SixDOFConstraint::Axis::TRANSLATION_Z) {
        cache_translation_motor_active(constraint);
    } else {
        cache_rotation_motor_active(constraint);
    }
}

void set_target_velocity_cs(SixDOFConstraint &constraint, Vec3f velocity) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.target_velocity = velocity;
}

void set_target_angular_velocity_cs(SixDOFConstraint &constraint, Vec3f angular_velocity) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.target_angular_velocity = angular_velocity;
}

void set_target_position_cs(SixDOFConstraint &constraint, Vec3f position) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.target_position = position;
}

void set_target_orientation_cs(SixDOFConstraint &constraint, Quatf orientation) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    Quatf q_swing;
    Quatf q_twist;
    swing_twist_constraint_part::get_swing_twist(q_swing, q_twist, orientation);
    const uint32_t clamped_axis = swing_twist_constraint_part::clamp_swing_twist(constraint.swing_twist_constraint_part, q_swing, q_twist);
    constraint.target_orientation = clamped_axis != 0 ? quatf::multiply(q_swing, q_twist) : orientation;
}

void set_max_friction(SixDOFConstraint &constraint, uint32_t axis, float friction) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.max_friction[axis] = friction;
    if (axis < SixDOFConstraint::Axis::NUM_TRANSLATION) {
        cache_translation_motor_active(constraint);
    } else {
        cache_rotation_motor_active(constraint);
    }
}

void make_free_axis(SixDOFConstraint &constraint, uint32_t axis) { set_limited_axis(constraint, axis, -scalar::FLOAT_MAX, scalar::FLOAT_MAX); }

void make_fixed_axis(SixDOFConstraint &constraint, uint32_t axis) { set_limited_axis(constraint, axis, scalar::FLOAT_MAX, -scalar::FLOAT_MAX); }

void set_limited_axis(SixDOFConstraint &constraint, uint32_t axis, float min, float max) {
    TUMBLE_ASSERT(constraint.base.owner == nullptr || !world::is_stepping(*constraint.base.owner));
    constraint.limit_min[axis] = min;
    constraint.limit_max[axis] = max;
    if (axis < SixDOFConstraint::Axis::NUM_TRANSLATION) {
        update_translation_limits(constraint);
    } else {
        update_rotation_limits(constraint);
    }
    update_fixed_free_axis(constraint);
}

}  // namespace six_dof_constraint

TUMBLE_NAMESPACE_END
