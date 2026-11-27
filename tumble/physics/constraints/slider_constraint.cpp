#include "tumble/physics/constraints/slider_constraint.h"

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

namespace slider_constraint {


static bool is_body_live(const Bodies &bodies, uint32_t index) {
    return index < bodies.pool.length && bodies.pool[index] != nullptr && bodies.sequences[index] != bodies::SLOT_FREE;
}

static void zero_impulses(SliderConstraint &constraint) {
    constraint.angular_impulse = vec3f::zero();
    constraint.perpendicular_impulse_y = 0.0f;
    constraint.perpendicular_impulse_z = 0.0f;
    constraint.drive_impulse = 0.0f;
    constraint.motor_impulse = 0.0f;
    constraint.lower_impulse = 0.0f;
    constraint.upper_impulse = 0.0f;
}

static SliderConstraint make_slider_constraint() {
    SliderConstraint constraint = {};
    constraint.base = constraints::make_constraint_base();
    constraint.local_space_slider_axis_a = vec3f::axis_x();
    constraint.local_space_normal_a = vec3f::axis_y();
    constraint.local_space_normal_b = vec3f::axis_z();
    constraint.local_space_frame_a = quatf::identity();
    constraint.local_space_frame_b = quatf::identity();
    constraint.limits_min = -scalar::FLOAT_MAX;
    constraint.limits_max = scalar::FLOAT_MAX;
    constraint.limits_spring_settings = spring_settings::create();
    constraint.motor_state = MotorState::OFF;
    constraint.motor_settings = motor_settings::create();
    zero_impulses(constraint);
    return constraint;
}

static Quatf rotation_of_axes_xy(Vec3f slider_axis, Vec3f normal_axis) {
    const Vec3f z = vec3f::cross(slider_axis, normal_axis);
    return quatf::normalize(quatf::from_mat4(mat4f::make_columns({slider_axis.v}, {normal_axis.v}, {z.v}, vec4f::make(0.0f, 0.0f, 0.0f, 1.0f))));
}

static void reset_constraint(SliderConstraint &constraint) {
    constraint.base.enabled = true;
    constraint.base.sleeping = false;
    constraint.base.pooled = false;
    zero_impulses(constraint);
}

ConstraintId create(World &world, RigidBody *body_a, RigidBody *body_b,
                    const SliderConstraintSettings &settings) {
    Constraints &constraints = world.constraints;
    TUMBLE_ASSERT(is_body_live(world.bodies, body_a->index) && world.bodies.pool[body_a->index] == body_a);
    TUMBLE_ASSERT(is_body_live(world.bodies, body_b->index) && world.bodies.pool[body_b->index] == body_b);
    Constraints::Pool &pool = constraints::ensure_pool(constraints, ConstraintType::SLIDER);

    const uint32_t index = constraints::allocate_index(pool);
    if (index == ~0u) return constraint_id::INVALID_CONSTRAINT_ID;
    const uint32_t sequence = constraints::next_sequence(pool, index);
    SliderConstraint &constraint = *reinterpret_cast<SliderConstraint *>(constraints::base_at(pool, index));
    constraint = make_slider_constraint();
    reset_constraint(constraint);

    constraint.base.id = constraint_id::ser(index, ConstraintType::SLIDER, sequence);
    constraint.base.index = index;
    constraint.base.sequence = sequence;

    constraint.base.num_velocity_steps_override = settings.num_velocity_steps_override;
    constraint.base.num_position_steps_override = settings.num_position_steps_override;

    constraint.base.body_index_a = body_a->index;
    constraint.base.body_index_b = body_b->index;

    // normalize axes
    const Vec3f slider_axis1 = vec3f::normalize(settings.slider_axis_a);
    const Vec3f slider_axis2 = vec3f::normalize(settings.slider_axis_b);
    const Vec3f normal_axis1 = vec3f::normalize(settings.normal_axis_a);
    const Vec3f normal_axis2 = vec3f::normalize(settings.normal_axis_b);

    if (settings.space == ConstraintSpace::WORLD) {
        const Quatf inv_quat_a = quatf::conjugate(body_a->quaternion);
        const Quatf inv_quat_b = quatf::conjugate(body_b->quaternion);

        if (settings.auto_detect_point) {
            // if either body is static, anchor on the other body's center of mass. otherwise weight the anchor
            // towards the lighter body (higher inv_mass = more influence)
            const float inv_mass_a = body_a->motion_properties.inv_mass;
            const float inv_mass_b = body_b->motion_properties.inv_mass;
            const float total_inv_mass = inv_mass_a + inv_mass_b;

            const Vec3f center_of_mass_a = body_a->center_of_mass_position;
            const Vec3f center_of_mass_b = body_b->center_of_mass_position;
            Vec3f anchor;
            if (body_a->motion_type == MotionType::STATIC) {
                anchor = center_of_mass_b;
            } else if (body_b->motion_type == MotionType::STATIC) {
                anchor = center_of_mass_a;
            } else if (total_inv_mass != 0.0f) {
                anchor = vec3f::scale_and_add(vec3f::zero(), center_of_mass_a, inv_mass_a / total_inv_mass);
                anchor = vec3f::scale_and_add(anchor, center_of_mass_b, inv_mass_b / total_inv_mass);
            } else {
                // both bodies have infinite mass, use body a's position
                anchor = center_of_mass_a;
            }

            constraint.local_space_position_a = vec3f::transform_quat(vec3f::subtract(anchor, center_of_mass_a), inv_quat_a);
            constraint.local_space_position_b = vec3f::transform_quat(vec3f::subtract(anchor, center_of_mass_b), inv_quat_b);
        } else {
            constraint.local_space_position_a = vec3f::transform_quat(vec3f::subtract(settings.point_a, body_a->center_of_mass_position), inv_quat_a);

            constraint.local_space_position_b = vec3f::transform_quat(vec3f::subtract(settings.point_b, body_b->center_of_mass_position), inv_quat_b);
        }

        // slider axis and normal to local space
        constraint.local_space_slider_axis_a = vec3f::normalize(vec3f::transform_quat(slider_axis1, inv_quat_a));
        constraint.local_space_normal_a = vec3f::normalize(vec3f::transform_quat(normal_axis1, inv_quat_a));

        constraint.local_space_normal_b = vec3f::cross(constraint.local_space_slider_axis_a, constraint.local_space_normal_a);
        constraint.local_space_frame_b =
            rotation_of_axes_xy(vec3f::transform_quat(slider_axis2, inv_quat_b), vec3f::transform_quat(normal_axis2, inv_quat_b));
    } else {
        constraint.local_space_position_a = settings.point_a;
        constraint.local_space_position_b = settings.point_b;
        constraint.local_space_slider_axis_a = slider_axis1;
        constraint.local_space_normal_a = normal_axis1;
        constraint.local_space_normal_b = vec3f::cross(constraint.local_space_slider_axis_a, constraint.local_space_normal_a);
        constraint.local_space_frame_b = rotation_of_axes_xy(slider_axis2, normal_axis2);
    }
    constraint.local_space_frame_a = rotation_of_axes_xy(constraint.local_space_slider_axis_a, constraint.local_space_normal_a);

    // equal limits without a spring should be a fixed constraint
    TUMBLE_ASSERT(settings.limits_min != settings.limits_max || settings.limits_spring_settings.frequency_or_stiffness > 0.0f);
    set_limits(constraint, settings.limits_min, settings.limits_max);
    constraint.limits_spring_settings = settings.limits_spring_settings;

    constraint.motor_state = MotorState::OFF;
    constraint.target_velocity = 0.0f;
    constraint.target_position = 0.0f;
    constraint.max_friction_force = settings.max_friction_force;
    constraint.motor_settings = settings.motor_settings;

    // track constraint on both bodies
    const ConstraintId id = constraint.base.id;
    body_a->constraint_ids.push(id);
    if (body_a != body_b) body_b->constraint_ids.push(id);
    constraints::add_to_list(constraints, constraint.base);

    return id;
}

SliderConstraint *get(World &world, ConstraintId id) {
    if (constraint_id::type(id) != ConstraintType::SLIDER) return nullptr;
    return reinterpret_cast<SliderConstraint *>(constraints::get(world.constraints, id));
}

float get_current_position(const World &world, const SliderConstraint &constraint) {
    const Bodies &bodies = world.bodies;
    // the cached value when a body is gone
    if (!is_body_live(bodies, constraint.base.body_index_a) || !is_body_live(bodies, constraint.base.body_index_b)) {
        return constraint.translation;
    }
    const RigidBody &body_a = *bodies.pool[constraint.base.body_index_a];
    const RigidBody &body_b = *bodies.pool[constraint.base.body_index_b];

    const Quatf rotation_a = body_a.quaternion;
    const Vec3f r1 = vec3f::transform_quat(constraint.local_space_position_a, rotation_a);
    const Vec3f r2 = vec3f::transform_quat(constraint.local_space_position_b, body_b.quaternion);

    // u = x2 + r2 - x1 - r1
    const Vec3f u = vec3f::subtract(
        vec3f::add(vec3f::subtract(body_b.center_of_mass_position, body_a.center_of_mass_position), r2), r1);

    return vec3f::dot(u, vec3f::transform_quat(constraint.local_space_slider_axis_a, rotation_a));
}

void set_limits(SliderConstraint &constraint, float min, float max) {
    TUMBLE_ASSERT(min <= 0.0f);
    TUMBLE_ASSERT(max >= 0.0f);
    constraint.limits_min = min;
    constraint.limits_max = max;
    constraint.has_limits = min != -scalar::FLOAT_MAX || max != scalar::FLOAT_MAX;
}

void set_motor_state(SliderConstraint &constraint, MotorState state) {
    TUMBLE_ASSERT(state == MotorState::OFF || motor_settings::is_valid(constraint.motor_settings));
    constraint.motor_state = state;
}

void set_target_velocity(SliderConstraint &constraint, float velocity) { constraint.target_velocity = velocity; }

void set_target_position(SliderConstraint &constraint, float position) {
    if (constraint.has_limits) {
        constraint.target_position = scalar::max(constraint.limits_min, scalar::min(constraint.limits_max, position));
    } else {
        constraint.target_position = position;
    }
}

void set_max_friction_force(SliderConstraint &constraint, float force) { constraint.max_friction_force = force; }

float get_max_friction_force(const SliderConstraint &constraint) { return constraint.max_friction_force; }

static bool drives_position(const SliderConstraint &constraint) {
    if (constraint.motor_state == MotorState::POSITION) return spring_settings::has_stiffness(constraint.motor_settings.spring);
    return constraint.motor_state == MotorState::POSITION_AND_VELOCITY && spring_settings::has_stiffness_or_damping(constraint.motor_settings.spring);
}

static bool has_motor_row(const SliderConstraint &constraint) {
    return constraint.motor_state == MotorState::VELOCITY || (constraint.motor_state == MotorState::OFF && constraint.max_friction_force > 0.0f);
}

static float axial_mass(const ConstraintBase &base, Vec3f s_a, Vec3f s_b) {
    const float k = base.inv_mass_a + base.inv_mass_b + vec3f::dot(s_a, mat4f::multiply3x3_vec(base.inv_inertia_a, s_a)) +
                    vec3f::dot(s_b, mat4f::multiply3x3_vec(base.inv_inertia_b, s_b));
    return k > 0.0f ? 1.0f / k : 0.0f;
}

void prepare(SliderConstraint &constraint, Bodies &bodies, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const RigidBody &body_a = *bodies.pool[base.body_index_a];
    const RigidBody &body_b = *bodies.pool[base.body_index_b];

    constraint.frame_a = quatf::multiply(body_a.quaternion, constraint.local_space_frame_a);
    constraint.frame_b = quatf::multiply(body_b.quaternion, constraint.local_space_frame_b);
    constraint.anchor_a = joint_solver::rotate(body_a.quaternion, constraint.local_space_position_a);
    constraint.anchor_b = joint_solver::rotate(body_b.quaternion, constraint.local_space_position_b);
    constraint.delta_center = vec3f::subtract(body_b.center_of_mass_position, body_a.center_of_mass_position);

    if (base.fixed_rotation || !mat4f::invert3x3(constraint.rotation_mass, mat4f::add(base.inv_inertia_a, base.inv_inertia_b))) {
        constraint.rotation_mass = mat4f::zero();
    }

    constraint.slider_axis = joint_solver::rotate(constraint.frame_a, vec3f::axis_x());
    constraint.perpendicular_axis_y = joint_solver::rotate(constraint.frame_a, vec3f::axis_y());
    constraint.perpendicular_axis_z = joint_solver::rotate(constraint.frame_a, vec3f::axis_z());

    const Vec3f d = vec3f::add(constraint.delta_center, vec3f::subtract(constraint.anchor_b, constraint.anchor_a));
    constraint.translation = vec3f::dot(d, constraint.slider_axis);
    const float mass = axial_mass(base, vec3f::cross(vec3f::add(constraint.anchor_a, d), constraint.slider_axis),
                                  vec3f::cross(constraint.anchor_b, constraint.slider_axis));

    constraint.drive_softness = drives_position(constraint)
                                    ? joint_solver::spring_softness(constraint.motor_settings.spring, mass, context.substep_time)
                                    : Softness{0.0f, 0.0f, 0.0f};
    constraint.limit_softness = joint_solver::has_spring(constraint.limits_spring_settings)
                                    ? joint_solver::spring_softness(constraint.limits_spring_settings, mass, context.substep_time)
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
        constraint.angular_impulse = vec3f::zero();
    }
}

void warm_start(SliderConstraint &constraint, const JointContext &context) {
    const ConstraintBase &base = constraint.base;
    const SolverDelta &delta_a = joint_solver::delta(context, base.body_a);
    const SolverDelta &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);

    const Vec3f r_a = joint_solver::rotate(delta_a.rotation, constraint.anchor_a);
    const Vec3f r_b = joint_solver::rotate(delta_b.rotation, constraint.anchor_b);
    const Vec3f d = vec3f::add(vec3f::add(vec3f::subtract(delta_b.position, delta_a.position), constraint.delta_center), vec3f::subtract(r_b, r_a));
    const Vec3f r_a_plus_d = vec3f::add(r_a, d);

    const Vec3f axis = joint_solver::rotate(delta_a.rotation, constraint.slider_axis);
    const Vec3f perpendicular_y = joint_solver::rotate(delta_a.rotation, constraint.perpendicular_axis_y);
    const Vec3f perpendicular_z = joint_solver::rotate(delta_a.rotation, constraint.perpendicular_axis_z);

    const float axial_impulse = constraint.drive_impulse + constraint.motor_impulse + constraint.lower_impulse - constraint.upper_impulse;
    const float impulse_y = constraint.perpendicular_impulse_y;
    const float impulse_z = constraint.perpendicular_impulse_z;

    const Vec3f impulse =
        vec3f::add(vec3f::add(vec3f::scale(axis, axial_impulse), vec3f::scale(perpendicular_y, impulse_y)), vec3f::scale(perpendicular_z, impulse_z));
    const Vec3f angular_impulse_a = vec3f::add(vec3f::cross(r_a_plus_d, impulse), constraint.angular_impulse);
    const Vec3f angular_impulse_b = vec3f::add(vec3f::cross(r_b, impulse), constraint.angular_impulse);

    v.linear_a = vec3f::scale_and_add(v.linear_a, impulse, -base.inv_mass_a);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, angular_impulse_a));
    v.linear_b = vec3f::scale_and_add(v.linear_b, impulse, base.inv_mass_b);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, angular_impulse_b));
    joint_solver::store_velocities(base.body_a, base.body_b, v);
}

struct AxialRow {
    Vec3f axis;
    Vec3f s_a;
    Vec3f s_b;
    Vec3f r_a_plus_d;
    Vec3f r_b;
};

static float axial_speed(const JointVelocities &v, const AxialRow &row) {
    const Vec3f relative_velocity = vec3f::subtract(vec3f::subtract(vec3f::add(v.linear_b, vec3f::cross(v.angular_b, row.r_b)), v.linear_a),
                                                    vec3f::cross(v.angular_a, row.r_a_plus_d));
    return vec3f::dot(relative_velocity, row.axis);
}

static void apply_axial_impulse(JointVelocities &v, const ConstraintBase &base, const AxialRow &row, float impulse) {
    v.linear_a = vec3f::scale_and_add(v.linear_a, row.axis, -base.inv_mass_a * impulse);
    v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::scale(row.s_a, impulse)));
    v.linear_b = vec3f::scale_and_add(v.linear_b, row.axis, base.inv_mass_b * impulse);
    v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::scale(row.s_b, impulse)));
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
    accumulated = scalar::max(old_impulse - mass_scale * axial_mass * (cdot + bias) - impulse_scale * old_impulse, 0.0f);
    return accumulated - old_impulse;
}

static Vec3f rotation_to_identity(Quatf relative) {
    const Quatf corrected = quatf::w(relative) < 0.0f ? quatf::scale(relative, -1.0f) : relative;
    return vec3f::scale(quatf::xyz(corrected), -2.0f);
}

void solve(SliderConstraint &constraint, const JointContext &context, bool use_bias) {
    const ConstraintBase &base = constraint.base;
    const SolverDelta &delta_a = joint_solver::delta(context, base.body_a);
    const SolverDelta &delta_b = joint_solver::delta(context, base.body_b);
    JointVelocities v = joint_solver::load_velocities(base.body_a, base.body_b);

    const Vec3f r_a = joint_solver::rotate(delta_a.rotation, constraint.anchor_a);
    const Vec3f r_b = joint_solver::rotate(delta_b.rotation, constraint.anchor_b);
    const Vec3f d = vec3f::add(vec3f::add(vec3f::subtract(delta_b.position, delta_a.position), constraint.delta_center), vec3f::subtract(r_b, r_a));
    const Vec3f r_a_plus_d = vec3f::add(r_a, d);

    const Vec3f axis = joint_solver::rotate(delta_a.rotation, constraint.slider_axis);
    const AxialRow row = {axis, vec3f::cross(r_a_plus_d, axis), vec3f::cross(r_b, axis), r_a_plus_d, r_b};
    const float translation = vec3f::dot(d, axis);
    const float mass = axial_mass(base, row.s_a, row.s_b);
    const float min_impulse = constraint.motor_settings.min_force_limit * context.substep_time;
    const float max_impulse = constraint.motor_settings.max_force_limit * context.substep_time;

    if (drives_position(constraint)) {
        const float c = translation - constraint.target_position;
        const float target_velocity = constraint.motor_state == MotorState::POSITION_AND_VELOCITY ? constraint.target_velocity : 0.0f;
        const Softness &softness = constraint.drive_softness;
        const float cdot = axial_speed(v, row) - target_velocity;
        const float old_impulse = constraint.drive_impulse;
        const float unclamped = old_impulse - softness.mass_scale * mass * (cdot + softness.bias_rate * c) - softness.impulse_scale * old_impulse;
        constraint.drive_impulse = scalar::min(scalar::max(unclamped, min_impulse), max_impulse);
        apply_axial_impulse(v, base, row, constraint.drive_impulse - old_impulse);
    }

    if (has_motor_row(constraint)) {
        const bool friction = constraint.motor_state == MotorState::OFF;
        const float speed = friction ? 0.0f : constraint.target_velocity;
        const float lower = friction ? -constraint.max_friction_force * context.substep_time : min_impulse;
        const float upper = friction ? constraint.max_friction_force * context.substep_time : max_impulse;
        const float cdot = axial_speed(v, row) - speed;
        const float old_impulse = constraint.motor_impulse;
        constraint.motor_impulse = scalar::min(scalar::max(old_impulse - mass * cdot, lower), upper);
        apply_axial_impulse(v, base, row, constraint.motor_impulse - old_impulse);
    }

    if (constraint.has_limits) {
        const float speculative_distance = 0.25f * (constraint.limits_max - constraint.limits_min);
        const bool soft_limit = use_bias || joint_solver::has_spring(constraint.limits_spring_settings);

        const float lower_c = translation - constraint.limits_min;
        if (lower_c < speculative_distance) {
            const float lower = solve_limit(constraint.lower_impulse, lower_c, axial_speed(v, row), mass, constraint.limit_softness, soft_limit,
                                            context.inv_substep_time);
            apply_axial_impulse(v, base, row, lower);
        } else {
            constraint.lower_impulse = 0.0f;
        }

        const float upper_c = constraint.limits_max - translation;
        if (upper_c < speculative_distance) {
            const float upper = solve_limit(constraint.upper_impulse, upper_c, -axial_speed(v, row), mass, constraint.limit_softness, soft_limit,
                                            context.inv_substep_time);
            apply_axial_impulse(v, base, row, -upper);
        } else {
            constraint.upper_impulse = 0.0f;
        }
    }

    if (!base.fixed_rotation) {
        Vec3f bias = vec3f::zero();
        float mass_scale = 1.0f;
        float impulse_scale = 0.0f;
        if (use_bias) {
            const Quatf quat_a = quatf::multiply(delta_a.rotation, constraint.frame_a);
            const Quatf quat_b = quatf::multiply(delta_b.rotation, constraint.frame_b);
            const Vec3f c = vec3f::negate(joint_solver::rotate(quat_a, rotation_to_identity(joint_solver::inverse_multiply(quat_a, quat_b))));
            bias = vec3f::scale(c, base.softness.bias_rate);
            mass_scale = base.softness.mass_scale;
            impulse_scale = base.softness.impulse_scale;
        }

        const Vec3f cdot = vec3f::subtract(v.angular_b, v.angular_a);
        const Vec3f impulse = vec3f::subtract(vec3f::scale(mat4f::multiply3x3_vec(constraint.rotation_mass, vec3f::add(cdot, bias)), -mass_scale),
                                              vec3f::scale(constraint.angular_impulse, impulse_scale));
        constraint.angular_impulse = vec3f::add(constraint.angular_impulse, impulse);

        v.angular_a = vec3f::subtract(v.angular_a, mat4f::multiply3x3_vec(base.inv_inertia_a, impulse));
        v.angular_b = vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, impulse));
    }

    {
        const Vec3f perpendicular_y = joint_solver::rotate(delta_a.rotation, constraint.perpendicular_axis_y);
        const Vec3f perpendicular_z = joint_solver::rotate(delta_a.rotation, constraint.perpendicular_axis_z);

        float bias_y = 0.0f;
        float bias_z = 0.0f;
        float mass_scale = 1.0f;
        float impulse_scale = 0.0f;
        if (use_bias) {
            bias_y = base.softness.bias_rate * vec3f::dot(perpendicular_y, d);
            bias_z = base.softness.bias_rate * vec3f::dot(perpendicular_z, d);
            mass_scale = base.softness.mass_scale;
            impulse_scale = base.softness.impulse_scale;
        }

        const Vec3f relative_velocity = vec3f::subtract(vec3f::subtract(vec3f::add(v.linear_b, vec3f::cross(v.angular_b, r_b)), v.linear_a),
                                                        vec3f::cross(v.angular_a, r_a_plus_d));

        const Vec3f s_a_y = vec3f::cross(r_a_plus_d, perpendicular_y);
        const Vec3f s_b_y = vec3f::cross(r_b, perpendicular_y);
        const Vec3f s_a_z = vec3f::cross(r_a_plus_d, perpendicular_z);
        const Vec3f s_b_z = vec3f::cross(r_b, perpendicular_z);

        const float mass_sum = base.inv_mass_a + base.inv_mass_b;
        const float kyy = mass_sum + vec3f::dot(s_a_y, mat4f::multiply3x3_vec(base.inv_inertia_a, s_a_y)) +
                          vec3f::dot(s_b_y, mat4f::multiply3x3_vec(base.inv_inertia_b, s_b_y));
        const float kyz = vec3f::dot(s_a_y, mat4f::multiply3x3_vec(base.inv_inertia_a, s_a_z)) +
                          vec3f::dot(s_b_y, mat4f::multiply3x3_vec(base.inv_inertia_b, s_b_z));
        const float kzz = mass_sum + vec3f::dot(s_a_z, mat4f::multiply3x3_vec(base.inv_inertia_a, s_a_z)) +
                          vec3f::dot(s_b_z, mat4f::multiply3x3_vec(base.inv_inertia_b, s_b_z));

        const joint_solver::Vec2Solve solution = joint_solver::solve2(kyy, kyz, kzz, vec3f::dot(perpendicular_y, relative_velocity) + bias_y,
                                                                      vec3f::dot(perpendicular_z, relative_velocity) + bias_z);
        const float delta_y = -mass_scale * solution.x - impulse_scale * constraint.perpendicular_impulse_y;
        const float delta_z = -mass_scale * solution.y - impulse_scale * constraint.perpendicular_impulse_z;
        constraint.perpendicular_impulse_y += delta_y;
        constraint.perpendicular_impulse_z += delta_z;

        const Vec3f impulse = vec3f::add(vec3f::scale(perpendicular_y, delta_y), vec3f::scale(perpendicular_z, delta_z));
        v.linear_a = vec3f::scale_and_add(v.linear_a, impulse, -base.inv_mass_a);
        v.angular_a = vec3f::subtract(v.angular_a,
                                      mat4f::multiply3x3_vec(base.inv_inertia_a, vec3f::add(vec3f::scale(s_a_y, delta_y), vec3f::scale(s_a_z, delta_z))));
        v.linear_b = vec3f::scale_and_add(v.linear_b, impulse, base.inv_mass_b);
        v.angular_b =
            vec3f::add(v.angular_b, mat4f::multiply3x3_vec(base.inv_inertia_b, vec3f::add(vec3f::scale(s_b_y, delta_y), vec3f::scale(s_b_z, delta_z))));
    }

    joint_solver::store_velocities(base.body_a, base.body_b, v);
}

void notify_shape_changed(SliderConstraint &constraint, BodyId body_id, Vec3f delta_com) {
    // separate tests, not an else-if: a constraint between a body and itself moves both points
    const uint32_t body_index = body_id::index(body_id);
    if (constraint.base.body_index_a == body_index)
        constraint.local_space_position_a = vec3f::subtract(constraint.local_space_position_a, delta_com);
    if (constraint.base.body_index_b == body_index)
        constraint.local_space_position_b = vec3f::subtract(constraint.local_space_position_b, delta_com);
}

void reset_warm_start(SliderConstraint &constraint) { zero_impulses(constraint); }

void get_iteration_overrides(Constraints::IterationOverrides &out, const SliderConstraint &constraint) {
    out.velocity = constraint.base.num_velocity_steps_override;
    out.position = constraint.base.num_position_steps_override;
}

Vec2f &get_total_lambda_position(Vec2f &out, const SliderConstraint &constraint) {
    out.x = constraint.perpendicular_impulse_y;
    out.y = constraint.perpendicular_impulse_z;
    return out;
}

float get_total_lambda_position_limits(const SliderConstraint &constraint) { return constraint.lower_impulse - constraint.upper_impulse; }

Vec3f get_total_lambda_rotation(const SliderConstraint &constraint) { return constraint.angular_impulse; }

float get_total_lambda_motor(const SliderConstraint &constraint) { return constraint.drive_impulse + constraint.motor_impulse; }

}  // namespace slider_constraint

TUMBLE_NAMESPACE_END
