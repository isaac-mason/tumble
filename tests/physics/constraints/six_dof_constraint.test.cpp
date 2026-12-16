#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "physics/constraints/constraint_test_scene.h"
#include "tumble/physics/constraints/fixed_constraint.h"
#include "tumble/physics/constraints/point_constraint.h"
#include "tumble/physics/constraints/six_dof_constraint.h"
#include "tumble/physics/constraints/slider_constraint.h"
#include "test.h"
#include "test_math.h"


static const Float3 GRAVITY = {0.0f, -9.81f, 0.0f};
static const Float3 ZERO = {0.0f, 0.0f, 0.0f};
static const float DT = 1.0f / 60.0f;

/** settings with the translation axes fixed and the rotation axes free */
static SixDOFConstraintSettings translation_fixed_settings(const Float3 &pivot) {
    SixDOFConstraintSettings settings;
    settings.point_a = vec3f::load(pivot);
    settings.point_b = vec3f::load(pivot);
    for (uint32_t i = 0; i < 3; i++) {
        settings.limit_min[i] = __FLT_MAX__;
        settings.limit_max[i] = -__FLT_MAX__;
    }
    return settings;
}

/** a ball on a static base, both centered on the origin, with the given settings */
static SixDOFConstraint *make_joint(ConstraintScene &scene, BodyId &ball, const SixDOFConstraintSettings &settings) {
    BodyId base = add_body(scene, MotionType::STATIC, ZERO);
    ball = add_body(scene, MotionType::DYNAMIC, ZERO);
    const ConstraintId id = six_dof_constraint::create(*scene.world, base, ball, settings);
    scene.ids.push(id);
    return six_dof_constraint::get(*scene.world, id);
}

/** the angle a rotation turns by */
static float rotation_angle(Quatf q) { return 2.0f * scalar::acos(scalar::min(1.0f, scalar::abs(quatf::w(q)))); }

static float axis_angle_of_about(Quatf q, Vec3f axis) {
    const float sign = quatf::w(q) < 0.0f ? -1.0f : 1.0f;
    return 2.0f * scalar::atan2(sign * vec3f::dot(quatf::xyz(q), axis), sign * quatf::w(q));
}

/** the angle of q2 * q1^-1, the relative rotation of two bodies whose rest pose is equal orientations */
static float relative_angle(const ConstraintScene &scene, BodyId a, BodyId b) {
    return rotation_angle(quatf::multiply(rigid_body::get_quaternion(*scene.world, b), quatf::conjugate(rigid_body::get_quaternion(*scene.world, a))));
}

static BodyId add_ball_turning_only_about_y(ConstraintScene &scene, const Float3 &position) {
    RigidBodySettings ball_settings;
    ball_settings.shape = sphere::create({.radius = 0.5f});
    ball_settings.object_layer = scene.layer;
    ball_settings.motion_type = MotionType::DYNAMIC;
    ball_settings.position = vec3f::load(position);
    ball_settings.allowed_degrees_of_freedom = dof::dof(true, true, true, false, true, false);
    ball_settings.linear_damping = 0.0f;
    ball_settings.angular_damping = 0.0f;
    return rigid_body::create(*scene.world, ball_settings);
}

void test_six_dof_constraint_holds_the_axis_a_partly_locked_body_turns_about(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    const Float3 offset = {5.0f, 0.0f, 0.0f};
    BodyId base = add_body(scene, MotionType::STATIC, ZERO);
    BodyId ball = add_ball_turning_only_about_y(scene, ZERO);
    BodyId base2 = add_body(scene, MotionType::STATIC, offset);
    BodyId ball2 = add_ball_turning_only_about_y(scene, offset);

    scene.ids.push(fixed_constraint::create(*scene.world, base, ball, {}));
    SixDOFConstraintSettings settings;
    settings.point_a = vec3f::load(offset);
    settings.point_b = vec3f::load(offset);
    for (uint32_t i = 0; i < 6; i++) {
        settings.limit_min[i] = __FLT_MAX__;
        settings.limit_max[i] = -__FLT_MAX__;
    }
    scene.ids.push(six_dof_constraint::create(*scene.world, base2, ball2, settings));
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, 5.0f, 0.0f);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball2)).angular_velocity = vec3f::make(0.0f, 5.0f, 0.0f);
    for (uint32_t i = 0; i < 30; i++) step_constraint_scene(scene, DT, vec3f::load(GRAVITY));
    CHECK(ctx, scalar::abs(vec3f::y(rigid_body::get_angular_velocity(*scene.world, ball))) < 0.05f);
    CHECK(ctx, rotation_angle(rigid_body::get_quaternion(*scene.world, ball)) < 0.05f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_angular_velocity(*scene.world, ball2)), vec3f::y(rigid_body::get_angular_velocity(*scene.world, ball)), 1e-5f);
    CHECK(ctx, relative_angle(scene, ball, ball2) < 1e-4f);
    CHECK(ctx, vec3f::distance(rigid_body::get_center_of_mass_position(*scene.world, ball2), vec3f::load(offset)) < 1e-3f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_create(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId a = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f}, stored_axis_angle(vec3f::make(0.0f, 0.0f, 1.0f), scalar::PI / 2.0f));
    BodyId b = add_body(scene, MotionType::DYNAMIC, {2.0f, 0.0f, 0.0f}, stored_axis_angle(vec3f::make(1.0f, 1.0f, 0.0f), 0.6f));

    // everything free by default; motor springs at 2 hz, critically damped, on every axis
    const ConstraintId id = six_dof_constraint::create(
        *scene.world, a, b,
        {.point_a = vec3f::make(1.0f, 0.0f, 0.0f),
         .point_b = vec3f::make(1.0f, 0.0f, 0.0f),
         .axis_x_a = vec3f::make(0.0f, 2.0f, 0.0f),
         .axis_y_a = vec3f::make(0.0f, 0.0f, 3.0f),
         .axis_x_b = vec3f::make(0.0f, 2.0f, 0.0f),
         .axis_y_b = vec3f::make(0.0f, 0.0f, 3.0f)});
    const SixDOFConstraint *constraint = six_dof_constraint::get(*scene.world, id);
    CHECK(ctx, constraint != nullptr && constraint_id::type(id) == ConstraintType::SIX_DOF);
    CHECK(ctx, bodies::get(scene.world->bodies, a)->constraint_ids.length == 1 && bodies::get(scene.world->bodies, b)->constraint_ids.length == 1);
    CHECK(ctx, constraint->free_axis == 0b111111 && constraint->fixed_axis == 0);
    for (uint32_t i = 0; i < SixDOFConstraint::Axis::NUM; i++) {
        CHECK(ctx, constraint->motor_settings[i].spring.mode == SpringMode::FREQUENCY_AND_DAMPING);
        CHECK(ctx, constraint->motor_settings[i].spring.frequency_or_stiffness == 2.0f);
        CHECK(ctx, constraint->motor_settings[i].spring.damping == 1.0f);
    }
    CHECK(ctx, !constraint->translation_motor_active && !constraint->rotation_motor_active);
    CHECK(ctx, vec3f::distance(world_point(scene, a, constraint->local_space_position1), vec3f::make(1.0f, 0.0f, 0.0f)) < 1e-5f);
    CHECK(ctx, vec3f::distance(world_point(scene, b, constraint->local_space_position2), vec3f::make(1.0f, 0.0f, 0.0f)) < 1e-5f);
    // constraint x, y and z through either body are the given world axes
    for (uint32_t body = 0; body < 2; body++) {
        const Quatf to_world = body == 0 ? quatf::multiply(rigid_body::get_quaternion(*scene.world, a), constraint->constraint_to_body1)
                                         : quatf::multiply(rigid_body::get_quaternion(*scene.world, b), constraint->constraint_to_body2);
        const Vec3f x = vec3f::transform_quat(vec3f::axis_x(), to_world);
        const Vec3f z = vec3f::transform_quat(vec3f::axis_z(), to_world);
        CHECK(ctx, vec3f::distance(x, vec3f::make(0.0f, 1.0f, 0.0f)) < 1e-5f);
        CHECK(ctx, vec3f::distance(z, vec3f::make(1.0f, 0.0f, 0.0f)) < 1e-5f);
    }

    // inverted translation limits fix the axis at 0; a cone's swing limits become symmetric and non negative;
    // rotation limits clamp to [-pi, pi]
    SixDOFConstraintSettings limited;
    limited.limit_min[0] = 0.3f;
    limited.limit_max[0] = -0.2f;
    limited.limit_min[1] = -0.5f;
    limited.limit_max[1] = 0.5f;
    limited.limit_min[3] = -5.0f;
    limited.limit_max[3] = 5.0f;
    limited.limit_max[4] = -0.5f;
    limited.limit_min[5] = -0.1f;
    limited.limit_max[5] = 0.4f;
    const SixDOFConstraint *clamped =
        six_dof_constraint::get(*scene.world, six_dof_constraint::create(*scene.world, a, b, limited));
    CHECK(ctx, clamped->limit_min[0] == 0.0f && clamped->limit_max[0] == 0.0f);
    CHECK(ctx, clamped->limit_min[3] == -scalar::PI && clamped->limit_max[3] == scalar::PI);
    CHECK(ctx, clamped->limit_min[4] == 0.0f && clamped->limit_max[4] == 0.0f);
    CHECK(ctx, clamped->limit_min[5] == -0.4f && clamped->limit_max[5] == 0.4f);
    // x and swing y fixed; translation z and twist free; y and swing z limited
    CHECK(ctx, clamped->fixed_axis == ((1u << 0) | (1u << 4)));
    CHECK(ctx, clamped->free_axis == ((1u << 2) | (1u << 3)));
    CHECK(ctx, six_dof_constraint::get(*scene.world, constraint_id::ser(0, ConstraintType::FIXED, 0)) == nullptr);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_setters(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    SixDOFConstraint *constraint = make_joint(scene, ball, {});

    six_dof_constraint::set_translation_limits(*constraint, vec3f::make(-1.0f, 0.5f, -__FLT_MAX__), vec3f::make(1.0f, -0.5f, __FLT_MAX__));
    CHECK(ctx, constraint->limit_min[1] == 0.0f && constraint->limit_max[1] == 0.0f);
    CHECK(ctx, constraint->fixed_axis == (1u << 1) && constraint->free_axis == 0b111100);
    six_dof_constraint::set_rotation_limits(*constraint, vec3f::make(-0.2f, -0.3f, -0.3f), vec3f::make(0.2f, 0.3f, 0.3f));
    CHECK(ctx, constraint->free_axis == (1u << 2));
    CHECK_NEAR(ctx, constraint->swing_twist_constraint_part.sin_twist_half_max_angle, scalar::sin(0.1f), 1e-6f);

    six_dof_constraint::make_free_axis(*constraint, SixDOFConstraint::Axis::TRANSLATION_X);
    CHECK(ctx, (constraint->free_axis & 1u) != 0);
    six_dof_constraint::set_limited_axis(*constraint, SixDOFConstraint::Axis::TRANSLATION_X, -0.1f, 0.2f);
    CHECK(ctx, (constraint->free_axis & 1u) == 0 && (constraint->fixed_axis & 1u) == 0);

    // friction and motors switch the motor paths on
    six_dof_constraint::set_max_friction(*constraint, SixDOFConstraint::Axis::TRANSLATION_X, 5.0f);
    CHECK(ctx, constraint->translation_motor_active && !constraint->rotation_motor_active);
    six_dof_constraint::set_motor_state(*constraint, SixDOFConstraint::Axis::ROTATION_Y, MotorState::POSITION);
    CHECK(ctx, constraint->rotation_motor_active);
    six_dof_constraint::set_motor_state(*constraint, SixDOFConstraint::Axis::ROTATION_Y, MotorState::OFF);
    CHECK(ctx, !constraint->rotation_motor_active);
    // friction on a fixed axis is ignored
    six_dof_constraint::set_max_friction(*constraint, SixDOFConstraint::Axis::TRANSLATION_Y, 5.0f);
    six_dof_constraint::set_max_friction(*constraint, SixDOFConstraint::Axis::TRANSLATION_X, 0.0f);
    CHECK(ctx, !constraint->translation_motor_active);
    six_dof_constraint::make_free_axis(*constraint, SixDOFConstraint::Axis::TRANSLATION_Y);
    CHECK(ctx, constraint->translation_motor_active);
    six_dof_constraint::set_translation_limits(*constraint, vec3f::zero(), vec3f::zero());
    CHECK(ctx, !constraint->translation_motor_active);

    six_dof_constraint::set_max_friction(*constraint, SixDOFConstraint::Axis::ROTATION_X, 1.0f);
    CHECK(ctx, constraint->rotation_motor_active);
    six_dof_constraint::make_fixed_axis(*constraint, SixDOFConstraint::Axis::ROTATION_X);
    CHECK(ctx, !constraint->rotation_motor_active);
    six_dof_constraint::set_rotation_limits(*constraint, vec3f::splat(-0.2f), vec3f::splat(0.2f));
    CHECK(ctx, constraint->rotation_motor_active);

    six_dof_constraint::set_target_velocity_cs(*constraint, vec3f::make(1.0f, 2.0f, 3.0f));
    six_dof_constraint::set_target_angular_velocity_cs(*constraint, vec3f::make(4.0f, 5.0f, 6.0f));
    six_dof_constraint::set_target_position_cs(*constraint, vec3f::make(7.0f, 8.0f, 9.0f));
    CHECK(ctx, vec3f::exact_equals(constraint->target_velocity, vec3f::make(1.0f, 2.0f, 3.0f)));
    CHECK(ctx, vec3f::exact_equals(constraint->target_angular_velocity, vec3f::make(4.0f, 5.0f, 6.0f)));
    CHECK(ctx, vec3f::exact_equals(constraint->target_position, vec3f::make(7.0f, 8.0f, 9.0f)));
    // the target orientation is clamped to the rotation limits
    six_dof_constraint::set_target_orientation_cs(*constraint, axis_angle(vec3f::make(1.0f, 0.0f, 0.0f), 1.0f));
    CHECK_NEAR(ctx, 2.0f * scalar::atan2(quatf::x(constraint->target_orientation), quatf::w(constraint->target_orientation)), 0.2f, 1e-4f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_translation_locked_is_a_point_constraint(TestCtx &ctx) {
    // two pendulums kicked the same way, one on a point constraint and one on a six dof with only translation
    // locked: they swing alike
    ConstraintScene scene = make_constraint_scene();
    const Float3 offset = {5.0f, 0.0f, 0.0f};
    const Float3 pivot = {0.0f, 10.0f, 0.0f};
    const Float3 pivot2 = {5.0f, 10.0f, 0.0f};
    BodyId base = add_body(scene, MotionType::STATIC, pivot);
    BodyId ball = add_body(scene, MotionType::DYNAMIC, {1.0f, 9.0f, 0.0f});
    BodyId base2 = add_body(scene, MotionType::STATIC, pivot2);
    BodyId ball2 = add_body(scene, MotionType::DYNAMIC, {6.0f, 9.0f, 0.0f});
    scene.ids.push(point_constraint::create(*scene.world, base, ball, {.point_a = vec3f::load(pivot), .point_b = vec3f::load(pivot)}));
    const ConstraintId id =
        six_dof_constraint::create(*scene.world, base2, ball2, translation_fixed_settings(pivot2));
    scene.ids.push(id);
    const SixDOFConstraint *constraint = six_dof_constraint::get(*scene.world, id);
    CHECK(ctx, constraint->fixed_axis == 0b000111 && constraint->free_axis == 0b111000);
    const BodyId balls[2] = {ball, ball2};
    for (BodyId body : balls) {
        bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, body)).linear_velocity = vec3f::make(0.0f, 1.0f, 3.0f);
        bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, body)).angular_velocity = vec3f::make(1.0f, -2.0f, 0.5f);
    }

    float worst_position = 0.0f;
    float worst_rotation = 0.0f;
    for (int i = 0; i < 120; i++) {
        step_constraint_scene(scene, DT, vec3f::load(GRAVITY));
        const Vec3f shifted = vec3f::subtract(rigid_body::get_center_of_mass_position(*scene.world, ball2), vec3f::load(offset));
        worst_position = scalar::max(worst_position, vec3f::distance(shifted, rigid_body::get_center_of_mass_position(*scene.world, ball)));
        worst_rotation = scalar::max(worst_rotation, relative_angle(scene, ball, ball2));
    }
    CHECK(ctx, worst_position < 1e-5f);
    CHECK(ctx, worst_rotation < 1e-3f);
    CHECK(ctx, vec3f::distance(rigid_body::get_angular_velocity(*scene.world, ball2), rigid_body::get_angular_velocity(*scene.world, ball)) < 1e-4f);
    // and it is a pendulum: one meter from its pivot, free to spin
    CHECK_NEAR(ctx, vec3f::distance(rigid_body::get_center_of_mass_position(*scene.world, ball2), vec3f::load(pivot2)), scalar::sqrt(2.0f), 1e-2f);
    CHECK(ctx, vec3f::length(rigid_body::get_angular_velocity(*scene.world, ball2)) > 1.0f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_all_locked_is_a_fixed_constraint(TestCtx &ctx) {
    // two bodies welded to a static base by a fixed constraint and by a six dof with every axis locked
    ConstraintScene scene = make_constraint_scene();
    const Float3 offset = {5.0f, 0.0f, 0.0f};
    const Float4 tilt = stored_axis_angle(vec3f::make(0.0f, 1.0f, 1.0f), 0.3f);
    BodyId base = add_body(scene, MotionType::STATIC, {0.0f, 10.0f, 0.0f});
    BodyId ball = add_body(scene, MotionType::DYNAMIC, {1.0f, 9.5f, 0.0f}, tilt);
    BodyId base2 = add_body(scene, MotionType::STATIC, {5.0f, 10.0f, 0.0f});
    BodyId ball2 = add_body(scene, MotionType::DYNAMIC, {6.0f, 9.5f, 0.0f}, tilt);
    const ConstraintId fixed_id = fixed_constraint::create(
        *scene.world, base, ball, {.point_a = vec3f::make(0.5f, 10.0f, 0.0f), .point_b = vec3f::make(0.5f, 10.0f, 0.0f)});
    scene.ids.push(fixed_id);
    SixDOFConstraintSettings settings = translation_fixed_settings({5.5f, 10.0f, 0.0f});
    for (uint32_t i = 3; i < 6; i++) {
        settings.limit_min[i] = 0.0f;
        settings.limit_max[i] = 0.0f;
    }
    const ConstraintId id = six_dof_constraint::create(*scene.world, base2, ball2, settings);
    scene.ids.push(id);
    const SixDOFConstraint *constraint = six_dof_constraint::get(*scene.world, id);
    CHECK(ctx, constraint->fixed_axis == 0b111111 && constraint->free_axis == 0);
    const BodyId balls[2] = {ball, ball2};
    for (BodyId body : balls) {
        bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, body)).linear_velocity = vec3f::make(2.0f, 1.0f, -1.0f);
        bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, body)).angular_velocity = vec3f::make(3.0f, 0.0f, -2.0f);
    }

    float worst_position = 0.0f;
    float worst_rotation = 0.0f;
    float worst_drift = 0.0f;
    for (int i = 0; i < 120; i++) {
        step_constraint_scene(scene, DT, vec3f::load(GRAVITY));
        const Vec3f shifted = vec3f::subtract(rigid_body::get_center_of_mass_position(*scene.world, ball2), vec3f::load(offset));
        worst_position = scalar::max(worst_position, vec3f::distance(shifted, rigid_body::get_center_of_mass_position(*scene.world, ball)));
        worst_rotation = scalar::max(worst_rotation, relative_angle(scene, ball, ball2));
        if (i >= 10) worst_drift = scalar::max(worst_drift, vec3f::distance(rigid_body::get_center_of_mass_position(*scene.world, ball2), vec3f::make(6.0f, 9.5f, 0.0f)));
    }
    // the same pose as the fixed constraint's body throughout
    CHECK(ctx, worst_position < 2e-3f);
    CHECK(ctx, worst_rotation < 2e-3f);
    // held: back at the weld after the kick, hanging there under gravity
    CHECK(ctx, worst_drift < 2e-2f);
    CHECK(ctx, vec3f::distance(rigid_body::get_center_of_mass_position(*scene.world, ball2), vec3f::make(6.0f, 9.5f, 0.0f)) < 5e-3f);
    CHECK(ctx, rotation_angle(quatf::multiply(rigid_body::get_quaternion(*scene.world, ball2), quatf::conjugate(quatf::load(tilt)))) < 5e-3f);
    CHECK(ctx, vec3f::length(rigid_body::get_angular_velocity(*scene.world, ball2)) < 1e-2f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_limited_translation(TestCtx &ctx) {
    // a slider along x with limits, every other axis locked
    ConstraintScene scene = make_constraint_scene();
    SixDOFConstraintSettings settings = translation_fixed_settings(ZERO);
    settings.limit_min[0] = -0.2f;
    settings.limit_max[0] = 0.3f;
    for (uint32_t i = 3; i < 6; i++) {
        settings.limit_min[i] = 0.0f;
        settings.limit_max[i] = 0.0f;
    }
    BodyId ball = body_id::INVALID_BODY_ID;
    const SixDOFConstraint *constraint = make_joint(scene, ball, settings);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(3.0f, 1.0f, 0.0f);

    float farthest = 0.0f;
    for (int i = 0; i < 60; i++) {
        step_constraint_scene(scene, DT, vec3f::load(GRAVITY));
        farthest = scalar::max(farthest, vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, ball)));
    }
    CHECK(ctx, farthest < 0.3f + 3.0f * DT);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, ball)), 0.3f, 1e-2f);
    CHECK_NEAR(ctx, constraint->displacement[0], 0.3f, 2e-2f);
    CHECK(ctx, scalar::abs(vec3f::y(rigid_body::get_center_of_mass_position(*scene.world, ball))) < 1e-2f && scalar::abs(vec3f::z(rigid_body::get_center_of_mass_position(*scene.world, ball))) < 1e-2f);
    CHECK(ctx, 2.0f * scalar::acos(scalar::min(1.0f, scalar::abs(quatf::w(rigid_body::get_quaternion(*scene.world, ball))))) < 1e-3f);

    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(-3.0f, 0.0f, 0.0f);
    float nearest = 0.0f;
    for (int i = 0; i < 60; i++) {
        step_constraint_scene(scene, DT, vec3f::load(GRAVITY));
        nearest = scalar::min(nearest, vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, ball)));
    }
    CHECK(ctx, nearest > -0.2f - 3.0f * DT);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, ball)), -0.2f, 1e-2f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_swing_limits(TestCtx &ctx) {
    // translation locked, swing held to a 0.4 radian cone, twist free
    ConstraintScene scene = make_constraint_scene();
    SixDOFConstraintSettings settings = translation_fixed_settings(ZERO);
    settings.limit_max[4] = 0.4f;
    settings.limit_max[5] = 0.4f;
    BodyId ball = body_id::INVALID_BODY_ID;
    const SixDOFConstraint *constraint = make_joint(scene, ball, settings);
    CHECK(ctx, constraint->free_axis == (1u << 3));
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(2.0f, 0.0f, 3.0f);

    float widest = 0.0f;
    for (int i = 0; i < 90; i++) {
        step_constraint_scene(scene, DT, vec3f::zero());
        Quatf swing, twist;
        swing_twist_constraint_part::get_swing_twist(swing, twist, rigid_body::get_quaternion(*scene.world, ball));
        widest = scalar::max(widest, rotation_angle(swing));
    }
    CHECK(ctx, widest < 0.4f + 3.0f * DT);
    CHECK_NEAR(ctx, widest, 0.4f, 3.0f * DT);
    // the twist keeps spinning
    CHECK(ctx, vec3f::length(rigid_body::get_angular_velocity(*scene.world, ball)) > 0.5f);
    CHECK(ctx, vec3f::length(rigid_body::get_center_of_mass_position(*scene.world, ball)) < 1e-3f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_motors(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();

    // a velocity motor on the free x axis, every other axis locked
    SixDOFConstraintSettings settings = translation_fixed_settings(ZERO);
    settings.limit_min[0] = -__FLT_MAX__;
    settings.limit_max[0] = __FLT_MAX__;
    for (uint32_t i = 3; i < 6; i++) {
        settings.limit_min[i] = 0.0f;
        settings.limit_max[i] = 0.0f;
    }
    settings.motor_settings[SixDOFConstraint::Axis::TRANSLATION_X].max_motor_force = 1e6f;
    BodyId ball = body_id::INVALID_BODY_ID;
    SixDOFConstraint *constraint = make_joint(scene, ball, settings);
    six_dof_constraint::set_motor_state(*constraint, SixDOFConstraint::Axis::TRANSLATION_X, MotorState::VELOCITY);
    six_dof_constraint::set_target_velocity_cs(*constraint, vec3f::make(1.5f, 0.0f, 0.0f));
    for (int i = 0; i < 30; i++) step_constraint_scene(scene, DT, vec3f::load(GRAVITY));
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, ball)), 1.5f, 1e-3f);
    CHECK(ctx, scalar::abs(vec3f::y(rigid_body::get_center_of_mass_position(*scene.world, ball))) < 1e-2f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, ball)), 0.75f, 3e-2f);

    // a rotation position motor about z, translation locked and rotation free, settles on the target
    BodyId spinner = body_id::INVALID_BODY_ID;
    SixDOFConstraint *rotor = make_joint(scene, spinner, translation_fixed_settings(ZERO));
    six_dof_constraint::set_motor_state(*rotor, SixDOFConstraint::Axis::ROTATION_Z, MotorState::POSITION);
    six_dof_constraint::set_target_orientation_cs(*rotor, axis_angle(vec3f::make(0.0f, 0.0f, 1.0f), 0.5f));
    for (int i = 0; i < 180; i++) step_constraint_scene(scene, DT, vec3f::zero());
    Vec3f axis;
    const float angle = axis_angle_of(axis, rigid_body::get_quaternion(*scene.world, spinner));
    CHECK_NEAR(ctx, angle, 0.5f, 2e-3f);
    CHECK(ctx, vec3f::distance(axis, vec3f::make(0.0f, 0.0f, 1.0f)) < 1e-3f);
    CHECK(ctx, vec3f::length(rigid_body::get_angular_velocity(*scene.world, spinner)) < 1e-2f);
    release_constraint_scene(scene);
}

static void solve_six_dof_velocities(ConstraintScene &scene, SixDOFConstraint &constraint) { solve_joint_velocities(scene, constraint.base.id, 10); }

static void solve_six_dof_biased(ConstraintScene &scene, SixDOFConstraint &constraint, const Softness &softness) {
    Bodies &bodies = scene.world->bodies;
    const JointContext context = begin_joint_solve(bodies, DT, true);
    prepare_joint(scene, constraint.base.id, context);
    constraint.base.softness = softness;
    six_dof_constraint::solve(constraint, context, true);
}

static SixDOFConstraintSettings all_fixed_settings() {
    SixDOFConstraintSettings settings;
    for (uint32_t i = 0; i < SixDOFConstraint::Axis::NUM; i++) {
        settings.limit_min[i] = 0.0f;
        settings.limit_max[i] = 0.0f;
    }
    return settings;
}

void test_six_dof_constraint_velocity_solve_stops_a_fixed_body_and_leaves_a_free_one(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    SixDOFConstraint *fixed = make_joint(scene, ball, all_fixed_settings());
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(1.0f, 0.0f, 0.0f);
    solve_six_dof_velocities(scene, *fixed);
    CHECK(ctx, vec3f::length(rigid_body::get_linear_velocity(*scene.world, ball)) < 1e-5f);
    CHECK(ctx, vec3f::x(fixed->linear_impulse) < 0.0f);

    BodyId free_ball = body_id::INVALID_BODY_ID;
    SixDOFConstraint *free_joint = make_joint(scene, free_ball, {});
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, free_ball)).linear_velocity = vec3f::make(1.0f, 0.0f, 0.0f);
    solve_six_dof_velocities(scene, *free_joint);
    CHECK(ctx, vec3f::exact_equals(rigid_body::get_linear_velocity(*scene.world, free_ball), vec3f::make(1.0f, 0.0f, 0.0f)));
    CHECK(ctx, vec3f::exact_equals(free_joint->linear_impulse, vec3f::zero()));
    release_constraint_scene(scene);
}

void test_six_dof_constraint_axis_set_change_clears_warm_start(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    SixDOFConstraint *constraint = make_joint(scene, ball, all_fixed_settings());
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    solve_six_dof_velocities(scene, *constraint);
    CHECK(ctx, vec3f::y(constraint->linear_impulse) != 0.0f);

    // still fixed, at another offset: the sets are unchanged
    six_dof_constraint::set_limited_axis(*constraint, SixDOFConstraint::Axis::TRANSLATION_Z, 0.5f, 0.5f);
    CHECK(ctx, vec3f::y(constraint->linear_impulse) != 0.0f);

    // translation x becomes limited: the point block no longer applies
    six_dof_constraint::set_limited_axis(*constraint, SixDOFConstraint::Axis::TRANSLATION_X, -1.0f, 1.0f);
    CHECK(ctx, vec3f::exact_equals(constraint->linear_impulse, vec3f::load(ZERO)));
    CHECK(ctx, vec3f::exact_equals(constraint->angular_impulse, vec3f::load(ZERO)));
    release_constraint_scene(scene);
}

void test_six_dof_constraint_runtime_fixed_and_free_axes(TestCtx &ctx) {
    // a translation axis made fixed at runtime is fixed at 0, and the position solve pulls it there
    {
        ConstraintScene scene = make_constraint_scene();
        BodyId ball = body_id::INVALID_BODY_ID;
        SixDOFConstraint *constraint = make_joint(scene, ball, {});
        bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).center_of_mass_position = vec3f::make(2.0f, vec3f::y(rigid_body::get_center_of_mass_position(*scene.world, ball)), vec3f::z(rigid_body::get_center_of_mass_position(*scene.world, ball)));
        six_dof_constraint::make_fixed_axis(*constraint, SixDOFConstraint::Axis::TRANSLATION_X);
        CHECK(ctx, constraint->limit_min[0] == 0.0f && constraint->limit_max[0] == 0.0f);
        for (uint32_t i = 0; i < 60; i++) step_constraint_scene(scene, DT, vec3f::zero());
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, ball)), 0.0f, 1e-3f);
        release_constraint_scene(scene);
    }

    // a rotation axis made free or fixed at runtime reaches the swing twist part
    {
        ConstraintScene scene = make_constraint_scene();
        BodyId ball = body_id::INVALID_BODY_ID;
        SixDOFConstraintSettings settings;
        settings.limit_min[SixDOFConstraint::Axis::ROTATION_X] = -0.5f;
        settings.limit_max[SixDOFConstraint::Axis::ROTATION_X] = 0.5f;
        SixDOFConstraint *constraint = make_joint(scene, ball, settings);
        const SwingTwistConstraintPart &part = constraint->swing_twist_constraint_part;
        CHECK_NEAR(ctx, part.sin_twist_half_max_angle, scalar::sin(0.25f), 1e-6f);

        // free: the twist limit is at its +-1 sentinel
        six_dof_constraint::make_free_axis(*constraint, SixDOFConstraint::Axis::ROTATION_X);
        CHECK(ctx, constraint->limit_min[3] == -scalar::PI && constraint->limit_max[3] == scalar::PI);
        CHECK(ctx, part.sin_twist_half_min_angle == -1.0f && part.sin_twist_half_max_angle == 1.0f);

        // fixed: locked at 0
        six_dof_constraint::make_fixed_axis(*constraint, SixDOFConstraint::Axis::ROTATION_X);
        CHECK(ctx, constraint->limit_min[3] == 0.0f && constraint->limit_max[3] == 0.0f);
        CHECK(ctx, part.sin_twist_half_min_angle == 0.0f && part.sin_twist_half_max_angle == 0.0f);
        release_constraint_scene(scene);
    }
}

void test_six_dof_constraint_soft_solve_point_takes_the_rotation_velocity(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId base = add_body(scene, MotionType::STATIC, ZERO);
    BodyId ball = add_body(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    SixDOFConstraintSettings settings = all_fixed_settings();
    const ConstraintId id = six_dof_constraint::create(*scene.world, base, ball, settings);
    scene.ids.push(id);
    SixDOFConstraint *constraint = six_dof_constraint::get(*scene.world, id);

    // the ball's center is a unit from the joint; turn it 0.3 about z around the joint: no point error, a rotation error
    bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).quaternion = axis_angle(vec3f::axis_z(), 0.3f);
    bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).center_of_mass_position = vec3f::transform_quat(vec3f::axis_x(), rigid_body::get_quaternion(*scene.world, ball));
    CHECK(ctx, vec3f::length(world_point(scene, ball, constraint->local_space_position2)) < 1e-6f);

    // the rotation block turns the ball back at its error 2 sin(0.15) rad/s, then the point block, splitting by
    // 1/m : r^2/I = 1 : 10, takes 10/11 of that turn back out so the joint point stays still
    solve_six_dof_biased(scene, *constraint, {1.0f, 1.0f, 0.0f});
    const Vec3f r2 = vec3f::subtract(world_point(scene, ball, constraint->local_space_position2), rigid_body::get_center_of_mass_position(*scene.world, ball));
    const Vec3f point_velocity =
        vec3f::add(rigid_body::get_linear_velocity(*scene.world, ball), vec3f::cross(rigid_body::get_angular_velocity(*scene.world, ball), r2));
    CHECK(ctx, vec3f::length(point_velocity) < 1e-5f);
    CHECK_NEAR(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball)), -2.0f * scalar::sin(0.15f) / 11.0f, 1e-5f);

    // over real steps the two parts settle the turn and the point together
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::zero();
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::zero();
    for (int i = 0; i < 60; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK(ctx, rotation_angle(rigid_body::get_quaternion(*scene.world, ball)) < 1e-3f);
    CHECK(ctx, vec3f::length(world_point(scene, ball, constraint->local_space_position2)) < 1e-3f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_fixed_rotation_offsets_euler_zyx(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    SixDOFConstraintSettings settings = all_fixed_settings();
    settings.swing_type = SwingType::PYRAMID;
    settings.limit_min[3] = settings.limit_max[3] = 0.4f;
    settings.limit_min[4] = settings.limit_max[4] = 0.3f;
    SixDOFConstraint *constraint = make_joint(scene, ball, settings);

    // the rest orientation composes the offsets z * y * x
    const Quatf rest = quatf::multiply(axis_angle(vec3f::make(0.0f, 1.0f, 0.0f), 0.3f), axis_angle(vec3f::make(1.0f, 0.0f, 0.0f), 0.4f));
    bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).quaternion = rest;
    for (int i = 0; i < 10; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK(ctx, rotation_angle(quatf::multiply(rigid_body::get_quaternion(*scene.world, ball), quatf::conjugate(rest))) < 1e-4f);
    bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).quaternion = quatf::identity();
    for (int i = 0; i < 60; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK(ctx, rotation_angle(quatf::multiply(rigid_body::get_quaternion(*scene.world, ball), quatf::conjugate(rest))) < 1e-3f);
    CHECK(ctx, constraint->fixed_axis == 0b111111);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_motor_limits_and_targets(TestCtx &ctx) {
    // rotation motors are limited by the motor torque, translation motors by the motor force
    {
        ConstraintScene scene = make_constraint_scene();
        BodyId ball = body_id::INVALID_BODY_ID;
        SixDOFConstraintSettings settings;
        settings.motor_settings[SixDOFConstraint::Axis::ROTATION_X].max_motor_torque = 3.0f;
        settings.motor_settings[SixDOFConstraint::Axis::TRANSLATION_X].max_motor_force = 5.0f;
        SixDOFConstraint *constraint = make_joint(scene, ball, settings);
        six_dof_constraint::set_motor_state(*constraint, SixDOFConstraint::Axis::ROTATION_X, MotorState::VELOCITY);
        six_dof_constraint::set_motor_state(*constraint, SixDOFConstraint::Axis::TRANSLATION_X, MotorState::VELOCITY);
        six_dof_constraint::set_target_angular_velocity_cs(*constraint, vec3f::make(100.0f, 0.0f, 0.0f));
        six_dof_constraint::set_target_velocity_cs(*constraint, vec3f::make(100.0f, 0.0f, 0.0f));
        solve_six_dof_velocities(scene, *constraint);
        const float expected_angular = 3.0f * DT * vec3f::x(bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).motion.inv_inertia_diagonal);
        const float expected_linear = 5.0f * DT * bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).motion.inv_mass;
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_angular_velocity(*scene.world, ball)), expected_angular, expected_angular * 1e-4f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, ball)), expected_linear, expected_linear * 1e-4f);
        release_constraint_scene(scene);
    }

    // a target orientation inside the limits is kept as given, here with w < 0
    {
        ConstraintScene scene = make_constraint_scene();
        BodyId ball = body_id::INVALID_BODY_ID;
        SixDOFConstraint *constraint = make_joint(scene, ball, {});
        const Quatf orientation = quatf::scale(axis_angle(vec3f::make(1.0f, 2.0f, 3.0f), 0.2f), -1.0f);
        six_dof_constraint::set_target_orientation_cs(*constraint, orientation);
        CHECK(ctx, same_bits(constraint->target_orientation, orientation));
        release_constraint_scene(scene);
    }

    // a position motor on x keeps the twist about x of a near half turn about y, a quarter turn though its
    // unnormalized length is tiny (2e-12)
    {
        ConstraintScene scene = make_constraint_scene();
        BodyId ball = body_id::INVALID_BODY_ID;
        SixDOFConstraint *constraint = make_joint(scene, ball, {});
        six_dof_constraint::set_motor_state(*constraint, SixDOFConstraint::Axis::ROTATION_X, MotorState::POSITION);
        constraint->target_orientation = quatf::normalize(quatf::make(1e-6f, 1.0f, 0.0f, 1e-6f));
        solve_six_dof_velocities(scene, *constraint);
        CHECK(ctx, vec3f::x(rigid_body::get_angular_velocity(*scene.world, ball)) > 0.0f);
        release_constraint_scene(scene);
    }
}

void test_six_dof_constraint_position_and_velocity_motors(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    SixDOFConstraintSettings settings;
    // a damping only spring on translation x: dt c / m = 1 halves the target
    const float mass = 1000.0f * 4.0f / 3.0f * scalar::PI * 0.125f;
    settings.motor_settings[SixDOFConstraint::Axis::TRANSLATION_X].spring = {SpringMode::STIFFNESS_AND_DAMPING, 0.0f, mass / DT};
    SixDOFConstraint *constraint = make_joint(scene, ball, settings);
    six_dof_constraint::set_motor_state(*constraint, SixDOFConstraint::Axis::TRANSLATION_X, MotorState::POSITION_AND_VELOCITY);
    six_dof_constraint::set_motor_state(*constraint, SixDOFConstraint::Axis::ROTATION_Z, MotorState::POSITION_AND_VELOCITY);
    six_dof_constraint::set_target_velocity_cs(*constraint, vec3f::make(2.0f, 0.0f, 0.0f));
    six_dof_constraint::set_target_angular_velocity_cs(*constraint, vec3f::make(0.0f, 0.0f, 2.0f));
    solve_six_dof_velocities(scene, *constraint);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, ball)), 1.0f, 1e-4f);
    CHECK(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball)) > 0.0f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_one_free_translation_is_a_slider(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    const Float3 offset = {5.0f, 0.0f, 0.0f};
    BodyId base = add_body(scene, MotionType::STATIC, {0.0f, 10.0f, 0.0f});
    BodyId ball = add_body(scene, MotionType::DYNAMIC, {1.0f, 9.0f, 0.0f});
    BodyId base2 = add_body(scene, MotionType::STATIC, {5.0f, 10.0f, 0.0f});
    BodyId ball2 = add_body(scene, MotionType::DYNAMIC, {6.0f, 9.0f, 0.0f});
    const Vec3f axis = vec3f::normalize(vec3f::make(1.0f, -1.0f, 0.0f));
    const Vec3f normal = vec3f::normalize(vec3f::make(1.0f, 1.0f, 0.0f));
    scene.ids.push(slider_constraint::create(*scene.world, base, ball,
                                             {.point_a = vec3f::make(0.0f, 10.0f, 0.0f), .point_b = vec3f::make(0.0f, 10.0f, 0.0f),
                                              .slider_axis_a = axis, .slider_axis_b = axis, .normal_axis_a = normal, .normal_axis_b = normal}));
    SixDOFConstraintSettings settings;
    settings.point_a = vec3f::make(5.0f, 10.0f, 0.0f);
    settings.point_b = settings.point_a;
    settings.axis_x_a = settings.axis_x_b = axis;
    settings.axis_y_a = settings.axis_y_b = normal;
    for (uint32_t i = 1; i < 6; i++) {
        settings.limit_min[i] = 0.0f;
        settings.limit_max[i] = 0.0f;
    }
    scene.ids.push(six_dof_constraint::create(*scene.world, base2, ball2, settings));
    const BodyId balls[2] = {ball, ball2};
    for (BodyId body : balls) {
        bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, body)).linear_velocity = vec3f::make(1.0f, 2.0f, -1.0f);
        bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, body)).angular_velocity = vec3f::make(1.0f, -0.5f, 2.0f);
    }

    float worst_position = 0.0f;
    float worst_rotation = 0.0f;
    for (int i = 0; i < 60; i++) {
        step_constraint_scene(scene, DT, vec3f::load(GRAVITY));
        const Vec3f shifted = vec3f::subtract(rigid_body::get_center_of_mass_position(*scene.world, ball2), vec3f::load(offset));
        worst_position = scalar::max(worst_position, vec3f::distance(shifted, rigid_body::get_center_of_mass_position(*scene.world, ball)));
        worst_rotation = scalar::max(worst_rotation, relative_angle(scene, ball, ball2));
    }
    CHECK(ctx, worst_position < 1e-4f);
    CHECK(ctx, worst_rotation < 1e-3f);
    const Vec3f slid = vec3f::subtract(rigid_body::get_center_of_mass_position(*scene.world, ball2), vec3f::make(6.0f, 9.0f, 0.0f));
    CHECK(ctx, vec3f::length(slid) > 1.0f);
    CHECK(ctx, vec3f::length(vec3f::subtract(slid, vec3f::scale(axis, vec3f::dot(slid, axis)))) < 1e-2f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_one_locked_translation_holds_its_plane(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    SixDOFConstraintSettings settings;
    settings.limit_min[1] = 0.25f;
    settings.limit_max[1] = 0.25f;
    BodyId ball = body_id::INVALID_BODY_ID;
    make_joint(scene, ball, settings);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(1.0f, 3.0f, -2.0f);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, 0.0f, 4.0f);
    for (int i = 0; i < 60; i++) step_constraint_scene(scene, DT, vec3f::load(GRAVITY));
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_center_of_mass_position(*scene.world, ball)), 0.25f, 1e-3f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, ball)), 1.0f, 1e-3f);
    CHECK_NEAR(ctx, vec3f::z(rigid_body::get_center_of_mass_position(*scene.world, ball)), -2.0f, 1e-3f);
    CHECK(ctx, scalar::abs(vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball))) < 1e-3f);
    CHECK_NEAR(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball)), 4.0f, 1e-3f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_soft_translation_limits(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    SixDOFConstraintSettings settings = translation_fixed_settings(ZERO);
    settings.limit_min[0] = -0.1f;
    settings.limit_max[0] = 0.1f;
    settings.limit_min[1] = 0.0f;
    settings.limit_max[1] = 0.0f;
    settings.limits_spring_settings[0] = {SpringMode::FREQUENCY_AND_DAMPING, 2.0f, 1.0f};
    settings.limits_spring_settings[1] = {SpringMode::FREQUENCY_AND_DAMPING, 2.0f, 1.0f};
    for (uint32_t i = 3; i < 6; i++) {
        settings.limit_min[i] = 0.0f;
        settings.limit_max[i] = 0.0f;
    }
    BodyId ball = body_id::INVALID_BODY_ID;
    make_joint(scene, ball, settings);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(3.0f, 3.0f, 0.0f);

    float farthest_x = 0.0f;
    float farthest_y = 0.0f;
    for (int i = 0; i < 240; i++) {
        step_constraint_scene(scene, DT, vec3f::zero());
        farthest_x = scalar::max(farthest_x, vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, ball)));
        farthest_y = scalar::max(farthest_y, vec3f::y(rigid_body::get_center_of_mass_position(*scene.world, ball)));
    }
    CHECK(ctx, farthest_x > 0.1f + 3.0f * DT);
    CHECK(ctx, farthest_y > 0.05f);
    CHECK(ctx, scalar::abs(vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, ball))) < 0.1f + 2e-2f);
    CHECK(ctx, scalar::abs(vec3f::y(rigid_body::get_center_of_mass_position(*scene.world, ball))) < 1e-2f);
    CHECK(ctx, scalar::abs(vec3f::z(rigid_body::get_center_of_mass_position(*scene.world, ball))) < 1e-4f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_translation_position_drive(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    SixDOFConstraintSettings settings;
    settings.limit_min[1] = settings.limit_max[1] = 0.0f;
    settings.limit_min[2] = settings.limit_max[2] = 0.0f;
    BodyId ball = body_id::INVALID_BODY_ID;
    SixDOFConstraint *constraint = make_joint(scene, ball, settings);
    six_dof_constraint::set_motor_state(*constraint, SixDOFConstraint::Axis::TRANSLATION_X, MotorState::POSITION);
    six_dof_constraint::set_target_position_cs(*constraint, vec3f::make(0.6f, 0.0f, 0.0f));
    for (int i = 0; i < 240; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, ball)), 0.6f, 1e-3f);
    CHECK(ctx, vec3f::length(rigid_body::get_linear_velocity(*scene.world, ball)) < 1e-2f);

    six_dof_constraint::set_motor_state(*constraint, SixDOFConstraint::Axis::TRANSLATION_X, MotorState::OFF);
    six_dof_constraint::set_max_friction(*constraint, SixDOFConstraint::Axis::TRANSLATION_X, 1000.0f);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(2.0f, 0.0f, 0.0f);
    step_constraint_scene(scene, DT, vec3f::zero());
    const float friction_step = 1000.0f * DT * bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).motion.inv_mass;
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, ball)), 2.0f - friction_step, 1e-4f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_pyramid_limits_are_asymmetric(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    SixDOFConstraintSettings settings = translation_fixed_settings(ZERO);
    settings.swing_type = SwingType::PYRAMID;
    settings.limit_min[4] = -0.1f;
    settings.limit_max[4] = 0.5f;
    BodyId ball = body_id::INVALID_BODY_ID;
    make_joint(scene, ball, settings);

    float most = 0.0f;
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, 3.0f, 0.0f);
    for (int i = 0; i < 60; i++) {
        step_constraint_scene(scene, DT, vec3f::zero());
        most = scalar::max(most, axis_angle_of_about(rigid_body::get_quaternion(*scene.world, ball), vec3f::axis_y()));
    }
    CHECK(ctx, most < 0.5f + 3.0f * DT);
    CHECK_NEAR(ctx, axis_angle_of_about(rigid_body::get_quaternion(*scene.world, ball), vec3f::axis_y()), 0.5f, 2e-2f);

    float least = 0.0f;
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, -3.0f, 0.0f);
    for (int i = 0; i < 60; i++) {
        step_constraint_scene(scene, DT, vec3f::zero());
        least = scalar::min(least, axis_angle_of_about(rigid_body::get_quaternion(*scene.world, ball), vec3f::axis_y()));
    }
    CHECK(ctx, least > -0.1f - 3.0f * DT);
    CHECK_NEAR(ctx, axis_angle_of_about(rigid_body::get_quaternion(*scene.world, ball), vec3f::axis_y()), -0.1f, 2e-2f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_twist_fixed_at_an_offset(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    SixDOFConstraintSettings settings = translation_fixed_settings(ZERO);
    settings.limit_min[3] = 0.4f;
    settings.limit_max[3] = 0.4f;
    BodyId ball = body_id::INVALID_BODY_ID;
    SixDOFConstraint *constraint = make_joint(scene, ball, settings);
    CHECK(ctx, constraint->fixed_axis == 0b001111);
    for (int i = 0; i < 120; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, axis_angle_of_about(rigid_body::get_quaternion(*scene.world, ball), vec3f::axis_x()), 0.4f, 1e-3f);
    CHECK(ctx, vec3f::length(rigid_body::get_angular_velocity(*scene.world, ball)) < 1e-2f);
    release_constraint_scene(scene);
}

void test_six_dof_constraint_holds_its_translation_limits_against_a_velocity_motor(TestCtx &ctx) {
    const float speeds[3] = {2.0f, 3.1f, 0.7f};
    uint32_t held = 0;
    for (uint32_t limit_index = 0; limit_index < 60; limit_index++) {
        for (uint32_t speed_index = 0; speed_index < 3; speed_index++) {
            const float limit = 0.3f + 0.047f * (float)limit_index;
            ConstraintScene scene = make_constraint_scene();
            SixDOFConstraintSettings settings = translation_fixed_settings(ZERO);
            settings.limit_min[0] = -limit;
            settings.limit_max[0] = limit;
            for (uint32_t i = 3; i < 6; i++) {
                settings.limit_min[i] = 0.0f;
                settings.limit_max[i] = 0.0f;
            }
            settings.motor_settings[SixDOFConstraint::Axis::TRANSLATION_X].max_motor_force = 3e5f;
            BodyId ball = body_id::INVALID_BODY_ID;
            SixDOFConstraint *constraint = make_joint(scene, ball, settings);
            six_dof_constraint::set_motor_state(*constraint, SixDOFConstraint::Axis::TRANSLATION_X, MotorState::VELOCITY);
            six_dof_constraint::set_target_velocity_cs(*constraint, vec3f::make(speeds[speed_index], 0.0f, 0.0f));

            LimitHold hold;
            for (int i = 0; i < 900; i++) {
                step_constraint_scene(scene, DT, vec3f::zero());
                observe_limit_hold(hold, i >= 600, scalar::abs(vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, ball))) - limit,
                                   constraint->motor_impulses[SixDOFConstraint::Axis::TRANSLATION_X]);
            }
            const float substep_time = DT / (float)scene.world->settings.solver.substeps;
            if (limit_held(hold, 1e-2f, 3e5f * substep_time)) held++;
            release_constraint_scene(scene);
        }
    }
    CHECK(ctx, held == 180);
}
