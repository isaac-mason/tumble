#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "physics/constraints/constraint_test_scene.h"
#include "tumble/physics/constraints/hinge_constraint.h"
#include "test.h"
#include "test_math.h"


static const Float3 GRAVITY = {0.0f, -9.81f, 0.0f};
static const Float3 ZERO = {0.0f, 0.0f, 0.0f};
static const float DT = 1.0f / 60.0f;
/** the scene's sphere: 2/5 m r^2 with m = 1000 * 4/3 pi 0.125 and r = 0.5 */
static const float SPHERE_INERTIA = 0.4f * (1000.0f * 4.0f / 3.0f * scalar::PI * 0.125f) * 0.25f;

/** a ball on a static base, both centered on the pivot, hinged about world z */
static HingeConstraint *make_spinner(ConstraintScene &scene, BodyId &ball, const HingeConstraintSettings &extra) {
    BodyId base = add_body(scene, MotionType::STATIC, ZERO);
    ball = add_body(scene, MotionType::DYNAMIC, ZERO);
    HingeConstraintSettings settings = extra;
    settings.hinge_axis_a = vec3f::axis_z();
    settings.hinge_axis_b = vec3f::axis_z();
    settings.normal_axis_a = vec3f::axis_x();
    settings.normal_axis_b = vec3f::axis_x();
    const ConstraintId id = hinge_constraint::create(*scene.world, base, ball, settings);
    scene.ids.push(id);
    return hinge_constraint::get(*scene.world, id);
}

void test_hinge_constraint_create(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId a = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f}, stored_axis_angle(vec3f::make(0.0f, 0.0f, 1.0f), scalar::PI / 2.0f));
    BodyId b = add_body(scene, MotionType::DYNAMIC, {2.0f, 0.0f, 0.0f}, stored_axis_angle(vec3f::make(1.0f, 1.0f, 0.0f), 0.6f));

    // world space: axes normalized and taken to body space, positions relative to the centers of mass
    const ConstraintId id = hinge_constraint::create(*scene.world, a, b,
                                                                    {.point_a = vec3f::make(1.0f, 0.0f, 0.0f),
                                                                     .point_b = vec3f::make(1.0f, 0.0f, 0.0f),
                                                                     .hinge_axis_a = vec3f::make(0.0f, 0.0f, 3.0f),
                                                                     .hinge_axis_b = vec3f::make(0.0f, 0.0f, 3.0f),
                                                                     .normal_axis_a = vec3f::make(2.0f, 0.0f, 0.0f),
                                                                     .normal_axis_b = vec3f::make(2.0f, 0.0f, 0.0f),
                                                                     .limits_min = -scalar::PI,
                                                                     .limits_max = 1.0f});
    HingeConstraint *constraint = hinge_constraint::get(*scene.world, id);
    CHECK(ctx, constraint != nullptr && constraint_id::type(id) == ConstraintType::HINGE);
    CHECK(ctx, bodies::get(scene.world->bodies, a)->constraint_ids.length == 1 && bodies::get(scene.world->bodies, b)->constraint_ids.length == 1);
    // a is turned a quarter about z: world +x is its body -y, world z stays z
    CHECK(ctx, vec3f::distance(constraint->local_space_normal_axis1, vec3f::make(0.0f, -1.0f, 0.0f)) < 1e-5f);
    CHECK(ctx, vec3f::distance(constraint->local_space_hinge_axis1, vec3f::make(0.0f, 0.0f, 1.0f)) < 1e-5f);
    CHECK(ctx, vec3f::distance(world_point(scene, a, constraint->local_space_position1), vec3f::make(1.0f, 0.0f, 0.0f)) < 1e-5f);
    CHECK(ctx, vec3f::distance(world_point(scene, b, constraint->local_space_position2), vec3f::make(1.0f, 0.0f, 0.0f)) < 1e-5f);
    // a lower limit of -pi with an upper limit below pi keeps the hinge limited
    CHECK(ctx, constraint->has_limits);
    CHECK(ctx, constraint->limits_min == -scalar::PI && constraint->limits_max == 1.0f);

    // the rest pose is angle 0, and turning b about the world hinge axis turns the angle by as much
    prepare_joint(scene, constraint->base.id);
    CHECK_NEAR(ctx, hinge_constraint::get_current_angle(*constraint), 0.0f, 1e-5f);
    rotate_body(scene, b, axis_angle(vec3f::make(0.0f, 0.0f, 1.0f), 0.3f));
    prepare_joint(scene, constraint->base.id);
    CHECK_NEAR(ctx, hinge_constraint::get_current_angle(*constraint), 0.3f, 1e-5f);
    CHECK(ctx, vec3f::distance(constraint->rotation_axis, vec3f::make(0.0f, 0.0f, 1.0f)) < 1e-5f);

    // the full circle is no limits
    const ConstraintId free_id = hinge_constraint::create(*scene.world, a, b, {});
    const HingeConstraint *free_hinge = hinge_constraint::get(*scene.world, free_id);
    CHECK(ctx, !free_hinge->has_limits && free_hinge->limits_min == -scalar::PI && free_hinge->limits_max == scalar::PI);
    CHECK(ctx, free_hinge->motor_state == MotorState::OFF);

    // local space: as given, and the angle of unrotated bodies with matching axes is 0
    BodyId c = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId d = add_body(scene, MotionType::DYNAMIC, {0.0f, 1.0f, 0.0f});
    const ConstraintId local_id =
        hinge_constraint::create(*scene.world, c, d,
                                 {.point_a = vec3f::make(0.0f, 0.5f, 0.0f),
                                  .point_b = vec3f::make(0.0f, -0.5f, 0.0f),
                                  .hinge_axis_a = vec3f::axis_x(),
                                  .hinge_axis_b = vec3f::axis_x(),
                                  .normal_axis_a = vec3f::axis_y(),
                                  .normal_axis_b = vec3f::axis_y(),
                                  .space = ConstraintSpace::LOCAL,
                                  .limits_min = -1.0f,
                                  .limits_max = 1.0f});
    HingeConstraint *local = hinge_constraint::get(*scene.world, local_id);
    CHECK(ctx, vec3f::exact_equals(local->local_space_position1, vec3f::make(0.0f, 0.5f, 0.0f)));
    CHECK(ctx, vec3f::exact_equals(local->local_space_hinge_axis2, vec3f::make(1.0f, 0.0f, 0.0f)));
    CHECK(ctx, same_bits(local->local_space_frame1, local->local_space_frame2));
    prepare_joint(scene, local->base.id);
    CHECK(ctx, scalar::abs(hinge_constraint::get_current_angle(*local)) < 1e-6f);
    bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, d)).quaternion = axis_angle(vec3f::axis_x(), -0.4f);
    prepare_joint(scene, local->base.id);
    CHECK_NEAR(ctx, hinge_constraint::get_current_angle(*local), -0.4f, 1e-4f);

    // another type's id is not a hinge
    CHECK(ctx, hinge_constraint::get(*scene.world, constraint_id::ser(0, ConstraintType::SLIDER, 0)) == nullptr);
    release_constraint_scene(scene);
}

void test_hinge_constraint_setters(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    HingeConstraint *constraint = make_spinner(scene, ball, {});
    CHECK(ctx, !constraint->has_limits);

    // without limits the target angle is free
    hinge_constraint::set_target_angle(*constraint, 2.5f);
    CHECK(ctx, constraint->target_angle == 2.5f);

    // limits are stored as given; set_target_angle clamps to them, set_limits leaves the target alone
    hinge_constraint::set_limits(*constraint, -0.2f, scalar::PI);
    CHECK(ctx, constraint->has_limits);
    CHECK(ctx, constraint->limits_min == -0.2f && constraint->limits_max == scalar::PI);
    hinge_constraint::set_target_angle(*constraint, -1.0f);
    CHECK(ctx, constraint->target_angle == -0.2f);
    hinge_constraint::set_limits(*constraint, -0.1f, 0.1f);
    CHECK(ctx, constraint->target_angle == -0.2f);
    hinge_constraint::set_target_angle(*constraint, -1.0f);
    CHECK(ctx, constraint->target_angle == -0.1f);
    hinge_constraint::set_limits(*constraint, -scalar::PI, scalar::PI);
    CHECK(ctx, !constraint->has_limits);

    hinge_constraint::set_motor_state(*constraint, MotorState::VELOCITY);
    hinge_constraint::set_target_angular_velocity(*constraint, 1.5f);
    CHECK(ctx, constraint->motor_state == MotorState::VELOCITY && constraint->target_angular_velocity == 1.5f);
    release_constraint_scene(scene);
}

void test_hinge_constraint_holds_axis(TestCtx &ctx) {
    // a pendulum on a hinge about z, kicked out of its plane and spun about the other axes
    ConstraintScene scene = make_constraint_scene();
    BodyId pivot = add_body(scene, MotionType::STATIC, ZERO);
    BodyId ball = add_body(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    const ConstraintId id = hinge_constraint::create(
        *scene.world, pivot, ball,
        {.hinge_axis_a = vec3f::axis_z(), .hinge_axis_b = vec3f::axis_z(), .normal_axis_a = vec3f::axis_x(), .normal_axis_b = vec3f::axis_x()});
    scene.ids.push(id);
    const HingeConstraint *constraint = hinge_constraint::get(*scene.world, id);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, 0.0f, 2.0f);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(2.0f, 3.0f, 0.0f);

    float worst_axis = 0.0f;
    float worst_anchor = 0.0f;
    for (int i = 0; i < 180; i++) {
        step_constraint_scene(scene, DT, vec3f::load(GRAVITY));
        const Vec3f axis2 = vec3f::transform_quat(constraint->local_space_hinge_axis2, rigid_body::get_quaternion(*scene.world, ball));
        worst_axis = scalar::max(worst_axis, vec3f::distance(axis2, vec3f::make(0.0f, 0.0f, 1.0f)));
        worst_anchor = scalar::max(worst_anchor, vec3f::length(world_point(scene, ball, constraint->local_space_position2)));
    }
    // the axes stay aligned and the anchor on the pivot, after the first step's correction
    CHECK(ctx, worst_axis < 2e-2f);
    CHECK(ctx, worst_anchor < 2e-2f);
    // it swings in the plane: no motion along z, and it turns about z only
    CHECK(ctx, scalar::abs(vec3f::z(rigid_body::get_center_of_mass_position(*scene.world, ball))) < 1e-2f);
    CHECK(ctx, scalar::abs(vec3f::z(rigid_body::get_linear_velocity(*scene.world, ball))) < 1e-2f);
    CHECK(ctx, scalar::abs(vec3f::x(rigid_body::get_angular_velocity(*scene.world, ball))) < 1e-2f);
    CHECK(ctx, scalar::abs(vec3f::y(rigid_body::get_angular_velocity(*scene.world, ball))) < 1e-2f);
    CHECK_NEAR(ctx, vec3f::length(rigid_body::get_center_of_mass_position(*scene.world, ball)), 1.0f, 1e-2f);
    // it fell: the pendulum is moving
    CHECK(ctx, vec3f::y(rigid_body::get_center_of_mass_position(*scene.world, ball)) < -0.1f);
    release_constraint_scene(scene);
}

void test_hinge_constraint_limits(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    HingeConstraint *constraint = make_spinner(scene, ball, {.limits_min = -0.5f, .limits_max = 0.5f});
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, 0.0f, 3.0f);

    float widest = 0.0f;
    for (int i = 0; i < 90; i++) {
        step_constraint_scene(scene, DT, vec3f::zero());
        widest = scalar::max(widest, hinge_constraint::get_current_angle(*constraint));
    }
    // it stops at the upper limit, overshooting by at most one step's turn
    CHECK(ctx, widest < 0.5f + 3.0f * DT);
    CHECK_NEAR(ctx, hinge_constraint::get_current_angle(*constraint), 0.5f, 1e-2f);
    CHECK(ctx, scalar::abs(vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball))) < 1e-2f);
    CHECK(ctx, constraint->upper_impulse >= 0.0f && constraint->lower_impulse == 0.0f);

    // and the other way to the lower limit
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, 0.0f, -3.0f);
    float lowest = 0.0f;
    for (int i = 0; i < 90; i++) {
        step_constraint_scene(scene, DT, vec3f::zero());
        lowest = scalar::min(lowest, hinge_constraint::get_current_angle(*constraint));
    }
    CHECK(ctx, lowest > -0.5f - 3.0f * DT);
    CHECK_NEAR(ctx, hinge_constraint::get_current_angle(*constraint), -0.5f, 1e-2f);
    CHECK(ctx, constraint->lower_impulse >= 0.0f && constraint->upper_impulse == 0.0f);
    release_constraint_scene(scene);
}

void test_hinge_constraint_velocity_motor(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    HingeConstraint *constraint = make_spinner(scene, ball, {.motor_settings = {.max_motor_torque = 1e6f}});
    hinge_constraint::set_motor_state(*constraint, MotorState::VELOCITY);
    hinge_constraint::set_target_angular_velocity(*constraint, 2.0f);

    // a strong motor reaches its target speed in a step and holds it
    step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball)), 2.0f, 1e-3f);
    for (int i = 0; i < 59; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball)), 2.0f, 1e-4f);
    CHECK(ctx, scalar::abs(vec3f::x(rigid_body::get_angular_velocity(*scene.world, ball))) < 1e-4f);
    // it turned 2 radians in the second
    const Vec3f normal2 = vec3f::transform_quat(vec3f::axis_x(), rigid_body::get_quaternion(*scene.world, ball));
    CHECK_NEAR(ctx, scalar::atan2(vec3f::y(normal2), vec3f::x(normal2)), 2.0f, 1e-2f);

    // a torque limit of I rad/s^2 accelerates it from rest at 1 rad/s^2
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::zero();
    hinge_constraint::reset_warm_start(*constraint);
    constraint->motor_settings.max_motor_torque = SPHERE_INERTIA;
    for (int i = 0; i < 60; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball)), 1.0f, 1e-3f);
    release_constraint_scene(scene);
}

void test_hinge_constraint_position_motor(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    HingeConstraint *constraint = make_spinner(scene, ball, {.limits_min = -1.0f, .limits_max = 1.0f});
    hinge_constraint::set_motor_state(*constraint, MotorState::POSITION);
    // clamped to the limits
    hinge_constraint::set_target_angle(*constraint, 2.0f);
    CHECK(ctx, constraint->target_angle == 1.0f);
    hinge_constraint::set_target_angle(*constraint, 0.8f);

    // the default 2 hz critically damped spring settles on the target
    for (int i = 0; i < 180; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, hinge_constraint::get_current_angle(*constraint), 0.8f, 2e-3f);
    CHECK(ctx, scalar::abs(vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball))) < 1e-2f);

    // a motor with no spring does nothing
    constraint->motor_settings.spring.frequency_or_stiffness = 0.0f;
    hinge_constraint::set_target_angle(*constraint, 0.0f);
    for (int i = 0; i < 30; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK(ctx, constraint->drive_impulse == 0.0f);
    release_constraint_scene(scene);
}

void test_hinge_constraint_friction(TestCtx &ctx) {
    // a friction torque of I slows a free spin by 1 rad/s each second
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    make_spinner(scene, ball, {.max_friction_torque = SPHERE_INERTIA});
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, 0.0f, 3.0f);
    for (int i = 0; i < 60; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball)), 2.0f, 1e-3f);
    // and stops it without turning it back
    for (int i = 0; i < 180; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK(ctx, scalar::abs(vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball))) < 1e-4f);
    release_constraint_scene(scene);
}

static void solve_hinge_velocities(ConstraintScene &scene, HingeConstraint &constraint) { solve_joint_velocities(scene, constraint.base.id, 10); }

void test_hinge_constraint_local_space_rest_with_rotated_bodies(TestCtx &ctx) {
    // the hinge frame in world space is normal +x, hinge +z; each body sees it through its own rotation
    const Float4 rotations[2][2] = {
        {{0.0f, 0.0f, 0.0f, 1.0f}, stored_axis_angle(vec3f::make(0.0f, 0.0f, 1.0f), -scalar::PI / 2.0f)},
        {stored_axis_angle(vec3f::make(1.0f, 1.0f, 0.0f), 0.7f), stored_axis_angle(vec3f::make(0.0f, 1.0f, 2.0f), -1.3f)},
    };
    const Vec3f world_normal = vec3f::axis_x();
    const Vec3f world_hinge = vec3f::axis_z();
    for (uint32_t c = 0; c < 2; c++) {
        ConstraintScene scene = make_constraint_scene();
        BodyId a = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f}, rotations[c][0]);
        BodyId b = add_body(scene, MotionType::DYNAMIC, {0.0f, 2.0f, 0.0f}, rotations[c][1]);
        const Quatf inv_a = quatf::conjugate(rigid_body::get_quaternion(*scene.world, a));
        const Quatf inv_b = quatf::conjugate(rigid_body::get_quaternion(*scene.world, b));

        HingeConstraintSettings settings;
        settings.space = ConstraintSpace::LOCAL;
        settings.point_a = vec3f::make(0.0f, 1.0f, 0.0f);
        settings.point_b = vec3f::make(0.0f, -1.0f, 0.0f);
        settings.hinge_axis_a = vec3f::transform_quat(world_hinge, inv_a);
        settings.hinge_axis_b = vec3f::transform_quat(world_hinge, inv_b);
        settings.normal_axis_a = vec3f::transform_quat(world_normal, inv_a);
        settings.normal_axis_b = vec3f::transform_quat(world_normal, inv_b);
        settings.max_friction_torque = 1.0f;
        const ConstraintId id = hinge_constraint::create(*scene.world, a, b, settings);
        HingeConstraint *constraint = hinge_constraint::get(*scene.world, id);

        prepare_joint(scene, constraint->base.id);
        CHECK_NEAR(ctx, hinge_constraint::get_current_angle(*constraint), 0.0f, 1e-5f);

        // turning body b about the world hinge axis turns the angle by as much
        rotate_body(scene, b, axis_angle(world_hinge, 0.3f));
        prepare_joint(scene, constraint->base.id);
        CHECK_NEAR(ctx, hinge_constraint::get_current_angle(*constraint), 0.3f, 1e-5f);
        release_constraint_scene(scene);
    }
}

void test_hinge_constraint_axes_a_hair_apart(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId base = add_body(scene, MotionType::STATIC, ZERO);
    BodyId ball = add_body(scene, MotionType::DYNAMIC, ZERO);
    // body 2's normal is turned by a hair about the hinge
    const float angle = 9e-7f;
    HingeConstraintSettings settings;
    settings.space = ConstraintSpace::LOCAL;
    settings.hinge_axis_a = vec3f::axis_z();
    settings.hinge_axis_b = vec3f::axis_z();
    settings.normal_axis_a = vec3f::axis_x();
    settings.normal_axis_b = vec3f::make(scalar::cos(angle), scalar::sin(angle), 0.0f);
    const ConstraintId id = hinge_constraint::create(*scene.world, base, ball, settings);
    const HingeConstraint *hair = hinge_constraint::get(*scene.world, id);
    const Quatf relative = quatf::multiply(quatf::conjugate(hair->local_space_frame1), hair->local_space_frame2);
    CHECK(ctx, quatf::z(relative) != 0.0f);
    CHECK_NEAR(ctx, quatf::z(relative), angle / 2.0f, 1e-8f);
    release_constraint_scene(scene);
}

void test_hinge_constraint_position_and_velocity_motor(TestCtx &ctx) {
    // with a frequency spring the motor drives the angular velocity at the target angle
    {
        ConstraintScene scene = make_constraint_scene();
        BodyId ball = body_id::INVALID_BODY_ID;
        HingeConstraint *constraint = make_spinner(scene, ball, {});
        hinge_constraint::set_motor_state(*constraint, MotorState::POSITION_AND_VELOCITY);
        hinge_constraint::set_target_angular_velocity(*constraint, 2.0f);
        hinge_constraint::set_target_angle(*constraint, 0.0f);
        solve_hinge_velocities(scene, *constraint);
        CHECK(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball)) > 0.0f);
        release_constraint_scene(scene);
    }

    // a damping only spring is a soft velocity drive: w = w_target (dt c / I) / (dt c / I + 1); dt c / I = 1 halves it
    {
        ConstraintScene scene = make_constraint_scene();
        BodyId ball = body_id::INVALID_BODY_ID;
        HingeConstraintSettings settings;
        settings.motor_settings.spring = {SpringMode::STIFFNESS_AND_DAMPING, 0.0f, SPHERE_INERTIA / DT};
        HingeConstraint *constraint = make_spinner(scene, ball, settings);
        hinge_constraint::set_motor_state(*constraint, MotorState::POSITION_AND_VELOCITY);
        hinge_constraint::set_target_angular_velocity(*constraint, 2.0f);
        solve_hinge_velocities(scene, *constraint);
        CHECK_NEAR(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball)), 1.0f, 1e-4f);
        release_constraint_scene(scene);
    }
}

void test_hinge_constraint_drives_a_body_turning_only_about_its_axis(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId base = add_body(scene, MotionType::STATIC, ZERO);
    RigidBodySettings wheel_settings;
    wheel_settings.shape = sphere::create({.radius = 0.5f});
    wheel_settings.object_layer = scene.layer;
    wheel_settings.motion_type = MotionType::DYNAMIC;
    wheel_settings.allowed_degrees_of_freedom = dof::dof(true, true, true, false, false, true);
    wheel_settings.angular_damping = 0.0f;
    BodyId wheel = rigid_body::create(*scene.world, wheel_settings);
    HingeConstraintSettings settings;
    settings.hinge_axis_a = vec3f::axis_z();
    settings.hinge_axis_b = vec3f::axis_z();
    settings.normal_axis_a = vec3f::axis_x();
    settings.normal_axis_b = vec3f::axis_x();
    settings.limits_min = -1.0f;
    settings.limits_max = 1.0f;
    settings.motor_settings.max_motor_torque = 3e4f;
    const ConstraintId id = hinge_constraint::create(*scene.world, base, wheel, settings);
    scene.ids.push(id);
    HingeConstraint *constraint = hinge_constraint::get(*scene.world, id);
    hinge_constraint::set_motor_state(*constraint, MotorState::VELOCITY);
    hinge_constraint::set_target_angular_velocity(*constraint, 2.0f);

    step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, wheel)), 2.0f, 1e-3f);
    for (int i = 0; i < 90; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK(ctx, hinge_constraint::get_current_angle(*constraint) < 1.0f + 1e-2f);
    CHECK(ctx, scalar::abs(vec3f::z(rigid_body::get_angular_velocity(*scene.world, wheel))) < 1e-2f);
    release_constraint_scene(scene);
}

void test_hinge_constraint_holds_its_limits_against_a_velocity_motor(TestCtx &ctx) {
    const float speeds[3] = {2.0f, 3.1f, 0.7f};
    uint32_t held = 0;
    for (uint32_t limit_index = 0; limit_index < 60; limit_index++) {
        for (uint32_t speed_index = 0; speed_index < 3; speed_index++) {
            const float limit = 0.3f + 0.047f * (float)limit_index;
            ConstraintScene scene = make_constraint_scene();
            BodyId ball = body_id::INVALID_BODY_ID;
            HingeConstraint *constraint = make_spinner(scene, ball, {.limits_min = -limit, .limits_max = limit, .motor_settings = {.max_motor_torque = 3e4f}});
            hinge_constraint::set_motor_state(*constraint, MotorState::VELOCITY);
            hinge_constraint::set_target_angular_velocity(*constraint, speeds[speed_index]);

            LimitHold hold;
            for (int i = 0; i < 900; i++) {
                step_constraint_scene(scene, DT, vec3f::zero());
                observe_limit_hold(hold, i >= 600, scalar::abs(hinge_constraint::get_current_angle(*constraint)) - limit, constraint->motor_impulse);
            }
            const float substep_time = DT / (float)scene.world->settings.solver.substeps;
            if (limit_held(hold, 1e-2f, 3e4f * substep_time)) held++;
            release_constraint_scene(scene);
        }
    }
    CHECK(ctx, held == 180);
}
