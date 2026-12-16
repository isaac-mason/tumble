#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "physics/constraints/constraint_test_scene.h"
#include "tumble/physics/constraints/swing_twist_constraint.h"
#include "test.h"
#include "test_math.h"


static const Float3 GRAVITY = {0.0f, -9.81f, 0.0f};
static const Float3 ZERO = {0.0f, 0.0f, 0.0f};
static const float DT = 1.0f / 60.0f;
/** the scene's sphere: 2/5 m r^2 with m = 1000 * 4/3 pi 0.125 and r = 0.5 */
static const float SPHERE_INERTIA = 0.4f * (1000.0f * 4.0f / 3.0f * scalar::PI * 0.125f) * 0.25f;

struct SwingTwistAngles {
    float swing;
    float twist;
};

/** the swing angle (away from the twist axis) and signed twist angle of the constraint's current rotation */
static SwingTwistAngles angles(const SwingTwistConstraint &constraint, const Bodies &bodies) {
    Quatf swing, twist;
    swing_twist_constraint_part::get_swing_twist(swing, twist, swing_twist_constraint::get_rotation_in_constraint_space(constraint, bodies));
    return {2.0f * scalar::acos(scalar::min(1.0f, scalar::abs(quatf::w(swing)))), 2.0f * scalar::atan2(quatf::x(twist), quatf::w(twist))};
}

/** a ball on a static base, both centered on the pivot, twist axis world x, plane axis world z */
static SwingTwistConstraint *make_joint(ConstraintScene &scene, BodyId &ball,
                                        const SwingTwistConstraintSettings &settings) {
    BodyId base = add_body(scene, MotionType::STATIC, ZERO);
    ball = add_body(scene, MotionType::DYNAMIC, ZERO);
    const ConstraintId id = swing_twist_constraint::create(*scene.world, base, ball, settings);
    scene.ids.push(id);
    return swing_twist_constraint::get(*scene.world, id);
}

void test_swing_twist_constraint_create(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId a = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f}, stored_axis_angle(vec3f::make(0.0f, 0.0f, 1.0f), scalar::PI / 2.0f));
    BodyId b = add_body(scene, MotionType::DYNAMIC, {0.0f, -2.0f, 0.0f}, stored_axis_angle(vec3f::make(1.0f, 1.0f, 0.0f), 0.6f));

    // world space: twist down, plane along x; the constraint frames taken to each body's space
    const ConstraintId id =
        swing_twist_constraint::create(*scene.world, a, b,
                                       {.point_a = vec3f::make(0.0f, -1.0f, 0.0f),
                                        .point_b = vec3f::make(0.0f, -1.0f, 0.0f),
                                        .twist_axis_a = vec3f::make(0.0f, -2.0f, 0.0f),
                                        .plane_axis_a = vec3f::make(3.0f, 0.0f, 0.0f),
                                        .twist_axis_b = vec3f::make(0.0f, -2.0f, 0.0f),
                                        .plane_axis_b = vec3f::make(3.0f, 0.0f, 0.0f),
                                        .normal_half_cone_angle = 0.5f,
                                        .plane_half_cone_angle = 0.25f,
                                        .twist_min_angle = -0.1f,
                                        .twist_max_angle = 0.2f});
    SwingTwistConstraint *constraint = swing_twist_constraint::get(*scene.world, id);
    CHECK(ctx, constraint != nullptr && constraint_id::type(id) == ConstraintType::SWING_TWIST);
    CHECK(ctx, bodies::get(scene.world->bodies, a)->constraint_ids.length == 1 && bodies::get(scene.world->bodies, b)->constraint_ids.length == 1);
    CHECK(ctx, vec3f::distance(world_point(scene, a, constraint->local_space_position1), vec3f::make(0.0f, -1.0f, 0.0f)) < 1e-5f);
    CHECK(ctx, vec3f::distance(world_point(scene, b, constraint->local_space_position2), vec3f::make(0.0f, -1.0f, 0.0f)) < 1e-5f);

    // constraint x is the twist axis and z the plane axis, in world space through either body
    const Vec3f twist1 = vec3f::transform_quat(vec3f::axis_x(), quatf::multiply(rigid_body::get_quaternion(*scene.world, a), constraint->constraint_to_body1));
    CHECK(ctx, vec3f::distance(twist1, vec3f::make(0.0f, -1.0f, 0.0f)) < 1e-5f);
    const Vec3f plane2 = vec3f::transform_quat(vec3f::axis_z(), quatf::multiply(rigid_body::get_quaternion(*scene.world, b), constraint->constraint_to_body2));
    CHECK(ctx, vec3f::distance(plane2, vec3f::make(1.0f, 0.0f, 0.0f)) < 1e-5f);

    // the rest pose is the identity in constraint space
    const SwingTwistAngles rest = angles(*constraint, scene.world->bodies);
    CHECK(ctx, rest.swing < 1e-3f && scalar::abs(rest.twist) < 1e-3f);

    const Quatf frame1 = quatf::multiply(rigid_body::get_quaternion(*scene.world, a), constraint->local_space_frame1);
    CHECK(ctx, vec3f::distance(vec3f::transform_quat(vec3f::axis_z(), frame1), vec3f::make(0.0f, -1.0f, 0.0f)) < 1e-5f);
    CHECK(ctx, vec3f::distance(vec3f::transform_quat(vec3f::axis_y(), frame1), vec3f::make(1.0f, 0.0f, 0.0f)) < 1e-5f);
    const Quatf frame2 = quatf::multiply(rigid_body::get_quaternion(*scene.world, b), constraint->local_space_frame2);
    CHECK(ctx, vec3f::distance(vec3f::transform_quat(vec3f::axis_z(), frame2), vec3f::make(0.0f, -1.0f, 0.0f)) < 1e-5f);

    CHECK(ctx, constraint->rotation_flags == 0);
    swing_twist_constraint::set_normal_half_cone_angle(*constraint, 0.3f);
    swing_twist_constraint::set_plane_half_cone_angle(*constraint, 0.6f);
    swing_twist_constraint::set_twist_min_angle(*constraint, -0.4f);
    swing_twist_constraint::set_twist_max_angle(*constraint, 0.4f);
    CHECK(ctx, constraint->normal_half_cone_angle == 0.3f && constraint->plane_half_cone_angle == 0.6f);
    CHECK(ctx, constraint->twist_min_angle == -0.4f && constraint->twist_max_angle == 0.4f);
    swing_twist_constraint::set_plane_half_cone_angle(*constraint, 0.0f);
    CHECK(ctx, constraint->rotation_flags == SwingTwistConstraintPart::RotationFlags::SWING_Y_LOCKED);

    // local space positions are as given
    const ConstraintId local_id = swing_twist_constraint::create(
        *scene.world, a, b, {.point_a = vec3f::make(0.5f, 0.0f, 0.0f), .space = ConstraintSpace::LOCAL});
    const SwingTwistConstraint *local = swing_twist_constraint::get(*scene.world, local_id);
    CHECK(ctx, vec3f::exact_equals(local->local_space_position1, vec3f::make(0.5f, 0.0f, 0.0f)));
    CHECK(ctx, same_rotation(local->constraint_to_body1, quatf::make(0.0f, 0.0f, 0.0f, 1.0f)));
    CHECK(ctx, swing_twist_constraint::get(*scene.world, constraint_id::ser(0, ConstraintType::CONE, 0)) == nullptr);
    release_constraint_scene(scene);
}

void test_swing_twist_constraint_target_orientation(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    SwingTwistConstraint *constraint = make_joint(scene, ball,
                                                  {.normal_half_cone_angle = 0.4f,
                                                   .plane_half_cone_angle = 0.4f,
                                                   .twist_min_angle = -0.3f,
                                                   .twist_max_angle = 0.3f});

    // inside the limits the target is kept as given
    const Float4 inside = stored_axis_angle(vec3f::make(0.0f, 0.0f, 1.0f), 0.2f);
    swing_twist_constraint::set_target_orientation_cs(*constraint, quatf::load(inside));
    CHECK(ctx, same_bits(constraint->target_orientation, quatf::load(inside)));

    // outside them it is clamped to the cone and the twist range
    swing_twist_constraint::set_target_orientation_cs(*constraint, axis_angle(vec3f::make(0.0f, 0.0f, 1.0f), 1.0f));
    Quatf swing, twist;
    swing_twist_constraint_part::get_swing_twist(swing, twist, constraint->target_orientation);
    CHECK_NEAR(ctx, 2.0f * scalar::acos(scalar::min(1.0f, scalar::abs(quatf::w(swing)))), 0.4f, 1e-4f);
    swing_twist_constraint::set_target_orientation_cs(*constraint, axis_angle(vec3f::make(1.0f, 0.0f, 0.0f), -1.0f));
    swing_twist_constraint_part::get_swing_twist(swing, twist, constraint->target_orientation);
    CHECK_NEAR(ctx, 2.0f * scalar::atan2(quatf::x(twist), quatf::w(twist)), -0.3f, 1e-4f);

    // body space: R2 = R1 * orientation, here with both constraint frames the identity
    swing_twist_constraint::set_target_orientation_bs(*constraint, quatf::load(inside));
    CHECK(ctx, same_rotation(constraint->target_orientation, quatf::load(inside)));

    // changing a motor's state clears its warm start
    constraint->motor_impulses[0] = 1.0f;
    constraint->motor_impulses[1] = 1.0f;
    constraint->drive_impulses[2] = 1.0f;
    swing_twist_constraint::set_twist_motor_state(*constraint, MotorState::VELOCITY);
    CHECK(ctx, constraint->motor_impulses[0] == 0.0f && constraint->motor_impulses[1] == 1.0f);
    swing_twist_constraint::set_swing_motor_state(*constraint, MotorState::VELOCITY);
    CHECK(ctx, constraint->motor_impulses[1] == 0.0f && constraint->drive_impulses[2] == 0.0f);
    release_constraint_scene(scene);
}

void test_swing_twist_constraint_clamps_swing(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    scene.world->settings.solver.substeps = 1;
    BodyId ball = body_id::INVALID_BODY_ID;
    const SwingTwistConstraint *constraint = make_joint(scene, ball,
                                                        {.normal_half_cone_angle = 0.4f,
                                                         .plane_half_cone_angle = 0.4f,
                                                         .twist_min_angle = -0.3f,
                                                         .twist_max_angle = 0.3f});
    // a swing about z, the normal axis
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, 0.0f, 3.0f);

    float widest = 0.0f;
    float hardest = 0.0f;
    for (int i = 0; i < 90; i++) {
        step_constraint_scene(scene, DT, vec3f::zero());
        widest = scalar::max(widest, angles(*constraint, scene.world->bodies).swing);
        hardest = scalar::max(hardest, scalar::abs(swing_twist_constraint::get_total_lambda_swing_y(*constraint)) +
                                           scalar::abs(swing_twist_constraint::get_total_lambda_swing_z(*constraint)));
    }
    // unconstrained it would turn 4.5 radians; it stops at the cone, overshooting by at most a step's turn
    CHECK(ctx, widest < 0.4f + 3.0f * DT);
    const SwingTwistAngles end = angles(*constraint, scene.world->bodies);
    CHECK_NEAR(ctx, end.swing, 0.4f, 1e-2f);
    CHECK(ctx, scalar::abs(end.twist) < 1e-3f);
    CHECK(ctx, vec3f::length(rigid_body::get_angular_velocity(*scene.world, ball)) < 1e-2f);
    // the limit took out the spin's angular momentum, I * 3, in the one substep it was hit
    CHECK(ctx, hardest > 2.0f * SPHERE_INERTIA && hardest < 4.0f * SPHERE_INERTIA);
    release_constraint_scene(scene);
}

void test_swing_twist_constraint_clamps_twist(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    scene.world->settings.solver.substeps = 1;
    BodyId ball = body_id::INVALID_BODY_ID;
    const SwingTwistConstraint *constraint = make_joint(scene, ball,
                                                        {.normal_half_cone_angle = 0.4f,
                                                         .plane_half_cone_angle = 0.4f,
                                                         .twist_min_angle = -0.3f,
                                                         .twist_max_angle = 0.2f});
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(3.0f, 0.0f, 0.0f);

    float most = 0.0f;
    for (int i = 0; i < 90; i++) {
        step_constraint_scene(scene, DT, vec3f::zero());
        most = scalar::max(most, angles(*constraint, scene.world->bodies).twist);
    }
    CHECK(ctx, most < 0.2f + 3.0f * DT);
    SwingTwistAngles end = angles(*constraint, scene.world->bodies);
    CHECK_NEAR(ctx, end.twist, 0.2f, 1e-2f);
    CHECK(ctx, end.swing < 1e-3f);
    CHECK(ctx, vec3f::length(rigid_body::get_angular_velocity(*scene.world, ball)) < 1e-2f);

    // and the other way to the asymmetric lower limit
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(-3.0f, 0.0f, 0.0f);
    float least = 0.0f;
    float hardest = 0.0f;
    for (int i = 0; i < 90; i++) {
        step_constraint_scene(scene, DT, vec3f::zero());
        least = scalar::min(least, angles(*constraint, scene.world->bodies).twist);
        hardest = scalar::max(hardest, scalar::abs(swing_twist_constraint::get_total_lambda_twist(*constraint)));
    }
    CHECK(ctx, least > -0.3f - 3.0f * DT);
    end = angles(*constraint, scene.world->bodies);
    CHECK_NEAR(ctx, end.twist, -0.3f, 1e-2f);
    CHECK(ctx, hardest > 2.0f * SPHERE_INERTIA && hardest < 4.0f * SPHERE_INERTIA);
    release_constraint_scene(scene);
}

void test_swing_twist_constraint_pendulum(TestCtx &ctx) {
    // a ball on a rod held to a 20 degree cone about straight down with a little twist, kicked over the top
    ConstraintScene scene = make_constraint_scene();
    BodyId pivot = add_body(scene, MotionType::STATIC, {0.0f, 10.0f, 0.0f});
    BodyId ball = add_body(scene, MotionType::DYNAMIC, {0.0f, 9.0f, 0.0f});
    const Vec3f pivot_point = vec3f::make(0.0f, 10.0f, 0.0f);
    const float half_cone = 20.0f * scalar::DEGREES_TO_RADIANS;
    const ConstraintId id = swing_twist_constraint::create(*scene.world, pivot, ball,
                                                                          {.point_a = pivot_point,
                                                                           .point_b = pivot_point,
                                                                           .twist_axis_a = vec3f::make(0.0f, -1.0f, 0.0f),
                                                                           .plane_axis_a = vec3f::axis_x(),
                                                                           .twist_axis_b = vec3f::make(0.0f, -1.0f, 0.0f),
                                                                           .plane_axis_b = vec3f::axis_x(),
                                                                           .normal_half_cone_angle = half_cone,
                                                                           .plane_half_cone_angle = half_cone,
                                                                           .twist_min_angle = -0.1f,
                                                                           .twist_max_angle = 0.1f});
    scene.ids.push(id);
    const SwingTwistConstraint *constraint = swing_twist_constraint::get(*scene.world, id);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(5.0f, 0.0f, 2.0f);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, 4.0f, 0.0f);

    float widest = 0.0f;
    float worst_twist = 0.0f;
    float worst_anchor = 0.0f;
    for (int i = 0; i < 180; i++) {
        step_constraint_scene(scene, DT, vec3f::load(GRAVITY));
        const SwingTwistAngles now = angles(*constraint, scene.world->bodies);
        widest = scalar::max(widest, now.swing);
        worst_twist = scalar::max(worst_twist, scalar::abs(now.twist));
        worst_anchor = scalar::max(worst_anchor, vec3f::distance(world_point(scene, ball, constraint->local_space_position2), pivot_point));
    }
    // it reaches the cone and stays in it, overshooting by at most a step's swing (about 5.4 rad/s)
    CHECK(ctx, widest > half_cone - 2e-2f);
    CHECK(ctx, widest < half_cone + 5.4f * DT);
    CHECK(ctx, worst_twist < 0.1f + 4.0f * DT);
    CHECK(ctx, worst_anchor < 5e-2f);
    CHECK(ctx, vec3f::distance(world_point(scene, ball, constraint->local_space_position2), pivot_point) < 1e-2f);
    CHECK_NEAR(ctx, vec3f::distance(rigid_body::get_center_of_mass_position(*scene.world, ball), pivot_point), 1.0f, 1e-2f);
    release_constraint_scene(scene);
}

void test_swing_twist_constraint_twist_motor_and_friction(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    SwingTwistConstraint *constraint = make_joint(scene, ball,
                                                  {.normal_half_cone_angle = 0.4f,
                                                   .plane_half_cone_angle = 0.4f,
                                                   .twist_min_angle = -3.0f,
                                                   .twist_max_angle = 3.0f});
    constraint->twist_motor_settings.max_motor_torque = 1e6f;
    swing_twist_constraint::set_twist_motor_state(*constraint, MotorState::VELOCITY);
    swing_twist_constraint::set_target_angular_velocity_cs(*constraint, vec3f::make(1.0f, 0.0f, 0.0f));

    // a twist velocity motor spins the ball about the twist axis at the target
    for (int i = 0; i < 30; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_angular_velocity(*scene.world, ball)), 1.0f, 1e-3f);
    CHECK(ctx, scalar::abs(vec3f::y(rigid_body::get_angular_velocity(*scene.world, ball))) < 1e-4f);
    CHECK_NEAR(ctx, angles(*constraint, scene.world->bodies).twist, 0.5f, 2e-2f);
    const Vec3f motor_lambda = swing_twist_constraint::get_total_lambda_motor(*constraint);
    CHECK(ctx, scalar::abs(vec3f::x(motor_lambda)) < 1e-3f && vec3f::y(motor_lambda) == 0.0f);

    // with the motor off, a friction torque of I slows it by 1 rad/s each second
    swing_twist_constraint::set_twist_motor_state(*constraint, MotorState::OFF);
    swing_twist_constraint::set_max_friction_torque(*constraint, SPHERE_INERTIA);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(-2.0f, 0.0f, 0.0f);
    for (int i = 0; i < 60; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_angular_velocity(*scene.world, ball)), -1.0f, 1e-3f);
    release_constraint_scene(scene);
}

void test_swing_twist_constraint_position_and_velocity_motors(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId base = add_body(scene, MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    BodyId ball = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    SwingTwistConstraintSettings settings;
    settings.normal_half_cone_angle = scalar::PI / 2.0f;
    settings.plane_half_cone_angle = scalar::PI / 2.0f;
    settings.twist_min_angle = -scalar::PI;
    settings.twist_max_angle = scalar::PI;
    // a damping only twist spring: dt c / I = 1 halves the target
    const float inertia = 1.0f / vec3f::x(bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).motion.inv_inertia_diagonal);
    settings.twist_motor_settings.spring = {SpringMode::STIFFNESS_AND_DAMPING, 0.0f, inertia / DT};
    const ConstraintId id = swing_twist_constraint::create(*scene.world, base, ball, settings);
    SwingTwistConstraint *constraint = swing_twist_constraint::get(*scene.world, id);
    swing_twist_constraint::set_twist_motor_state(*constraint, MotorState::POSITION_AND_VELOCITY);
    swing_twist_constraint::set_swing_motor_state(*constraint, MotorState::POSITION_AND_VELOCITY);
    swing_twist_constraint::set_target_angular_velocity_cs(*constraint, vec3f::make(2.0f, 0.0f, 2.0f));

    solve_joint_velocities(scene, id, 10);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_angular_velocity(*scene.world, ball)), 1.0f, 1e-4f);
    CHECK(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball)) > 0.0f);
    release_constraint_scene(scene);
}

struct PyramidAngles {
    float about_y;
    float about_z;
};

static PyramidAngles pyramid_angles(const SwingTwistConstraint &constraint, const Bodies &bodies) {
    Quatf swing, twist;
    swing_twist_constraint_part::get_swing_twist(swing, twist, swing_twist_constraint::get_rotation_in_constraint_space(constraint, bodies));
    return {2.0f * scalar::atan2(quatf::y(swing), quatf::w(swing)), 2.0f * scalar::atan2(quatf::z(swing), quatf::w(swing))};
}

static float swing_after_spin(SwingTwistConstraintSettings settings, Vec3f spin) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    const SwingTwistConstraint *constraint = make_joint(scene, ball, settings);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = spin;
    for (int i = 0; i < 90; i++) step_constraint_scene(scene, DT, vec3f::zero());
    const float swing = angles(*constraint, scene.world->bodies).swing;
    release_constraint_scene(scene);
    return swing;
}

void test_swing_twist_constraint_elliptical_cone(TestCtx &ctx) {
    const SwingTwistConstraintSettings settings = {
        .normal_half_cone_angle = 0.7f, .plane_half_cone_angle = 0.3f, .twist_min_angle = -0.3f, .twist_max_angle = 0.3f};
    CHECK_NEAR(ctx, swing_after_spin(settings, vec3f::make(0.0f, 3.0f, 0.0f)), 0.3f, 1e-2f);
    CHECK_NEAR(ctx, swing_after_spin(settings, vec3f::make(0.0f, 0.0f, 3.0f)), 0.7f, 1e-2f);

    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    const SwingTwistConstraint *constraint = make_joint(scene, ball, settings);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, 2.0f, 2.0f);
    for (int i = 0; i < 90; i++) step_constraint_scene(scene, DT, vec3f::zero());
    Quatf swing, twist;
    swing_twist_constraint_part::get_swing_twist(swing, twist, swing_twist_constraint::get_rotation_in_constraint_space(*constraint, scene.world->bodies));
    const float y = quatf::y(swing) / scalar::sin(0.15f);
    const float z = quatf::z(swing) / scalar::sin(0.35f);
    CHECK_NEAR(ctx, y * y + z * z, 1.0f, 3e-2f);
    release_constraint_scene(scene);
}

void test_swing_twist_constraint_pyramid(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    const SwingTwistConstraint *constraint = make_joint(scene, ball,
                                                        {.swing_type = SwingType::PYRAMID,
                                                         .normal_half_cone_angle = 0.5f,
                                                         .plane_half_cone_angle = 0.3f,
                                                         .twist_min_angle = -0.3f,
                                                         .twist_max_angle = 0.3f});
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, 2.0f, 2.0f);
    PyramidAngles widest = {0.0f, 0.0f};
    float hardest = 0.0f;
    for (int i = 0; i < 120; i++) {
        step_constraint_scene(scene, DT, vec3f::zero());
        const PyramidAngles now = pyramid_angles(*constraint, scene.world->bodies);
        widest = {scalar::max(widest.about_y, scalar::abs(now.about_y)), scalar::max(widest.about_z, scalar::abs(now.about_z))};
        hardest = scalar::max(hardest, scalar::abs(swing_twist_constraint::get_total_lambda_swing_y(*constraint)));
    }
    CHECK(ctx, widest.about_y > 0.3f - 1e-2f && widest.about_y < 0.3f + 2.0f * DT);
    CHECK(ctx, widest.about_z > 0.5f - 1e-2f && widest.about_z < 0.5f + 2.0f * DT);
    CHECK(ctx, hardest > 0.0f);
    CHECK(ctx, angles(*constraint, scene.world->bodies).swing > 0.5f);
    release_constraint_scene(scene);
}

void test_swing_twist_constraint_one_swing_axis_locked(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    const SwingTwistConstraint *constraint = make_joint(scene, ball,
                                                        {.normal_half_cone_angle = 0.5f,
                                                         .plane_half_cone_angle = 0.0f,
                                                         .twist_min_angle = -0.3f,
                                                         .twist_max_angle = 0.3f});
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).angular_velocity = vec3f::make(0.0f, 2.0f, 2.0f);
    float worst_locked = 0.0f;
    for (int i = 0; i < 90; i++) {
        step_constraint_scene(scene, DT, vec3f::zero());
        worst_locked = scalar::max(worst_locked, scalar::abs(pyramid_angles(*constraint, scene.world->bodies).about_y));
    }
    CHECK(ctx, worst_locked < 2.0f * DT);
    const PyramidAngles end = pyramid_angles(*constraint, scene.world->bodies);
    CHECK(ctx, scalar::abs(end.about_y) < 1e-2f);
    CHECK_NEAR(ctx, end.about_z, 0.5f, 1e-2f);
    release_constraint_scene(scene);
}

void test_swing_twist_constraint_position_motors_reach_the_target(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    SwingTwistConstraint *constraint = make_joint(scene, ball,
                                                  {.normal_half_cone_angle = 1.0f,
                                                   .plane_half_cone_angle = 1.0f,
                                                   .twist_min_angle = -1.0f,
                                                   .twist_max_angle = 1.0f});
    swing_twist_constraint::set_swing_motor_state(*constraint, MotorState::POSITION);
    swing_twist_constraint::set_twist_motor_state(*constraint, MotorState::POSITION);
    const Quatf target = quatf::multiply(axis_angle(vec3f::make(0.0f, 1.0f, 1.0f), 0.4f), axis_angle(vec3f::axis_x(), 0.3f));
    swing_twist_constraint::set_target_orientation_cs(*constraint, target);
    for (int i = 0; i < 240; i++) step_constraint_scene(scene, DT, vec3f::zero());
    const Quatf now = swing_twist_constraint::get_rotation_in_constraint_space(*constraint, scene.world->bodies);
    CHECK(ctx, scalar::abs(quatf::dot(now, target)) > 1.0f - 1e-4f);
    CHECK(ctx, vec3f::length(rigid_body::get_angular_velocity(*scene.world, ball)) < 1e-2f);
    release_constraint_scene(scene);
}

void test_swing_twist_constraint_motor_torque_limits(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId ball = body_id::INVALID_BODY_ID;
    SwingTwistConstraintSettings settings = {.normal_half_cone_angle = 0.4f, .plane_half_cone_angle = 0.4f};
    settings.twist_min_angle = -scalar::PI;
    settings.twist_max_angle = scalar::PI;
    settings.twist_motor_settings.max_motor_torque = SPHERE_INERTIA;
    SwingTwistConstraint *constraint = make_joint(scene, ball, settings);
    swing_twist_constraint::set_twist_motor_state(*constraint, MotorState::VELOCITY);
    swing_twist_constraint::set_target_angular_velocity_cs(*constraint, vec3f::make(5.0f, 0.0f, 0.0f));
    for (int i = 0; i < 60; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_angular_velocity(*scene.world, ball)), 1.0f, 1e-3f);

    swing_twist_constraint::set_target_angular_velocity_cs(*constraint, vec3f::make(-5.0f, 0.0f, 0.0f));
    for (int i = 0; i < 30; i++) step_constraint_scene(scene, DT, vec3f::zero());
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_angular_velocity(*scene.world, ball)), 0.5f, 1e-3f);
    CHECK(ctx, vec3f::x(swing_twist_constraint::get_total_lambda_motor(*constraint)) >= -SPHERE_INERTIA * DT - 1e-4f);
    release_constraint_scene(scene);
}

void test_swing_twist_constraint_holds_its_twist_limits_against_a_velocity_motor(TestCtx &ctx) {
    const float speeds[3] = {2.0f, 3.1f, 0.7f};
    uint32_t held = 0;
    for (uint32_t limit_index = 0; limit_index < 60; limit_index++) {
        for (uint32_t speed_index = 0; speed_index < 3; speed_index++) {
            const float limit = 0.3f + 0.047f * (float)limit_index;
            ConstraintScene scene = make_constraint_scene();
            BodyId ball = body_id::INVALID_BODY_ID;
            SwingTwistConstraint *constraint = make_joint(scene, ball,
                                                          {.normal_half_cone_angle = 0.4f,
                                                           .plane_half_cone_angle = 0.4f,
                                                           .twist_min_angle = -limit,
                                                           .twist_max_angle = limit});
            constraint->twist_motor_settings.max_motor_torque = 3e4f;
            swing_twist_constraint::set_twist_motor_state(*constraint, MotorState::VELOCITY);
            swing_twist_constraint::set_target_angular_velocity_cs(*constraint, vec3f::make(speeds[speed_index], 0.0f, 0.0f));

            LimitHold hold;
            for (int i = 0; i < 900; i++) {
                step_constraint_scene(scene, DT, vec3f::zero());
                observe_limit_hold(hold, i >= 600, scalar::abs(angles(*constraint, scene.world->bodies).twist) - limit,
                                   vec3f::x(swing_twist_constraint::get_total_lambda_motor(*constraint)));
            }
            const float substep_time = DT / (float)scene.world->settings.solver.substeps;
            if (limit_held(hold, 1e-2f, 3e4f * substep_time)) held++;
            release_constraint_scene(scene);
        }
    }
    CHECK(ctx, held == 180);
}
