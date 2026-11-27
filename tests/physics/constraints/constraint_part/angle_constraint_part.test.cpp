#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/constraints/constraint_part/angle_constraint_part.h"
#include "tumble/physics/constraints/constraint_part/spring_part.h"
#include "physics/constraints/constraint_part/part_body.h"
#include "physics/constraints/constraint_part/soft_position_step.h"
#include "test.h"
#include "test_math.h"


static float angle_about_z(Quatf q) { return 2.0f * scalar::atan2(quatf::z(q), quatf::w(q)); }

static const Float3 AXIS_Z = {0.0f, 0.0f, 1.0f};

void test_angle_constraint_part_create_and_deactivate(TestCtx &ctx) {
    AngleConstraintPart part = angle_constraint_part::create();
    CHECK(ctx, !angle_constraint_part::is_active(part));
    CHECK(ctx, part.total_lambda == 0.0f && part.spring.softness == 0.0f && part.spring.bias == 0.0f);

    part.effective_mass = 2.0f;
    part.total_lambda = 3.0f;
    CHECK(ctx, angle_constraint_part::is_active(part));
    angle_constraint_part::deactivate(part);
    CHECK(ctx, !angle_constraint_part::is_active(part) && part.total_lambda == 0.0f);

    angle_constraint_part::set_total_lambda(part, 4.5f);
    CHECK(ctx, angle_constraint_part::get_total_lambda(part) == 4.5f);
}

void test_angle_constraint_part_effective_mass(TestCtx &ctx) {
    // K = a . I1^-1 . a + a . I2^-1 . a; about z with inverse diagonals (1, 2, 3) and (4, 5, 6) that is 3 + 6
    RigidBody a = make_body(MotionType::DYNAMIC, 1.0f, {1.0f, 2.0f, 3.0f});
    RigidBody b = make_body(MotionType::DYNAMIC, 1.0f, {4.0f, 5.0f, 6.0f});
    AngleConstraintPart part = angle_constraint_part::create();
    angle_constraint_part::calculate_constraint_properties(part, a, b, vec3f::load(AXIS_Z), 0.25f);
    CHECK_NEAR(ctx, part.effective_mass, 1.0f / 9.0f, 1e-7f);
    CHECK(ctx, vec3f::distance(part.inv_i1_axis, vec3f::make(0.0f, 0.0f, 3.0f)) < 1e-6f);
    CHECK(ctx, vec3f::distance(part.inv_i2_axis, vec3f::make(0.0f, 0.0f, 6.0f)) < 1e-6f);
    CHECK(ctx, part.spring.bias == 0.25f && !spring_part::is_spring_active(part.spring));

    // a static body contributes nothing
    b.motion_type = MotionType::STATIC;
    angle_constraint_part::calculate_constraint_properties(part, a, b, vec3f::load(AXIS_Z));
    CHECK_NEAR(ctx, part.effective_mass, 1.0f / 3.0f, 1e-7f);
    CHECK(ctx, vec3f::exact_equals(part.inv_i2_axis, vec3f::zero()));

    // turned a quarter about x, body a's z inertia is its local y: K = 2
    a.quaternion = axis_angle(vec3f::axis_x(), scalar::PI * 0.5f);
    angle_constraint_part::calculate_constraint_properties(part, a, b, vec3f::load(AXIS_Z));
    CHECK_NEAR(ctx, part.effective_mass, 0.5f, 1e-6f);

    // nothing dynamic: no effective mass, the part deactivates and drops its impulse
    a.motion_type = MotionType::KINEMATIC;
    part.total_lambda = 1.0f;
    angle_constraint_part::calculate_constraint_properties(part, a, b, vec3f::load(AXIS_Z));
    CHECK(ctx, !angle_constraint_part::is_active(part) && part.total_lambda == 0.0f);
}

void test_angle_constraint_part_soft_variants(TestCtx &ctx) {
    RigidBody a = make_body(MotionType::DYNAMIC, 1.0f, {1.0f, 1.0f, 1.0f});
    RigidBody b = make_body(MotionType::DYNAMIC, 1.0f, {1.0f, 1.0f, 1.0f});
    const float dt = 1.0f / 60.0f;

    // zero frequency is a hard constraint: 1 / K and no spring
    AngleConstraintPart hard = angle_constraint_part::create();
    angle_constraint_part::calculate_constraint_properties_with_frequency_and_damping(hard, dt, a, b, vec3f::load(AXIS_Z), 0.0f, 0.1f, 0.0f,
                                                                                       1.0f);
    CHECK_NEAR(ctx, hard.effective_mass, 0.5f, 1e-7f);
    CHECK(ctx, !spring_part::is_spring_active(hard.spring));

    // a spring softens the constraint: K^-1 = 1 / (K + softness) with softness > 0
    AngleConstraintPart soft = angle_constraint_part::create();
    angle_constraint_part::calculate_constraint_properties_with_frequency_and_damping(soft, dt, a, b, vec3f::load(AXIS_Z), 0.0f, 0.1f, 2.0f,
                                                                                       1.0f);
    CHECK(ctx, spring_part::is_spring_active(soft.spring));
    CHECK(ctx, soft.spring.softness > 0.0f);
    CHECK_NEAR(ctx, soft.effective_mass, 1.0f / (2.0f + soft.spring.softness), 1e-6f);

    // settings pick the variant by mode, giving what the direct call gives
    AngleConstraintPart by_settings = angle_constraint_part::create();
    angle_constraint_part::calculate_constraint_properties_with_settings(
        by_settings, dt, a, b, vec3f::load(AXIS_Z), 0.0f, 0.1f, {SpringMode::FREQUENCY_AND_DAMPING, 2.0f, 1.0f});
    CHECK(ctx, by_settings.effective_mass == soft.effective_mass && by_settings.spring.softness == soft.spring.softness &&
                   by_settings.spring.bias == soft.spring.bias);

    AngleConstraintPart stiff = angle_constraint_part::create();
    angle_constraint_part::calculate_constraint_properties_with_stiffness_and_damping(stiff, dt, a, b, vec3f::load(AXIS_Z), 0.0f, 0.1f, 50.0f,
                                                                                       2.0f);
    AngleConstraintPart stiff_settings = angle_constraint_part::create();
    angle_constraint_part::calculate_constraint_properties_with_settings(
        stiff_settings, dt, a, b, vec3f::load(AXIS_Z), 0.0f, 0.1f, {SpringMode::STIFFNESS_AND_DAMPING, 50.0f, 2.0f});
    CHECK(ctx, spring_part::is_spring_active(stiff.spring));
    CHECK(ctx, stiff_settings.effective_mass == stiff.effective_mass && stiff_settings.spring.softness == stiff.spring.softness);

    // with nothing dynamic every variant deactivates
    a.motion_type = MotionType::STATIC;
    b.motion_type = MotionType::STATIC;
    angle_constraint_part::calculate_constraint_properties_with_stiffness_and_damping(stiff, dt, a, b, vec3f::load(AXIS_Z), 0.0f, 0.1f, 50.0f,
                                                                                       2.0f);
    CHECK(ctx, !angle_constraint_part::is_active(stiff));
}

void test_angle_constraint_part_velocity_removes_relative_spin(TestCtx &ctx) {
    // inverse inertias 3 and 6 about z; a hard unbounded solve leaves no relative spin about the axis, keeps the
    // angular momentum about it (w_a / 3 + w_b / 6) and does not touch the other components
    RigidBody a = make_body(MotionType::DYNAMIC, 1.0f, {1.0f, 2.0f, 3.0f});
    RigidBody b = make_body(MotionType::DYNAMIC, 1.0f, {4.0f, 5.0f, 6.0f});
    a.motion_properties.angular_velocity = vec3f::make(0.5f, -1.0f, 2.0f);
    b.motion_properties.angular_velocity = vec3f::make(0.25f, 0.75f, -1.0f);
    const float momentum = 2.0f / 3.0f + -1.0f / 6.0f;

    AngleConstraintPart part = angle_constraint_part::create();
    angle_constraint_part::calculate_constraint_properties(part, a, b, vec3f::load(AXIS_Z));
    const bool applied = angle_constraint_part::solve_velocity_constraint(part, a, b, vec3f::load(AXIS_Z), -__FLT_MAX__, __FLT_MAX__);
    CHECK(ctx, applied);

    const Vec3f wa = a.motion_properties.angular_velocity;
    const Vec3f wb = b.motion_properties.angular_velocity;
    CHECK_NEAR(ctx, vec3f::z(wa) - vec3f::z(wb), 0.0f, 1e-6f);
    CHECK_NEAR(ctx, vec3f::z(wa) / 3.0f + vec3f::z(wb) / 6.0f, momentum, 1e-6f);
    CHECK(ctx, vec3f::x(wa) == 0.5f && vec3f::y(wa) == -1.0f && vec3f::x(wb) == 0.25f && vec3f::y(wb) == 0.75f);
    // lambda = (w_a - w_b) / K = 3 / 9
    CHECK_NEAR(ctx, part.total_lambda, 1.0f / 3.0f, 1e-6f);
}

void test_angle_constraint_part_velocity_clamps_impulse(TestCtx &ctx) {
    // a static body a: jv = -w_b . axis. with max_lambda 0 only negative impulses get through
    RigidBody a = make_body(MotionType::STATIC, 1.0f, {1.0f, 1.0f, 1.0f});
    RigidBody b = make_body(MotionType::DYNAMIC, 1.0f, {1.0f, 1.0f, 2.0f});
    AngleConstraintPart part = angle_constraint_part::create();
    angle_constraint_part::calculate_constraint_properties(part, a, b, vec3f::load(AXIS_Z));

    // b spinning negatively about z wants a positive impulse: clamped away, nothing changes
    b.motion_properties.angular_velocity = vec3f::make(0.0f, 0.0f, -1.0f);
    CHECK(ctx, !angle_constraint_part::solve_velocity_constraint(part, a, b, vec3f::load(AXIS_Z), -__FLT_MAX__, 0.0f));
    CHECK(ctx, vec3f::z(b.motion_properties.angular_velocity) == -1.0f && part.total_lambda == 0.0f);

    // spinning positively it takes a negative impulse and stops about z
    b.motion_properties.angular_velocity = vec3f::make(0.0f, 0.0f, 1.0f);
    CHECK(ctx, angle_constraint_part::solve_velocity_constraint(part, a, b, vec3f::load(AXIS_Z), -__FLT_MAX__, 0.0f));
    CHECK_NEAR(ctx, vec3f::z(b.motion_properties.angular_velocity), 0.0f, 1e-6f);
    CHECK_NEAR(ctx, part.total_lambda, -0.5f, 1e-6f);

    // a bounded impulse stops partway: |lambda| <= 0.1 takes 0.1 * 2 off the spin
    angle_constraint_part::set_total_lambda(part, 0.0f);
    b.motion_properties.angular_velocity = vec3f::make(0.0f, 0.0f, 1.0f);
    angle_constraint_part::solve_velocity_constraint(part, a, b, vec3f::load(AXIS_Z), -0.1f, 0.1f);
    CHECK_NEAR(ctx, vec3f::z(b.motion_properties.angular_velocity), 0.8f, 1e-6f);
    CHECK(ctx, part.total_lambda == -0.1f);

    // inactive solves nothing
    angle_constraint_part::deactivate(part);
    CHECK(ctx, !angle_constraint_part::solve_velocity_constraint(part, a, b, vec3f::load(AXIS_Z), -__FLT_MAX__, __FLT_MAX__));
}

void test_angle_constraint_part_warm_start(TestCtx &ctx) {
    RigidBody a = make_body(MotionType::DYNAMIC, 1.0f, {1.0f, 2.0f, 3.0f});
    RigidBody b = make_body(MotionType::DYNAMIC, 1.0f, {4.0f, 5.0f, 6.0f});
    AngleConstraintPart part = angle_constraint_part::create();
    angle_constraint_part::calculate_constraint_properties(part, a, b, vec3f::load(AXIS_Z));
    part.total_lambda = 2.0f;

    // the impulse is scaled first, then applied: a loses 1 * 3, b gains 1 * 6 about z
    angle_constraint_part::warm_start(part, a, b, 0.5f);
    CHECK(ctx, part.total_lambda == 1.0f);
    CHECK_NEAR(ctx, vec3f::z(a.motion_properties.angular_velocity), -3.0f, 1e-6f);
    CHECK_NEAR(ctx, vec3f::z(b.motion_properties.angular_velocity), 6.0f, 1e-6f);

    // a zero ratio clears the impulse and applies nothing
    angle_constraint_part::warm_start(part, a, b, 0.0f);
    CHECK(ctx, part.total_lambda == 0.0f);
    CHECK_NEAR(ctx, vec3f::z(a.motion_properties.angular_velocity), -3.0f, 1e-6f);
}

void test_angle_constraint_part_position_corrects_angle(TestCtx &ctx) {
    // an angle error of c with baumgarte 1 rotates b against a by -c in one step, split by inverse inertia (3 : 6)
    RigidBody a = make_body(MotionType::DYNAMIC, 1.0f, {1.0f, 2.0f, 3.0f});
    RigidBody b = make_body(MotionType::DYNAMIC, 1.0f, {4.0f, 5.0f, 6.0f});
    AngleConstraintPart part = angle_constraint_part::create();
    angle_constraint_part::calculate_constraint_properties(part, a, b, vec3f::load(AXIS_Z));

    const float c = 0.1f;
    CHECK(ctx, soft_position_step(part, a, b, 1.0f, [&](auto &p, Softness s) { return angle_constraint_part::solve_velocity_constraint_soft(p, a, b, vec3f::load(AXIS_Z), c, -__builtin_inff(), __builtin_inff(), s); }));
    CHECK_NEAR(ctx, angle_about_z(a.quaternion), c / 3.0f, 1e-6f);
    CHECK_NEAR(ctx, angle_about_z(b.quaternion), -2.0f * c / 3.0f, 1e-6f);
    CHECK_NEAR(ctx, angle_about_z(b.quaternion) - angle_about_z(a.quaternion), -c, 1e-6f);
    CHECK(ctx, quatf::x(a.quaternion) == 0.0f && quatf::y(a.quaternion) == 0.0f);

    // no error, or a soft constraint: no position step
    const Quatf before = b.quaternion;
    CHECK(ctx, !soft_position_step(part, a, b, 1.0f, [&](auto &p, Softness s) { return angle_constraint_part::solve_velocity_constraint_soft(p, a, b, vec3f::load(AXIS_Z), 0.0f, -__builtin_inff(), __builtin_inff(), s); }));
    angle_constraint_part::calculate_constraint_properties_with_frequency_and_damping(part, 1.0f / 60.0f, a, b, vec3f::load(AXIS_Z), 0.0f, c,
                                                                                       2.0f, 1.0f);
    {
        auto with_softness = part;
        auto with_spring = part;
        RigidBody spring_a = a;
        RigidBody spring_b = b;
        angle_constraint_part::solve_velocity_constraint_soft(with_softness, a, b, vec3f::load(AXIS_Z), c, -__builtin_inff(), __builtin_inff(), Softness{1.0f, 1.0f, 0.0f});
        angle_constraint_part::solve_velocity_constraint(with_spring, spring_a, spring_b, vec3f::load(AXIS_Z), -__builtin_inff(), __builtin_inff());
        CHECK(ctx, with_softness.total_lambda == with_spring.total_lambda);
    }
    CHECK(ctx, same_bits(b.quaternion, before));
}
