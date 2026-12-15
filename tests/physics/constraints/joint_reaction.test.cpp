#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/constraints/distance_constraint.h"
#include "tumble/physics/constraints/hinge_constraint.h"
#include "tumble/physics/constraints/point_constraint.h"
#include "tumble/physics/constraints/slider_constraint.h"
#include "physics/world_test_scene.h"
#include "test.h"

namespace {

constexpr float GRAVITY = 9.81f;

void no_sleeping(WorldSettings &settings) { settings.sleeping.allow_sleeping = false; }

BodyId add_anchor(WorldScene &scene, const Float3 &position) { return add_body(scene, nullptr, MotionType::STATIC, position); }

BodyId add_weight(WorldScene &scene, const Float3 &position) {
    return add_body(scene, box::create({.half_extents = vec3f::splat(0.25f)}), MotionType::DYNAMIC, position);
}

float mass_of(const WorldScene &scene, BodyId body) { return 1.0f / rigid_body::get_inverse_mass(*scene.world, body); }

void steps(WorldScene &scene, uint32_t count) {
    for (uint32_t i = 0; i < count; i++) step_world(*scene.world);
}

bool near(float value, float expected, float tolerance) { return scalar::abs(value - expected) <= tolerance * scalar::abs(expected); }

uint32_t events_of(const World &world, ConstraintId id) {
    uint32_t count = 0;
    for (uint32_t i = 0; i < world.events.joints.length; i++) count += world.events.joints[i].constraint_id == id ? 1 : 0;
    return count;
}

ConstraintId hang_by_point(WorldScene &scene, BodyId &weight, float x = 0.0f, PointConstraintSettings settings = {}) {
    BodyId anchor = add_anchor(scene, {x, 10.0f, 0.0f});
    weight = add_weight(scene, {x, 9.0f, 0.0f});
    settings.point_a = vec3f::make(x, 10.0f, 0.0f);
    settings.point_b = vec3f::make(x, 10.0f, 0.0f);
    return point_constraint::create(*scene.world, anchor, weight, settings);
}

}  // namespace

void test_joint_reaction_is_zero_before_a_step_and_for_a_stale_id(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    BodyId weight = body_id::INVALID_BODY_ID;
    const ConstraintId id = hang_by_point(scene, weight);
    CHECK(ctx, scene.world->constraints.inv_substep_time == 0.0f);
    CHECK(ctx, vec3f::exact_equals(constraints::get_constraint_force(scene.world->constraints, id), vec3f::zero()));
    steps(scene, 1);
    CHECK(ctx, scene.world->constraints.inv_substep_time == 4.0f / WORLD_TEST_DELTA_TIME);
    CHECK(ctx, vec3f::length(constraints::get_constraint_force(scene.world->constraints, id)) > 0.0f);
    constraints::remove(*scene.world, id);
    CHECK(ctx, vec3f::exact_equals(constraints::get_constraint_force(scene.world->constraints, id), vec3f::zero()));
    CHECK(ctx, vec3f::exact_equals(constraints::get_constraint_torque(scene.world->constraints, id), vec3f::zero()));
    release_world_scene(scene);
}

void test_joint_reaction_point_holds_its_weight(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    BodyId weight = body_id::INVALID_BODY_ID;
    const ConstraintId id = hang_by_point(scene, weight);
    steps(scene, 120);
    const Vec3f force = constraints::get_constraint_force(scene.world->constraints, id);
    const float weight_force = mass_of(scene, weight) * GRAVITY;
    CHECK(ctx, near(vec3f::y(force), weight_force, 0.01f));
    CHECK(ctx, near(vec3f::length(force), weight_force, 0.01f));
    CHECK(ctx, vec3f::length(constraints::get_constraint_torque(scene.world->constraints, id)) == 0.0f);
    release_world_scene(scene);
}

void test_joint_reaction_hinge_holds_a_cantilever(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    BodyId anchor = add_anchor(scene, {0.0f, 10.0f, 0.0f});
    BodyId weight = add_weight(scene, {2.0f, 10.0f, 0.0f});
    const ConstraintId id = hinge_constraint::create(*scene.world, anchor, weight,
                                                     {.point_a = vec3f::make(0.0f, 10.0f, 0.0f),
                                                      .point_b = vec3f::make(0.0f, 10.0f, 0.0f),
                                                      .hinge_axis_a = vec3f::axis_x(),
                                                      .hinge_axis_b = vec3f::axis_x(),
                                                      .normal_axis_a = vec3f::axis_y(),
                                                      .normal_axis_b = vec3f::axis_y()});
    steps(scene, 120);
    const float weight_force = mass_of(scene, weight) * GRAVITY;
    const Vec3f force = constraints::get_constraint_force(scene.world->constraints, id);
    const Vec3f torque = constraints::get_constraint_torque(scene.world->constraints, id);
    CHECK(ctx, near(vec3f::length(force), weight_force, 0.01f));
    CHECK(ctx, near(vec3f::z(torque), weight_force * 2.0f, 0.02f));
    CHECK(ctx, near(vec3f::length(torque), weight_force * 2.0f, 0.02f));
    release_world_scene(scene);
}

void test_joint_reaction_hinge_hanging_has_no_torque(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    BodyId anchor = add_anchor(scene, {0.0f, 10.0f, 0.0f});
    BodyId weight = add_weight(scene, {0.0f, 9.0f, 0.0f});
    const ConstraintId id = hinge_constraint::create(*scene.world, anchor, weight,
                                                     {.point_a = vec3f::make(0.0f, 10.0f, 0.0f), .point_b = vec3f::make(0.0f, 10.0f, 0.0f),
                                                      .hinge_axis_a = vec3f::axis_z(), .hinge_axis_b = vec3f::axis_z()});
    steps(scene, 120);
    const float weight_force = mass_of(scene, weight) * GRAVITY;
    CHECK(ctx, near(vec3f::y(constraints::get_constraint_force(scene.world->constraints, id)), weight_force, 0.01f));
    CHECK(ctx, vec3f::length(constraints::get_constraint_torque(scene.world->constraints, id)) < 1e-3f * weight_force);
    release_world_scene(scene);
}

void test_joint_reaction_distance_pulls_along_its_axis(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    BodyId anchor = add_anchor(scene, {0.0f, 10.0f, 0.0f});
    BodyId weight = add_weight(scene, {0.0f, 8.0f, 0.0f});
    const ConstraintId id = distance_constraint::create(*scene.world, anchor, weight,
                                                        {.point_a = vec3f::make(0.0f, 10.0f, 0.0f), .point_b = vec3f::make(0.0f, 8.0f, 0.0f)});
    steps(scene, 120);
    const float weight_force = mass_of(scene, weight) * GRAVITY;
    const Vec3f force = constraints::get_constraint_force(scene.world->constraints, id);
    CHECK(ctx, near(vec3f::length(force), weight_force, 0.01f));
    CHECK(ctx, scalar::abs(vec3f::x(force)) < 1e-3f * weight_force && scalar::abs(vec3f::z(force)) < 1e-3f * weight_force);
    CHECK(ctx, vec3f::exact_equals(constraints::get_constraint_torque(scene.world->constraints, id), vec3f::zero()));
    release_world_scene(scene);
}

void test_joint_reaction_slider_pushes_across_its_axis(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    BodyId anchor = add_anchor(scene, {0.0f, 10.0f, 0.0f});
    BodyId weight = add_weight(scene, {0.0f, 10.0f, 0.0f});
    const ConstraintId id = slider_constraint::create(*scene.world, anchor, weight,
                                                      {.point_a = vec3f::make(0.0f, 10.0f, 0.0f), .point_b = vec3f::make(0.0f, 10.0f, 0.0f)});
    steps(scene, 120);
    const float weight_force = mass_of(scene, weight) * GRAVITY;
    const Vec3f force = constraints::get_constraint_force(scene.world->constraints, id);
    CHECK(ctx, near(vec3f::y(force), weight_force, 0.01f));
    CHECK(ctx, scalar::abs(vec3f::x(force)) < 1e-3f * weight_force);
    release_world_scene(scene);
}

void test_joint_events_fire_once_a_step_when_a_threshold_is_reached(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    BodyId weight = body_id::INVALID_BODY_ID;
    const ConstraintId over = hang_by_point(scene, weight, 0.0f, {.force_threshold = 1.0f, .user_data = 42});
    const float weight_force = mass_of(scene, weight) * GRAVITY;
    const ConstraintId under = hang_by_point(scene, weight, 3.0f, {.force_threshold = 2.0f * weight_force});
    const ConstraintId unset = hang_by_point(scene, weight, 6.0f);
    for (uint32_t i = 0; i < 60; i++) {
        step_world(*scene.world);
        CHECK(ctx, events_of(*scene.world, over) == 1);
        CHECK(ctx, events_of(*scene.world, under) == 0);
        CHECK(ctx, events_of(*scene.world, unset) == 0);
    }
    CHECK(ctx, scene.world->events.joints.length == 1 && scene.world->events.joints[0].user_data == 42);
    release_world_scene(scene);
}

void test_joint_events_torque_threshold(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    BodyId anchor = add_anchor(scene, {0.0f, 10.0f, 0.0f});
    BodyId weight = add_weight(scene, {2.0f, 10.0f, 0.0f});
    const float weight_torque = mass_of(scene, weight) * GRAVITY * 2.0f;
    HingeConstraintSettings settings = {.point_a = vec3f::make(0.0f, 10.0f, 0.0f),
                                        .point_b = vec3f::make(0.0f, 10.0f, 0.0f),
                                        .hinge_axis_a = vec3f::axis_x(),
                                        .hinge_axis_b = vec3f::axis_x(),
                                        .normal_axis_a = vec3f::axis_y(),
                                        .normal_axis_b = vec3f::axis_y()};
    settings.torque_threshold = 1.5f * weight_torque;
    const ConstraintId id = hinge_constraint::create(*scene.world, anchor, weight, settings);
    steps(scene, 60);
    CHECK(ctx, events_of(*scene.world, id) == 0);
    CHECK(ctx, constraints::set_torque_threshold(scene.world->constraints, id, 0.5f * weight_torque));
    step_world(*scene.world);
    CHECK(ctx, events_of(*scene.world, id) == 1);
    release_world_scene(scene);
}

void test_joint_events_zero_threshold_reports_each_awake_joint(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    BodyId first_weight = body_id::INVALID_BODY_ID;
    BodyId second_weight = body_id::INVALID_BODY_ID;
    const ConstraintId first = hang_by_point(scene, first_weight, 0.0f, {.force_threshold = 0.0f});
    const ConstraintId second = hang_by_point(scene, second_weight, 3.0f, {.torque_threshold = 0.0f});
    step_world(*scene.world);
    CHECK(ctx, scene.world->events.joints.length == 2);
    CHECK(ctx, events_of(*scene.world, first) == 1 && events_of(*scene.world, second) == 1);

    steps(scene, 300);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, first_weight) && rigid_body::is_sleeping(*scene.world, second_weight));
    CHECK(ctx, scene.world->events.joints.length == 0);
    CHECK(ctx, vec3f::length(constraints::get_constraint_force(scene.world->constraints, first)) > 0.0f);
    release_world_scene(scene);
}

void test_joint_tuning_and_thresholds_round_trip(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    BodyId weight = body_id::INVALID_BODY_ID;
    const ConstraintId defaults = hang_by_point(scene, weight);
    float hertz = 0.0f;
    float damping_ratio = 0.0f;
    Constraints &constraints = scene.world->constraints;
    CHECK(ctx, constraints::get_constraint_tuning(constraints, defaults, hertz, damping_ratio));
    CHECK(ctx, hertz == 60.0f && damping_ratio == 2.0f);
    CHECK(ctx, constraints::get_force_threshold(constraints, defaults) == scalar::FLOAT_MAX);
    CHECK(ctx, constraints::get_torque_threshold(constraints, defaults) == scalar::FLOAT_MAX);
    CHECK(ctx, constraints::get_user_data(constraints, defaults) == 0);

    const ConstraintId given = hang_by_point(
        scene, weight, 3.0f,
        {.constraint_hertz = 30.0f, .constraint_damping_ratio = 1.0f, .force_threshold = 5.0f, .torque_threshold = 6.0f, .user_data = 7});
    CHECK(ctx, constraints::get_constraint_tuning(constraints, given, hertz, damping_ratio));
    CHECK(ctx, hertz == 30.0f && damping_ratio == 1.0f);
    CHECK(ctx, constraints::get_force_threshold(constraints, given) == 5.0f);
    CHECK(ctx, constraints::get_torque_threshold(constraints, given) == 6.0f);
    CHECK(ctx, constraints::get_user_data(constraints, given) == 7);

    CHECK(ctx, constraints::set_constraint_tuning(constraints, given, 10.0f, 0.5f));
    CHECK(ctx, constraints::set_force_threshold(constraints, given, 1.0f));
    CHECK(ctx, constraints::set_torque_threshold(constraints, given, 2.0f));
    CHECK(ctx, constraints::set_user_data(constraints, given, 8));
    CHECK(ctx, constraints::get_constraint_tuning(constraints, given, hertz, damping_ratio));
    CHECK(ctx, hertz == 10.0f && damping_ratio == 0.5f);
    CHECK(ctx, constraints::get_force_threshold(constraints, given) == 1.0f);
    CHECK(ctx, constraints::get_torque_threshold(constraints, given) == 2.0f);
    CHECK(ctx, constraints::get_user_data(constraints, given) == 8);

    constraints::remove(*scene.world, given);
    CHECK(ctx, !constraints::set_constraint_tuning(constraints, given, 10.0f, 0.5f));
    CHECK(ctx, !constraints::get_constraint_tuning(constraints, given, hertz, damping_ratio));
    CHECK(ctx, hertz == 0.0f && damping_ratio == 0.0f);
    CHECK(ctx, !constraints::set_force_threshold(constraints, given, 1.0f));
    CHECK(ctx, !constraints::set_torque_threshold(constraints, given, 1.0f));
    CHECK(ctx, constraints::get_force_threshold(constraints, given) == 0.0f);
    release_world_scene(scene);
}

static float chain_bottom_after_settling(TestCtx &ctx, float hertz) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    BodyId previous = add_anchor(scene, {0.0f, 20.0f, 0.0f});
    BodyId link = body_id::INVALID_BODY_ID;
    for (uint32_t i = 0; i < 10; i++) {
        const float top = 20.0f - (float)i;
        link = add_body(scene, box::create({.half_extents = vec3f::splat(0.25f), .density = 10000.0f}), MotionType::DYNAMIC,
                        {0.0f, top - 0.5f, 0.0f});
        const ConstraintId id = point_constraint::create(
            *scene.world, previous, link, {.point_a = vec3f::make(0.0f, top, 0.0f), .point_b = vec3f::make(0.0f, top, 0.0f)});
        constraints::set_constraint_tuning(scene.world->constraints, id, hertz, 2.0f);
        previous = link;
    }
    steps(scene, 240);
    const float bottom = vec3f::y(rigid_body::get_center_of_mass_position(*scene.world, link));
    release_world_scene(scene);
    return bottom;
}

void test_joint_tuning_lower_hertz_stretches_a_heavy_chain(TestCtx &ctx) {
    const float stiff = chain_bottom_after_settling(ctx, 60.0f);
    const float soft = chain_bottom_after_settling(ctx, 5.0f);
    CHECK(ctx, soft < stiff - 0.01f);
    CHECK(ctx, stiff > 10.5f - 0.05f);
}
