#include "tumble/physics/collision/linear_angular_cast.h"
#include "tumble/physics/shapes/plane.h"
#include "tumble/physics/shapes/offset_center_of_mass.h"
#include "tumble/physics/shapes/scaled.h"
#include "tumble/physics/shapes/convex_hull.h"
#include "physics/ccd_scene.h"
#include "tumble/physics/ccd.h"
#include "tumble/physics/shapes/compound.h"
#include "physics/event_log.h"
#include "tumble/math/aabox.h"

#include "world_test_scene.h"
#include "test_math.h"


namespace {

/** a radius 0.2 bullet at x = -2 (or the given x) moving 300 m/s along +x, 5 m in one step */
BodyId add_bullet(WorldScene &scene, float x = -2.0f) {
    RigidBodySettings settings = body_settings(sphere::create({.radius = 0.2f}), scene.moving, MotionType::DYNAMIC, {x, 0.0f, 0.0f});
    settings.motion_quality = MotionQuality::LINEAR_CAST;
    const BodyId bullet = rigid_body::create(*scene.world, settings);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, bullet)).linear_velocity = vec3f::make(300.0f, 0.0f, 0.0f);
    return bullet;
}

/** a thin static wall spanning x in [-0.1, 0.1] */
BodyId add_thin_wall(WorldScene &scene) {
    return add_body(scene, box::create({.half_extents = vec3f::make(0.1f, 5.0f, 5.0f)}), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
}

}  // namespace

void test_ccd_reset(TestCtx &ctx) {
    CCD::Body ccd_body;
    ccd_body.fraction = 0.3f;
    ccd_body.contact_settings.inv_mass_scale_1 = 0.0f;
    ccd::reset_ccd_body(ccd_body);
    CHECK(ctx, ccd_body.hit_body_index == ~0u && ccd_body.fraction == 1.0f && ccd_body.fraction_plus_slop == 1.0f);
    CHECK(ctx, ccd_body.contact_settings.inv_mass_scale_1 == 1.0f && ccd_body.contact_settings.combined_friction == 0.0f);
}


void test_ccd_fast_sphere_stopped_by_thin_wall(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    const BodyId wall = add_thin_wall(scene);
    const BodyId bullet = add_bullet(scene);

    step_world(*scene.world);

    // stopped at the near face (-0.1 - radius, plus at most the allowed penetration), not tunnelled through
    CHECK(ctx, scene.world->ccd.ccd_bodies.length == 1);
    CHECK(ctx, scene.world->ccd.ccd_bodies[0].hit_body_index == bodies::get(scene.world->bodies, wall)->index);
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, bullet)) > -2.0f && vec3f::x(rigid_body::get_position(*scene.world, bullet)) < 0.0f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(*scene.world, bullet)), -0.3f, 0.025f);
    // the contact killed the approach velocity (no restitution)
    CHECK(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, bullet)) < 1.0f);

    // and it stays on the near side
    for (uint32_t i = 0; i < 30; i++) step_world(*scene.world);
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, bullet)) < -0.1f);
    release_world_scene(scene);
}

void test_ccd_sweeps_only_enabled_layers_across_many_trees(TestCtx &ctx) {
    dispatch::init();
    WorldScene scene = {};
    WorldSettings settings = make_world_test_settings(scene.moving, scene.not_moving);
    uint32_t walls[9];
    for (uint32_t i = 0; i < 9; i++) {
        walls[i] = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
        if (i % 2 == 0) world_settings::enable_collision(settings, scene.moving, walls[i]);
        if (i < 6) world_settings::disable_collision(settings, scene.moving, walls[i]);
    }
    scene.world = world::create(settings);
    BodyId ids[9];
    for (uint32_t i = 0; i < 9; i++) {
        Shape *shape = box::create({.half_extents = vec3f::make(0.02f, 5, 1)});
        ids[i] = rigid_body::create(*scene.world, body_settings(shape, walls[i], MotionType::STATIC, {0.25f * (float)i, 0, 0}));
    }
    for (uint32_t i = 0; i < 5; i++) ccd_scene::fire(scene, -2, (float)i, 300);
    step_world(*scene.world);
    CHECK(ctx, scene.world->ccd.ccd_bodies.length == 5);
    const uint32_t target = bodies::get(scene.world->bodies, ids[6])->index;
    for (uint32_t i = 0; i < scene.world->ccd.ccd_bodies.length; i++) CHECK(ctx, scene.world->ccd.ccd_bodies[i].hit_body_index == target);
    release_world_scene(scene);
}

void test_ccd_stopped_body_drops_the_unused_sweep_before_pair_discovery(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    World &world = *scene.world;
    const BodyId wall = add_thin_wall(scene);
    const BodyId beyond = add_body(scene, sphere::create({.radius = 0.2f}), MotionType::STATIC, {2.0f, 0.0f, 0.0f});
    const BodyId bullet = add_bullet(scene);
    step_world(world);
    CHECK(ctx, pair_contact_count(world, wall, bullet) == 1);
    for (uint32_t i = 0; i < 3; i++) {
        step_world(world);
        CHECK(ctx, contacts::find_contact(world.contacts, *bodies::get(world.bodies, beyond), *bodies::get(world.bodies, bullet)) ==
                       contacts::INVALID_CONTACT_KEY);
    }
    release_world_scene(scene);
}

void test_ccd_rotation_preserves_center_of_mass_trajectory(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    CompoundShapeSettings::Child child = {vec3f::make(0, 3, 0), quatf::identity(), sphere::create({.radius = 0.5f})};
    Shape *shape = compound::create({.children = &child, .num_children = 1});
    RigidBodySettings settings = body_settings(shape, scene.moving, MotionType::DYNAMIC, {0, 0, 0});
    settings.motion_quality = MotionQuality::LINEAR_CAST;
    const BodyId body = rigid_body::create(*scene.world, settings);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, body)).angular_velocity = vec3f::make(0, 0, 5);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, body)).linear_velocity = vec3f::make(0, 0, 30);

    // Translation is along Z. Spinning around Z must leave the centre of mass at its initial X.
    const float initial_x = vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, body));
    step_world(*scene.world);
    CHECK(ctx, scene.world->ccd.ccd_bodies.length == 1);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_center_of_mass_position(*scene.world, body)), initial_x, 1.0e-5f);
    release_world_scene(scene);
}

void test_ccd_starting_overlap_gets_the_full_penetration_allowance(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) {
        // Isolate the sweep from the discrete contact solver.
        settings.gravity_enabled = false;
        settings.solver.relax_passes = 0;
        settings.solver.push_passes = 0;
    });
    add_thin_wall(scene);
    const BodyId bullet = add_bullet(scene, -0.285f);
    step_world(*scene.world);
    CHECK(ctx, scene.world->ccd.ccd_bodies.length == 1);
    if (scene.world->ccd.ccd_bodies.length == 1) {
        const CCD::Body &cast = scene.world->ccd.ccd_bodies[0];
        CHECK(ctx, cast.fraction == 0.0f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(*scene.world, bullet)), -0.285f + cast.max_penetration, 1.0e-4f);
    }
    release_world_scene(scene);
}

void test_ccd_starting_overlap_ignores_travel_below_the_full_allowance(TestCtx &ctx) {
    for (int deep = 0; deep < 2; deep++) {
        const float x = deep ? -0.285f : -0.298f;
        WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) {
            settings.gravity_enabled = false;
            settings.solver.relax_passes = 0;
            settings.solver.push_passes = 0;
        });
        World &world = *scene.world;
        add_thin_wall(scene);
        const BodyId bullet = add_bullet(scene, x);
        rigid_body::set_linear_velocity(world, bullet, vec3f::make(0.9f, 0, 0));
        step_world(world);
        CHECK(ctx, world.ccd.ccd_bodies.length == 1);
        if (world.ccd.ccd_bodies.length == 1) {
            const CCD::Body &cast = world.ccd.ccd_bodies[0];
            const float travel = vec3f::x(cast.displacement);
            CHECK(ctx, travel < cast.max_penetration);
            CHECK(ctx, (x + travel > -0.3f + cast.max_penetration) == (deep != 0));
            CHECK(ctx, cast.hit_body_index == ~0u);
            CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, bullet)), x + travel, 1.0e-5f);
        }
        release_world_scene(scene);
    }
}

void test_ccd_without_linear_cast_tunnels(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_thin_wall(scene);
    const BodyId bullet = add_body(scene, sphere::create({.radius = 0.2f}), MotionType::DYNAMIC, {-2.0f, 0.0f, 0.0f});
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, bullet)).linear_velocity = vec3f::make(300.0f, 0.0f, 0.0f);
    step_world(*scene.world);
    // the discrete step jumps the wall
    CHECK(ctx, scene.world->ccd.ccd_bodies.length == 0);
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, bullet)) > 2.9f);
    release_world_scene(scene);
}

void test_ccd_contact_reported_on_impact_step(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    const BodyId wall = add_thin_wall(scene);
    const BodyId bullet = add_bullet(scene);

    step_world(*scene.world);

    // no discrete contact can exist at the start of the step: the sweep reported it
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 1);
    if (step_events(*scene.world).contacts_added.length == 1) {
        const ContactEvent &event = step_events(*scene.world).contacts_added[0];
        CHECK(ctx, (event.body_id_a == wall && event.body_id_b == bullet) || (event.body_id_a == bullet && event.body_id_b == wall));
        CHECK(ctx, event.body_id_a < event.body_id_b);
        // along the travel axis, from a to b: the wall (a) to the bullet (b) points back along -x
        CHECK(ctx, scalar::abs(vec3f::x(event.normal)) > 0.9f);
        CHECK(ctx, vec3f::x(event.normal) < 0.0f);
        CHECK(ctx, event.num_points >= 1);
    }
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, bullet)) < 0.0f);
    release_world_scene(scene);
}

void test_ccd_kinematic_plate_intercepts_at_its_final_pose(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    // a kinematic plate whose bottom face starts at y = 0.245, above the bullet, and ends at y = 0.185, inside its path
    const BodyId plate = add_body(scene, box::create({.half_extents = vec3f::make(0.1f, 0.5f, 5.0f)}), MotionType::KINEMATIC, {0.0f, 0.745f, 0.0f});
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, plate)).linear_velocity = vec3f::make(0.0f, -3.6f, 0.0f);
    const BodyId bullet = add_bullet(scene);

    step_world(*scene.world);

    CHECK(ctx, vec3f::y(rigid_body::get_position(*scene.world, plate)) - 0.5f < 0.2f);
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, bullet)) < 0.0f);
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 1);
    release_world_scene(scene);
}


void test_ccd_contact_creates_contact(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    const BodyId wall = add_thin_wall(scene);
    // far enough that no fat bounds overlap at the start of the step: the broadphase never finds the pair
    const BodyId bullet = add_bullet(scene, -5.0f);
    CHECK(ctx, contacts::find_contact(scene.world->contacts, *bodies::get(scene.world->bodies, wall), *bodies::get(scene.world->bodies, bullet)) == contacts::INVALID_CONTACT_KEY);

    step_world(*scene.world);

    const auto &pairs = step_events(*scene.world).pairs;
    CHECK(ctx, pairs.length == 1 && pairs[0].body_id_a == wall && pairs[0].body_id_b == bullet);
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 1);
    CHECK(ctx, contacts::find_contact(scene.world->contacts, *bodies::get(scene.world->bodies, wall), *bodies::get(scene.world->bodies, bullet)) != contacts::INVALID_CONTACT_KEY);
    CHECK(ctx, pair_contact_count(*scene.world, wall, bullet) == 1);
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, bullet)) < 0.0f);

    BodyContactData data;
    CHECK(ctx, rigid_body::get_contact_data(&data, 1, *scene.world, bullet) == 0);
    step_world(*scene.world);
    CHECK(ctx, rigid_body::get_contact_data(&data, 1, *scene.world, bullet) == 1 && data.num_points > 0);
    CHECK(ctx, contacts::find_contact(scene.world->contacts, *bodies::get(scene.world->bodies, wall), *bodies::get(scene.world->bodies, bullet)) != contacts::INVALID_CONTACT_KEY);
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, bullet)) < 0.0f);
    release_world_scene(scene);
}


namespace {

void gravity_off(WorldSettings &settings) { settings.gravity_enabled = false; }

}  // namespace

void test_ccd_body_index_only_for_ccd_bodies(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, gravity_off);
    const BodyId wall = add_body(scene, box::create({.half_extents = vec3f::make(0.5f, 5.0f, 5.0f)}), MotionType::STATIC, {20.0f, 0.0f, 0.0f});
    RigidBodySettings settings = body_settings(sphere::create({.radius = 0.1f}), scene.moving, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    settings.motion_quality = MotionQuality::LINEAR_CAST;
    const BodyId bullet = rigid_body::create(*scene.world, settings);
    rigid_body::set_linear_velocity(*scene.world, bullet, vec3f::make(200.0f, 0.0f, 0.0f));
    const BodyId bystander = add_body(scene, sphere::create({.radius = 0.1f}), MotionType::DYNAMIC, {0.0f, 5.0f, 0.0f});

    step_world(*scene.world);

    // the fast body keeps its record until the next step clears it
    CHECK(ctx, scene.world->ccd.ccd_bodies.length == 1);
    CHECK(ctx, bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, bullet)).ccd_body_index == 0);
    CHECK(ctx, bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, bystander)).ccd_body_index == -1);
    CHECK(ctx, bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, wall)).ccd_body_index == -1);
    // no hit: the whole displacement
    float velocity = 200.0f;
    float x = 0.0f;
    substep_motion(velocity, x, 0.0f, 0.05f, WORLD_TEST_DELTA_TIME, scene.world->settings.solver.substeps);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(*scene.world, bullet)), x, 1e-3f);

    rigid_body::set_linear_velocity(*scene.world, bullet, vec3f::make(0.0f, 0.0f, 0.0f));
    step_world(*scene.world);
    CHECK(ctx, scene.world->ccd.ccd_bodies.length == 0);
    CHECK(ctx, bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, bullet)).ccd_body_index == -1);
    CHECK(ctx, bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, bystander)).ccd_body_index == -1);
    CHECK(ctx, bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, wall)).ccd_body_index == -1);
    release_world_scene(scene);
}

void test_ccd_two_bullets_in_time_of_impact_order(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, gravity_off);
    const BodyId wall = add_thin_wall(scene);
    // the later one first in the ccd list: the resolution runs by impact time, and each body keeps its own record
    const BodyId far_bullet = add_bullet(scene, -4.0f);
    RigidBodySettings settings = body_settings(sphere::create({.radius = 0.2f}), scene.moving, MotionType::DYNAMIC, {-2.0f, 2.0f, 0.0f});
    settings.motion_quality = MotionQuality::LINEAR_CAST;
    const BodyId near_bullet = rigid_body::create(*scene.world, settings);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, near_bullet)).linear_velocity = vec3f::make(300.0f, 0.0f, 0.0f);

    step_world(*scene.world);

    CHECK(ctx, scene.world->ccd.ccd_bodies.length == 2);
    CHECK(ctx, scene.world->ccd.ccd_bodies[(uint32_t)bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, far_bullet)).ccd_body_index].body_index == bodies::get(scene.world->bodies, far_bullet)->index);
    CHECK(ctx, scene.world->ccd.ccd_bodies[(uint32_t)bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, near_bullet)).ccd_body_index].body_index == bodies::get(scene.world->bodies, near_bullet)->index);
    CHECK(ctx, scene.world->ccd.ccd_bodies[(uint32_t)bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, near_bullet)).ccd_body_index].hit_body_index == bodies::get(scene.world->bodies, wall)->index);
    CHECK(ctx, scene.world->ccd.ccd_bodies[(uint32_t)bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, near_bullet)).ccd_body_index].fraction <
               scene.world->ccd.ccd_bodies[(uint32_t)bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, far_bullet)).ccd_body_index].fraction);
    // both stopped at the wall's near face
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(*scene.world, far_bullet)), -0.3f, 0.025f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(*scene.world, near_bullet)), -0.3f, 0.025f);
    release_world_scene(scene);
}


namespace {

BodyId add_linear_cast_sphere(WorldScene &scene, float radius, float x, float y, float velocity_x, int32_t material_id = -1) {
    RigidBodySettings settings =
        body_settings(sphere::create({.radius = radius, .material_id = material_id}), scene.moving, MotionType::DYNAMIC, {x, y, 0.0f});
    settings.motion_quality = MotionQuality::LINEAR_CAST;
    const BodyId body = rigid_body::create(*scene.world, settings);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, body)).linear_velocity = vec3f::make(velocity_x, 0.0f, 0.0f);
    return body;
}

const CCD::Body &ccd_body_of(const WorldScene &scene, const RigidBody &body) {
    return scene.world->ccd.ccd_bodies[(uint32_t)bodies::sim(scene.world->bodies, body).ccd_body_index];
}

}  // namespace

void test_ccd_blocked_cast_inside_the_leaf_does_not_mark_a_move(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, gravity_off);
    World &world = *scene.world;
    const BodyId wall = add_thin_wall(scene);
    const BodyId bullet = add_linear_cast_sphere(scene, 1.0f, -1.125f, 0.0f, 300.0f);
    const RigidBody &body = *bodies::get(world.bodies, bullet);
    const AABox before = broadphase::read_fat_bounds(world.broadphase, body);
    step_world(world);
    const AABox after = broadphase::read_fat_bounds(world.broadphase, body);
    CHECK(ctx, pair_contact_count(world, wall, bullet) == 1);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, bullet)), -1.08f, 0.0001f);
    CHECK(ctx, aabox::contains(before, bodies::sim(world.bodies, body).aabb));
    CHECK(ctx, vec3f::exact_equals(before.min, after.min) && vec3f::exact_equals(before.max, after.max));
    CHECK(ctx, !body.in_move_set);
    release_world_scene(scene);
}

void test_ccd_sees_a_dynamic_target_after_it_escapes_its_initial_leaf(TestCtx &ctx) {
    for (int reverse = 0; reverse < 2; reverse++) {
        WorldScene scene = make_world_scene(ctx, gravity_off);
        World &world = *scene.world;
        auto target = [&]() {
            return add_body(scene, sphere::create({.radius = 0.2f}), MotionType::DYNAMIC, {0, 3, 0});
        };
        const BodyId first = reverse ? target() : add_bullet(scene);
        const BodyId second = reverse ? add_bullet(scene) : target();
        const BodyId b = reverse ? first : second;
        const BodyId a = reverse ? second : first;
        rigid_body::set_linear_velocity(world, b, vec3f::make(0, -180, 0));
        step_world(world);
        CHECK(ctx, step_events(world).contacts_added.length == 1);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, a)), -0.38f, 0.001f);
        CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(world, b)), 0.0f, 0.003f);
        CHECK(ctx, vec3f::x(rigid_body::get_linear_velocity(world, b)) > 100.0f);
        release_world_scene(scene);
    }
}

void test_ccd_head_on_pair_misses_when_neither_cast_reaches_the_other_leaf(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    const BodyId a = add_linear_cast_sphere(scene, 0.2f, -3.0f, 0.0f, 300.0f);
    const BodyId b = add_linear_cast_sphere(scene, 0.2f, 3.0f, 0.0f, -300.0f);

    step_world(*scene.world);

    CHECK(ctx, ccd_body_of(scene, *bodies::get(scene.world->bodies, a)).hit_body_index == ~0u);
    CHECK(ctx, ccd_body_of(scene, *bodies::get(scene.world->bodies, b)).hit_body_index == ~0u);
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, a)) > 1.99f);
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, b)) < -1.99f);
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 0);
    release_world_scene(scene);
}

void test_ccd_target_stopped_earlier_against_something_else_takes_no_response(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    // a chases b; b reaches the wall at 0.28 of the step, a reaches b's swept path at 0.35 and the wall at 0.43
    const BodyId a = add_linear_cast_sphere(scene, 0.5f, -4.05f, 0.0f, 480.0f);
    const BodyId b = add_linear_cast_sphere(scene, 0.5f, -2.0f, 0.0f, 300.0f);
    const BodyId wall = add_thin_wall(scene);

    step_world(*scene.world);
    const auto &events = step_events(*scene.world).contacts_added;
    CHECK(ctx, events.length == 2 && events[0].body_id_a == a && events[0].body_id_b == b &&
               events[1].body_id_a == b && events[1].body_id_b == wall);
    CHECK(ctx, ccd_body_of(scene, *bodies::get(scene.world->bodies, b)).hit_body_index == bodies::get(scene.world->bodies, wall)->index);
    CHECK(ctx, ccd_body_of(scene, *bodies::get(scene.world->bodies, a)).hit_body_index == bodies::get(scene.world->bodies, b)->index);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(*scene.world, b)), -0.58f, 0.001f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(*scene.world, a)), -1.23f, 0.01f);
    CHECK(ctx, scalar::abs(vec3f::x(rigid_body::get_linear_velocity(*scene.world, b))) < 1.0f);
    CHECK(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, a)) > 479.0f);
    release_world_scene(scene);
}

void test_ccd_kinematic_linear_cast_target_does_not_shift_the_contact(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    // the wall slides 1 unit along +y this step; it is kinematic, so it moves during integration like any other
    RigidBodySettings settings =
        body_settings(box::create({.half_extents = vec3f::make(0.1f, 5.0f, 5.0f)}), scene.moving, MotionType::KINEMATIC, {0.0f, 0.0f, 0.0f});
    settings.motion_quality = MotionQuality::LINEAR_CAST;
    const BodyId wall = rigid_body::create(*scene.world, settings);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, wall)).linear_velocity = vec3f::make(0.0f, 60.0f, 0.0f);
    add_bullet(scene);

    step_world(*scene.world);

    // the sphere meets the wall's face on its own line of travel, y = 0, not 0.34 units up the wall
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 1);
    if (step_events(*scene.world).contacts_added.length == 1) {
        const ContactEvent &event = step_events(*scene.world).contacts_added[0];
        CHECK(ctx, event.body_id_a == wall);
        CHECK(ctx, event.num_points == 1);
        CHECK_NEAR(ctx, vec3f::y(event.points_a[0]), 0.0f, 0.005f);
    }
    release_world_scene(scene);
}

void test_ccd_contact_with_bodies_swapped_negates_normal_and_swaps_materials(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    // the wall is created first, so it has the lower id and comes first in the report
    const BodyId wall = add_body(scene, box::create({.half_extents = vec3f::make(0.1f, 5.0f, 5.0f), .material_id = 7}), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    const BodyId bullet = add_linear_cast_sphere(scene, 0.2f, -2.0f, 0.0f, 300.0f, 3);

    step_world(*scene.world);

    CHECK(ctx, step_events(*scene.world).contacts_added.length == 1);
    if (step_events(*scene.world).contacts_added.length == 1) {
        const ContactEvent &event = step_events(*scene.world).contacts_added[0];
        CHECK(ctx, event.body_id_a == wall && event.body_id_b == bullet);
        // from a (the wall) to b (the bullet): back along -x
        CHECK(ctx, vec3f::x(event.normal) < -0.9f);
        CHECK(ctx, event.material_id_a == 7 && event.material_id_b == 3);
    }
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, bullet)) < 0.0f);
    release_world_scene(scene);
}

void test_ccd_independent_wall_hit_survives_a_head_on_miss(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    // a and b converge as above; c, created last, hits its own wall first and sorts ahead of both
    const BodyId a = add_linear_cast_sphere(scene, 0.2f, -3.0f, 0.0f, 300.0f);
    const BodyId b = add_linear_cast_sphere(scene, 0.2f, 3.0f, 0.0f, -300.0f);
    const BodyId c = add_linear_cast_sphere(scene, 0.2f, -2.0f, 20.0f, 300.0f);
    add_body(scene, box::create({.half_extents = vec3f::make(0.1f, 1.0f, 1.0f)}), MotionType::STATIC, {0.0f, 20.0f, 0.0f});

    step_world(*scene.world);
    const auto &events = step_events(*scene.world).contacts_added;
    CHECK(ctx, events.length == 1 && events[0].body_id_a == c);
    CHECK(ctx, ccd_body_of(scene, *bodies::get(scene.world->bodies, a)).body_index == bodies::get(scene.world->bodies, a)->index);
    CHECK(ctx, ccd_body_of(scene, *bodies::get(scene.world->bodies, b)).body_index == bodies::get(scene.world->bodies, b)->index);
    CHECK(ctx, ccd_body_of(scene, *bodies::get(scene.world->bodies, c)).body_index == bodies::get(scene.world->bodies, c)->index);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(*scene.world, c)), -0.3f, 0.025f);
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, a)) > vec3f::x(rigid_body::get_position(*scene.world, b)));
    release_world_scene(scene);
}

void test_ccd_grazing_contact_uses_the_discrete_targets_final_pose(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    // a small a keeps its allowed penetration (a quarter of its radius) small, so the grazing hit is kept
    const BodyId a = add_linear_cast_sphere(scene, 0.02f, 0.0f, 0.0f, 15.0f);
    const BodyId b = add_body(scene, sphere::create({.radius = 0.5f}), MotionType::DYNAMIC, {0.28f, 0.47f, 0.0f});
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, b)).linear_velocity = vec3f::make(0.0f, 2.7f, 0.0f);

    step_world(*scene.world);

    const CCD::Body &ccd_body_a = ccd_body_of(scene, *bodies::get(scene.world->bodies, a));
    CHECK(ctx, ccd_body_a.hit_body_index == bodies::get(scene.world->bodies, b)->index);
    CHECK_NEAR(ctx, ccd_body_a.fraction, 0.8235f, 0.001f);
    CHECK_NEAR(ctx, vec3f::y(ccd_body_a.contact_normal), 0.9903f, 0.001f);
    const Vec3f relative_velocity = vec3f::subtract(rigid_body::get_linear_velocity(*scene.world, b), rigid_body::get_linear_velocity(*scene.world, a));
    CHECK_NEAR(ctx, vec3f::dot(relative_velocity, ccd_body_a.contact_normal), 0.0f, 5e-4f);
    release_world_scene(scene);
}

void test_ccd_slow_linear_cast_target_contributes_velocity_from_its_final_pose(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    const BodyId a = add_linear_cast_sphere(scene, 0.1f, 0.0f, 0.0f, 60.0f);
    const BodyId b = add_linear_cast_sphere(scene, 1.0f, 2.03f, 0.0f, 2.4f);

    step_world(*scene.world);

    const RigidBody &target = *bodies::get(scene.world->bodies, b);
    const CCD::Body &cast = ccd_body_of(scene, *bodies::get(scene.world->bodies, a));
    CHECK(ctx, bodies::sim(scene.world->bodies, target).ccd_body_index == -1);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(*scene.world, b)), 2.07f, 0.0001f);
    CHECK(ctx, cast.hit_body_index == ~0u && cast.fraction == 1.0f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(*scene.world, a)), 1.0f, 0.001f);
    release_world_scene(scene);
}

void test_ccd_equal_hits_are_independent_of_tree_order(TestCtx &ctx) {
    auto run = [&](bool reverse) {
        WorldScene scene = make_world_scene(ctx, gravity_off);
        World &world = *scene.world;
        const BodyId first = add_thin_wall(scene);
        const BodyId second = add_thin_wall(scene);
        rigid_body::set_restitution(world, second, 1.0f);
        if (reverse) {
            RigidBody *a = bodies::get(world.bodies, first);
            RigidBody *b = bodies::get(world.bodies, second);
            broadphase::remove_body(world.broadphase, a);
            broadphase::remove_body(world.broadphase, b);
            broadphase::add_body(world.broadphase, world.bodies, b, world.settings.layers);
            broadphase::add_body(world.broadphase, world.bodies, a, world.settings.layers);
        }
        const BodyId bullet = ccd_scene::fire(scene, -2, 0, 300);
        step_world(world);
        const auto begins = world::contact_begin_events(world);
        CHECK(ctx, begins.length == 1 && begins[0].body_id_a == first);
        ccd_scene::Hash hash;
        ccd_scene::trace(hash, world, bullet);
        release_world_scene(scene);
        return hash.value;
    };
    const uint32_t reference = run(false);
    CHECK(ctx, run(true) == reference);
}

void test_ccd_equal_hits_prefer_the_lower_nested_sub_shape_id(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) {
        gravity_off(settings);
        settings.ccd.max_penetration = 0.0f;
    });
    Shape *wall = box::create({.half_extents = vec3f::make(0.1f, 1, 1)});
    auto pair = [](Shape *a, float x_a, Shape *b, float x_b) {
        const CompoundShapeSettings::Child children[] = {
            {vec3f::make(x_a, 0, 0), quatf::identity(), a},
            {vec3f::make(x_b, 0, 0), quatf::identity(), b},
        };
        return compound::create({.children = children, .num_children = 2});
    };
    Shape *first = pair(wall, 6, wall, 0);
    Shape *second = pair(wall, 0, wall, 6);
    add_body(scene, pair(first, 0, second, 0), MotionType::STATIC, {0, 0, 0});
    ccd_scene::fire(scene, -2, 0, 300);
    step_world(*scene.world);
    const auto begins = world::contact_begin_events(*scene.world);
    SubShapeIdBuilder outer, inner;
    sub_shape::push_index(outer, sub_shape::builder(), 1, 2);
    sub_shape::push_index(inner, outer, 0, 2);
    CHECK(ctx, begins.length == 1 && begins[0].sub_shape_id_a == inner.value);
    release_world_scene(scene);
}

void test_ccd_approaching_target_beats_a_nearer_box_in_either_subtree(TestCtx &ctx) {
    auto run = [&](bool target_in_subtree) {
        WorldScene scene = make_world_scene(ctx, gravity_off);
        World &world = *scene.world;
        const BodyId owner = ccd_scene::fire(scene, -2, 0, 300);
        const BodyId target = ccd_scene::fire(scene, 1.5f, 0, -300);
        const BodyId far_a = add_body(scene, sphere::create({.radius = 0.2f}), MotionType::KINEMATIC, {10, 10, 10});
        const BodyId far_b = add_body(scene, sphere::create({.radius = 0.2f}), MotionType::KINEMATIC, {10, 20, 10});
        const BodyId wall = add_body(scene, box::create({.half_extents = vec3f::make(0.1f, 1, 1)}), MotionType::KINEMATIC, {0, 0, 0});
        const BodyId order[] = {owner, target_in_subtree ? target : wall, far_a, far_b, target_in_subtree ? wall : target};
        QuadTree &tree = world.broadphase.trees[world.settings.layers.object_layer_to_broadphase_layer[scene.moving]];
        for (BodyId id : order) quad_tree::remove(tree, bodies::get(world.bodies, id));
        tree = quad_tree::create();
        for (BodyId id : order) {
            RigidBody *body = bodies::get(world.bodies, id);
            quad_tree::add(tree, body, bodies::sim(world.bodies, *body));
        }
        tree.dirty = false;
        step_world(world);
        const auto &cast = ccd_body_of(scene, *bodies::get(world.bodies, owner));
        CHECK(ctx, cast.hit_body_index == body_id::index(target));
        ccd_scene::Hash hash;
        ccd_scene::trace(hash, world, owner);
        release_world_scene(scene);
        return hash.value;
    };
    const uint32_t reference = run(false);
    CHECK(ctx, run(true) == reference);
}

void test_ccd_candidates_and_impacts_are_identical_across_workers(TestCtx &ctx) {
    const uint32_t reference = ccd_scene::run(ctx, {});
    WorldSettings::Tasks tasks;
    tasks.worker_count = 3;
    tasks.enqueue_task = collide_scene::run_task_now;
    tasks.finish_task = collide_scene::finish_task_that_ran;
    CHECK(ctx, ccd_scene::run(ctx, tasks) == reference);
}

void test_ccd_pair_validates_once_across_rejected_and_accepted_sub_shapes(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, gravity_off);
    World &world = *scene.world;
    Shape *wall = box::create({.half_extents = vec3f::make(0.1f, 1, 1)});
    CompoundShapeSettings::Child children[] = {
        {vec3f::zero(), quatf::identity(), wall},
        {vec3f::make(2, 0, 0), quatf::identity(), wall},
    };
    const BodyId target = add_body(scene, compound::create({.children = children, .num_children = 2}), MotionType::STATIC, {0, 0, 0});
    const BodyId bullet = add_bullet(scene);
    EventLog &log = step_events(world);
    struct Validation {
        uint32_t points;
        uint32_t without_index;
    } validation = {};
    log.user = &validation;
    log.reject_contact = [](EventLog &log, const ContactEvent &contact) {
        Validation &v = *static_cast<Validation *>(log.user);
        v.points++;
        if (contact.contact_index == contacts::INVALID_CONTACT_KEY) v.without_index++;
        return vec3f::x(contact.points_a[0]) < 1.0f;
    };
    step_world(world);
    CHECK(ctx, log.pairs.length == 1 && log.pairs[0].contact_index == contacts::INVALID_CONTACT_KEY);
    CHECK(ctx, validation.points == 2 && validation.without_index == 2);
    CHECK(ctx, log.contacts_added.length == 1 && log.contacts_added[0].contact_index >= 0);
    CHECK(ctx, pair_contact_count(world, target, bullet) == 1);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, bullet)), 1.72f, 0.001f);
    release_world_scene(scene);
}

void test_ccd_overtaking_only_hits_when_the_rear_body_owns_the_lower_id(TestCtx &ctx) {
    dispatch::init();
    for (int reverse = 0; reverse < 2; reverse++) {
        WorldScene scene = ccd_scene::make_scene({});
        World &world = *scene.world;
        const BodyId first = reverse ? ccd_scene::fire(scene, -2, 0, 300) : ccd_scene::fire(scene, 0, 0, 60);
        const BodyId second = reverse ? ccd_scene::fire(scene, 0, 0, 60) : ccd_scene::fire(scene, -2, 0, 300);
        const BodyId front = reverse ? second : first;
        const BodyId rear = reverse ? first : second;
        step_world(world);
        const bool rear_casts = rear < front;
        CHECK(ctx, world::contact_begin_events(world).length == (rear_casts ? 1u : 0u));
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, front)), rear_casts ? 0.4f : 1.0f, 0.001f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, rear)), rear_casts ? 0.02f : 2.9974f, 0.001f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, front)), rear_casts ? 179.85f : 59.95f, 0.01f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, rear)), rear_casts ? 179.85f : 299.75f, 0.01f);
        release_world_scene(scene);
    }
}

void test_ccd_ownership_uses_the_id_including_the_reused_slots_sequence(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, gravity_off);
    World &world = *scene.world;
    const BodyId removed = add_bullet(scene);
    const BodyId rear = add_bullet(scene);
    CHECK(ctx, rigid_body::remove(world, removed));
    const BodyId front = add_linear_cast_sphere(scene, 0.2f, 0, 0, 60);
    CHECK(ctx, body_id::index(front) < body_id::index(rear) && rear < front);
    step_world(world);
    CHECK(ctx, ccd_body_of(scene, *bodies::get(world.bodies, rear)).hit_body_index == body_id::index(front));
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, front)), 0.4f, 0.001f);
    release_world_scene(scene);
}

void test_ccd_earlier_cast_cancels_a_later_wall_response_after_both_callbacks(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, gravity_off);
    World &world = *scene.world;
    const BodyId rear = add_bullet(scene);
    const BodyId front = add_linear_cast_sphere(scene, 0.2f, -1.5f, 0, 120);
    const BodyId wall = add_thin_wall(scene);
    step_world(world);
    const auto &events = step_events(world).contacts_added;
    CHECK(ctx, events.length == 2 && events[0].body_id_a == rear && events[0].body_id_b == front &&
               events[1].body_id_a == front && events[1].body_id_b == wall);
    const CCD::Body &a = ccd_body_of(scene, *bodies::get(world.bodies, rear));
    const CCD::Body &b = ccd_body_of(scene, *bodies::get(world.bodies, front));
    CHECK(ctx, b.hit_body_index == ~0u && b.fraction > a.fraction && b.fraction_plus_slop == a.fraction);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, front)), -1.43333f, 0.001f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, front)), 209.825f, 0.01f);
    release_world_scene(scene);
}

void test_ccd_glancing_hit_needs_the_owners_cast_to_reach_the_target_leaf(TestCtx &ctx) {
    dispatch::init();
    const uint32_t steps[] = {1u, 4u, 8u};
    for (uint32_t substeps : steps) {
        for (int run = 0; run < 4; run++) {
            WorldScene scene = ccd_scene::make_scene({});
            World &world = *scene.world;
            world.settings.solver.substeps = substeps;
            const float translation = run >= 2 ? 80.0f : 0.0f;
            BodyId ids[2];
            for (int i = 0; i < 2; i++) {
                const int k = i ^ (run & 1);
                RigidBodySettings settings = body_settings(sphere::create({.radius = k ? 0.35f : 0.2f}), scene.moving,
                    MotionType::DYNAMIC, {k ? 1.0f : -1.0f, k ? 0.2f : 0.0f, 0.0f});
                settings.linear_damping = 0.0f;
                settings.motion_quality = MotionQuality::LINEAR_CAST;
                settings.observes_contacts = true;
                ids[k] = rigid_body::create(world, settings);
                rigid_body::set_linear_velocity(world, ids[k], vec3f::make(k ? -60.0f : 180.0f, translation, 0));
            }
            step_world(world);
            const bool reaches = ids[0] < ids[1];
            CHECK(ctx, world::contact_begin_events(world).length == (reaches ? 1u : 0u));
            const CCD::Body &fast = ccd_body_of(scene, *bodies::get(world.bodies, ids[0]));
            CHECK(ctx, (fast.hit_body_index != ~0u) == reaches);
            if (reaches) {
                CHECK_NEAR(ctx, fast.fraction, 0.3719f, 0.001f);
                CHECK_NEAR(ctx, vec3f::y(fast.contact_normal), 0.2f / 0.55f, 0.001f);
                const float hit_y = translation * WORLD_TEST_DELTA_TIME * fast.fraction;
                CHECK_NEAR(ctx, vec3f::y(fast.contact_point), hit_y + 0.2f * vec3f::y(fast.contact_normal), 0.001f);
            } else {
                CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, ids[0])), 180.0f, 0.001f);
                CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, ids[1])), -60.0f, 0.001f);
            }
            release_world_scene(scene);
        }
    }
}

void test_ccd_second_incoming_cast_misses_the_targets_original_leaf(TestCtx &ctx) {
    dispatch::init();
    for (int second = 0; second < 2; second++) {
        WorldScene scene = ccd_scene::make_scene({});
        World &world = *scene.world;
        auto fire = [&](float x, float y, float vx, float vy, uint32_t group) {
            RigidBodySettings settings = body_settings(sphere::create({.radius = 0.2f}), scene.moving, MotionType::DYNAMIC, {x, y, 0.0f});
            settings.motion_quality = MotionQuality::LINEAR_CAST;
            settings.observes_contacts = true;
            settings.collision_groups = group;
            settings.collision_mask = 3u ^ group;
            const BodyId id = rigid_body::create(world, settings);
            rigid_body::set_linear_velocity(world, id, vec3f::make(vx, vy, 0));
            return id;
        };
        const BodyId a = fire(-1.4f, 0.2f, 300, 0, 1);
        const BodyId c = second ? fire(3.4f, 0.6f, -300, 0, 1) : a;
        const BodyId b = fire(0, 0, 0, 60, 2);
        step_world(world);
        const auto begins = world::contact_begin_events(world);
        CHECK(ctx, begins.length == 1);
        CHECK(ctx, begins.length && begins[0].body_id_a == a && begins[0].body_id_b == b);
        CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(world, b)), 0.200f, 0.001f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, b)), 66.61f, 0.1f);
        if (second) CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, c)), -299.75f, 0.05f);
        release_world_scene(scene);
    }
}

void test_ccd_two_incoming_casts_can_overwrite_the_targets_travel(TestCtx &ctx) {
    dispatch::init();
    WorldScene scene = ccd_scene::make_scene({});
    World &world = *scene.world;
    const BodyId fast = ccd_scene::fire(scene, 2.5f, 0, -240);
    const BodyId slow = ccd_scene::fire(scene, -0.6f, 0, 90);
    const BodyId target = ccd_scene::fire(scene, 0, 0, 60);
    step_world(world);
    const auto begins = world::contact_begin_events(world);
    CHECK(ctx, begins.length == 2 && begins[0].body_id_a == fast && begins[0].body_id_b == target &&
               begins[1].body_id_a == slow && begins[1].body_id_b == target);
    const CCD::Body &b = ccd_body_of(scene, *bodies::get(world.bodies, target));
    CHECK(ctx, b.fraction == 1.0f && b.fraction_plus_slop == ccd_body_of(scene, *bodies::get(world.bodies, fast)).fraction);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, target)), 0.42f, 0.001f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, target)), -82.43f, 0.05f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, slow)), 74.94f, 0.05f);
    release_world_scene(scene);
}

void test_ccd_adjusted_fraction_orders_impulses_while_cast_order_orders_callbacks(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, gravity_off);
    World &world = *scene.world;
    const BodyId slow = add_linear_cast_sphere(scene, 0.2f, -0.6f, 0, 30);
    const BodyId fast = add_linear_cast_sphere(scene, 0.2f, 2.5f, 0, -300);
    const BodyId target = add_body(scene, sphere::create({.radius = 0.2f}), MotionType::DYNAMIC, {0, 0, 0});
    step_world(world);
    const auto &events = step_events(world).contacts_added;
    CHECK(ctx, events.length == 2 && events[0].body_id_a == slow && events[1].body_id_a == fast);
    const CCD::Body &a = ccd_body_of(scene, *bodies::get(world.bodies, slow));
    const CCD::Body &b = ccd_body_of(scene, *bodies::get(world.bodies, fast));
    CHECK(ctx, a.fraction < b.fraction && a.fraction_plus_slop > b.fraction_plus_slop);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, fast)), -149.875f, 0.01f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, target)), -59.95f, 0.01f);
    release_world_scene(scene);
}

void test_ccd_surface_velocity_does_not_change_the_impact_impulse(TestCtx &ctx) {
    for (int order = 0; order < 2; order++) {
        for (int edit = 0; edit < 2; edit++) {
            WorldScene scene = make_world_scene(ctx, gravity_off);
            World &world = *scene.world;
            struct Listener : ContactListener {
                int calls;
                bool edit;
            } listener = {};
            listener.edit = edit != 0;
            listener.on_contact_added = [](ContactListener &self, const ContactEvent &, ContactSettings &settings) {
                Listener &l = static_cast<Listener &>(self);
                l.calls++;
                settings.combined_friction = 1.0f;
                if (l.edit) {
                    settings.relative_linear_surface_velocity = vec3f::make(0, 20, 0);
                    settings.relative_angular_surface_velocity = vec3f::make(0, 0, 10);
                }
            };
            world::set_contact_listener(world, &listener);
            if (order == 0) add_thin_wall(scene);
            const BodyId bullet = add_bullet(scene);
            if (order == 1) add_thin_wall(scene);
            step_world(world);
            CHECK(ctx, listener.calls == 1);
            CHECK_NEAR(ctx, vec3f::length(rigid_body::get_linear_velocity(world, bullet)), 0.0f, 0.01f);
            CHECK_NEAR(ctx, vec3f::length(rigid_body::get_angular_velocity(world, bullet)), 0.0f, 0.01f);
            release_world_scene(scene);
        }
    }
}

void test_ccd_separating_impact_point_still_solves_the_normal_constraint(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, gravity_off);
    World &world = *scene.world;
    add_body(scene, box::create({.half_extents = vec3f::make(0.05f, 0.2f, 1.0f)}), MotionType::STATIC, {0, 2, 0});
    CompoundShapeSettings::Child children[] = {
        {vec3f::make(0, 2, 0), quatf::identity(), sphere::create({.radius = 0.2f})},
        {vec3f::make(0, -2, 0), quatf::identity(), sphere::create({.radius = 0.2f})},
    };
    RigidBodySettings settings = body_settings(compound::create({.children = children, .num_children = 2}), scene.moving,
                                               MotionType::DYNAMIC, {-0.7f, 0, 0});
    settings.motion_quality = MotionQuality::LINEAR_CAST;
    settings.quaternion = quatf::set_axis_angle(vec3f::make(0, 0, 1), -0.6f);
    settings.linear_damping = settings.angular_damping = 0.0f;
    const BodyId id = rigid_body::create(world, settings);
    rigid_body::set_linear_velocity(world, id, vec3f::make(48, 0, 0));
    rigid_body::set_angular_velocity(world, id, vec3f::make(0, 0, 36));
    step_world(world);
    CHECK(ctx, step_events(world).contacts_added.length == 1);
    CHECK(ctx, vec3f::x(rigid_body::get_linear_velocity(world, id)) > 48.0f);
    CHECK(ctx, vec3f::z(rigid_body::get_angular_velocity(world, id)) < 36.0f);
    release_world_scene(scene);
}

void test_ccd_swept_pure_spin_plane(TestCtx &ctx) {
    for (int swept = 0; swept < 2; swept++) {
        WorldScene scene = make_world_scene(ctx);
        World &world = *scene.world;
        const BodyId ground = add_body(scene, plane::create({}), MotionType::STATIC, {});
        const auto quality = swept ? MotionQuality::LINEAR_ANGULAR_CAST : MotionQuality::LINEAR_CAST;
        const BodyId id = ccd_scene::blade(scene, ccd_scene::rod(), {0, 0.6f, 0}, quality);
        step_world(world);
        const BodySim &sim = bodies::sim(world.bodies, *bodies::get(world.bodies, id));
        const float tip = 0.6f + vec3f::y(vec3f::transform_quat(vec3f::make(-2, -0.025f, 0), sim.quaternion));
        CHECK(ctx, world.ccd.paths.length == (uint32_t)swept);
        CHECK(ctx, world::contact_begin_events(world).length == (uint32_t)swept);
        CHECK(ctx, near3(sim.center_of_mass_position, 0, 0.6f, 0, 1e-6f));
        if (swept && world.ccd.paths.length) {
            CHECK_NEAR(ctx, tip, 0.005f, toi::TOLERANCE);
            const int32_t pair = contacts::find_contact(world.contacts, *bodies::get(world.bodies, ground), *bodies::get(world.bodies, id));
            CHECK(ctx, pair != contacts::INVALID_CONTACT_KEY && !world.contacts.contacts[(uint32_t)pair].pose_cache.valid);
            const auto &cast = world.ccd.ccd_bodies[0];
            CHECK(ctx, cast.fraction > 0 && cast.fraction < 1 && cast.fraction == cast.fraction_plus_slop);
            CHECK(ctx, vec3f::z(rigid_body::get_angular_velocity(world, id)) < 30);
            const auto inertia = motion_properties::get_inverse_inertia_for_rotation(sim.motion, mat4f::from_quat(sim.quaternion));
            for (int i = 0; i < 3; i++) CHECK(ctx, v4f::all_true(v4f::eq(inertia.c[i], sim.motion.world_inverse_inertia.c[i])));
            step_world(world, 0.0f);
            CHECK(ctx, world.ccd.paths.length == 1);
        } else CHECK(ctx, tip < -0.3f);
        release_world_scene(scene);
    }
}

void test_ccd_swept_clearance_and_axial_spin(TestCtx &ctx) {
    for (int capsule = 0; capsule < 2; capsule++) {
        WorldScene scene = make_world_scene(ctx);
        World &world = *scene.world;
        add_body(scene, plane::create({}), MotionType::STATIC, {});
        Shape *shape = capsule ? capsule::create({.half_height_of_cylinder = 2, .radius = 0.025f}) : ccd_scene::rod();
        const BodyId id = ccd_scene::blade(scene, shape, {0, capsule ? 2.1f : 0.1f, 0}, MotionQuality::LINEAR_ANGULAR_CAST,
                                           quatf::identity(), capsule ? vec3f::make(0, 30, 0) : vec3f::make(30, 0, 0));
        const BodyId control = ccd_scene::blade(scene, shape, {10, 10, 0}, MotionQuality::DISCRETE,
                                                quatf::identity(), rigid_body::get_angular_velocity(world, id));
        step_world(world);
        CHECK(ctx, world.ccd.paths.length == 1 && world.ccd.ccd_bodies[0].fraction_plus_slop == 1);
        CHECK(ctx, world::contact_begin_events(world).length == 0);
        CHECK(ctx, vec3f::exact_equals(rigid_body::get_angular_velocity(world, id), rigid_body::get_angular_velocity(world, control)));
        CHECK(ctx, v4f::all_true(v4f::eq(rigid_body::get_quaternion(world, id).v, rigid_body::get_quaternion(world, control).v)));
        release_world_scene(scene);
    }
}

void test_ccd_swept_moving_pair_either_owner(TestCtx &ctx) {
    for (int mode = 0; mode < 3; mode++) {
        WorldScene scene = make_world_scene(ctx);
        World &world = *scene.world;
        BodyId bodies[2];
        for (int i = 0; i < 2; i++) {
            const auto quality = mode == i ? MotionQuality::LINEAR_CAST : MotionQuality::LINEAR_ANGULAR_CAST;
            bodies[i] = ccd_scene::blade(scene, sphere::create({.radius = 0.25f}), {i ? 1.0f : -1.0f, 0, 0}, quality);
            rigid_body::set_linear_velocity(world, bodies[i], vec3f::make(i ? -120.0f : 120.0f, 0, 0));
        }
        step_world(world);
        CHECK(ctx, world.ccd.paths.length == 2 && world.ccd.results[0].tests == 1 && world.ccd.results[1].tests == 0);
        CHECK(ctx, world::contact_begin_events(world).length == 1);
        for (int i = 0; i < 2; i++) {
            CHECK_NEAR(ctx, world.ccd.ccd_bodies[i].fraction_plus_slop, 0.375f, 1e-5f);
            CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, bodies[i])), i ? 0.25f : -0.25f, 1e-5f);
            CHECK_NEAR(ctx, quatf::z(rigid_body::get_quaternion(world, bodies[i])), mode == i ? 0.2471f : 0.093f, 0.001f);
        }
        release_world_scene(scene);
    }
}

void test_ccd_swept_wakes_sleeping_target(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.gravity_enabled = false; });
    World &world = *scene.world;
    const BodyId target = add_body(scene, sphere::create({.radius = 0.12f}), MotionType::DYNAMIC, {-1.8f, 0, 0});
    for (int i = 0; i < 35; i++) step_world(world);
    CHECK(ctx, rigid_body::is_sleeping(world, target));
    ccd_scene::blade(scene, ccd_scene::rod(), {0, 0.6f, 0});
    step_world(world);
    CHECK(ctx, !rigid_body::is_sleeping(world, target));
    CHECK(ctx, vec3f::y(rigid_body::get_linear_velocity(world, target)) < 0);
    CHECK(ctx, world.ccd.paths.length == 1 && world.ccd.results[0].failed == 0);
    release_world_scene(scene);
}

void test_ccd_swept_arc_only_post_and_clearance(TestCtx &ctx) {
    for (int clear = 0; clear < 2; clear++) {
        WorldScene scene = make_world_scene(ctx);
        World &world = *scene.world;
        const float post = clear ? 2.06f : 1.985f;
        add_body(scene, sphere::create({.radius = 0.02f}), MotionType::STATIC, {post, 0, 0});
        const BodyId id = ccd_scene::blade(scene, ccd_scene::rod(), {}, MotionQuality::LINEAR_ANGULAR_CAST,
                                           quatf::set_axis_angle(vec3f::axis_z(), -0.25f));
        const auto &sim = bodies::sim(world.bodies, *bodies::get(world.bodies, id));
        CHECK(ctx, vec3f::x(sim.aabb.max) < post - 0.02f);
        step_world(world);
        CHECK(ctx, world.ccd.paths.length == 1 && (clear || world.ccd.results[0].tests == 1) && world.ccd.results[0].failed == 0);
        if (!world.ccd.paths.length) { release_world_scene(scene); continue; }
        const auto &path = world.ccd.paths[0].sweep;
        CHECK(ctx, vec3f::x(vec3f::transform_quat(vec3f::make(2, -0.025f, 0), path.end)) < post - 0.02f);
        const auto &cast = world.ccd.ccd_bodies[0];
        CHECK(ctx, (cast.hit_body_index == ~0u) == (clear != 0));
        if (!clear) {
            const Quatf q = rigid_body::get_quaternion(world, id);
            CHECK_NEAR(ctx, -2 * post * quatf::z(q) * quatf::w(q) - 0.025f, 0.02f, toi::TOLERANCE);
        }
        release_world_scene(scene);
    }
}

void test_ccd_swept_mesh_seam_front_back_and_mirror(TestCtx &ctx) {
    const float vertices[] = {-4, 0, -4, -4, 0, 4, 4, 0, 4, 4, 0, -4};
    const uint32_t indices[] = {0, 1, 2, 0, 2, 3};
    const int32_t materials[] = {7, 8};
    for (int mode = 0; mode < 4; mode++) {
        WorldScene scene = make_world_scene(ctx);
        World &world = *scene.world;
        Shape *mesh = triangle_mesh::create({.positions = vertices, .num_positions = 4, .indices = indices, .num_indices = 6,
                                              .material_ids = materials});
        const bool mirrored = (mode & 1) != 0;
        const bool back = mode >= 2;
        if (mirrored) mesh = scaled::create({.shape = mesh, .scale = vec3f::make(-1, 1, 1)});
        add_body(scene, mesh, MotionType::STATIC, {});
        const BodyId id = ccd_scene::blade(scene, ccd_scene::rod(), {0, back ? -0.6f : 0.6f, mirrored ? 1.9f : -1.9f});
        rigid_body::set_linear_velocity(world, id, vec3f::make(0, back ? -1.0f : 1.0f, 0));
        step_world(world);
        const auto &events = step_events(world).contacts_added;
        CHECK(ctx, world.ccd.paths.length == 1 && world.ccd.results[0].tests > 0 && world.ccd.results[0].failed == 0);
        CHECK(ctx, events.length == (back ? 0u : 1u));
        if (events.length) {
            CHECK(ctx, vec3f::y(events[0].normal) > 0.999f);
            CHECK(ctx, events[0].material_id_a == 7 || events[0].material_id_a == 8);
            CHECK(ctx, events[0].penetration == 0);
            const Vec3f tip = vec3f::add(rigid_body::get_position(world, id),
                                         vec3f::transform_quat(vec3f::make(-2, -0.025f, 0), rigid_body::get_quaternion(world, id)));
            CHECK_NEAR(ctx, vec3f::y(tip), 0.005f, toi::TOLERANCE);
        }
        release_world_scene(scene);
    }
}

void test_ccd_swept_nested_compound_pivot_and_materials(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    World &world = *scene.world;
    const CompoundShapeSettings::Child obstacles[] = {
        {vec3f::make(-1.9f, -0.5f, 0), quatf::identity(), box::create({.half_extents = vec3f::splat(0.5f), .material_id = 37})},
        {vec3f::make(5, 0, 0), quatf::identity(), sphere::create({.radius = 0.1f})}};
    Shape *ground = static_compound::create({.children = obstacles, .num_children = 2});
    add_body(scene, ground, MotionType::STATIC, {});
    const CompoundShapeSettings::Child tips[] = {
        {vec3f::make(-2, 0, 0), quatf::identity(), sphere::create({.radius = 0.1f, .material_id = 42})},
        {vec3f::make(2, 0, 0), quatf::identity(), sphere::create({.radius = 0.1f})}};
    const CompoundShapeSettings::Child arms[] = {
        {vec3f::zero(), quatf::identity(), compound::create({.children = tips, .num_children = 2})},
        {vec3f::zero(), quatf::identity(), sphere::create({.radius = 0.15f})}};
    Shape *arm = compound::create({.children = arms, .num_children = 2});
    Shape *pivot = offset_center_of_mass::create({.shape = arm, .offset = vec3f::make(0.25f, 0, 0)});
    const BodyId id = ccd_scene::blade(scene, pivot, {0, 0.6f, 0});
    step_world(world);
    const auto &events = step_events(world).contacts_added;
    CHECK(ctx, world.ccd.paths.length == 1 && world.ccd.results[0].fallback == 0 && world.ccd.results[0].failed == 0);
    CHECK(ctx, events.length == 1);
    if (events.length) {
        CHECK(ctx, events[0].material_id_a == 37 && events[0].material_id_b == 42);
        CHECK(ctx, (events[0].sub_shape_id_b & 3u) == 0);
        CHECK(ctx, shapes::get_shape_material(ground, events[0].sub_shape_id_a) == 37);
        CHECK(ctx, near3(rigid_body::get_center_of_mass_position(world, id), 0.25f, 0.6f, 0, 1e-5f));
        const Quatf q = rigid_body::get_quaternion(world, id);
        CHECK_NEAR(ctx, 0.6f - 4.5f * quatf::z(q) * quatf::w(q), 0.1f, toi::TOLERANCE);
    }
    release_world_scene(scene);
}

void test_ccd_swept_transformed_scaled_hull(TestCtx &ctx) {
    for (int mesh = 0; mesh < 2; mesh++) {
        WorldScene scene = make_world_scene(ctx);
        World &world = *scene.world;
        Vec3f points[8];
        for (uint32_t i = 0; i < 8; i++) points[i] = vec3f::make((i & 1) ? 1 : -1, (i & 2) ? 1 : -1, (i & 4) ? 1 : -1);
        Shape *shape = convex_hull::create({.positions = points, .num_positions = 8});
        shape = scaled::create({.shape = shape, .scale = vec3f::make(-2, 0.025f, 0.025f)});
        shape = transformed::create({.shape = shape, .position = vec3f::make(1, 0, 0)});
        if (mesh) {
            const float vertices[] = {-5, 0, -5, -5, 0, 5, 5, 0, 0};
            const uint32_t indices[] = {0, 1, 2};
            add_body(scene, triangle_mesh::create({.positions = vertices, .num_positions = 3, .indices = indices, .num_indices = 3}),
                     MotionType::STATIC, {});
        } else {
            add_body(scene, box::create({.half_extents = vec3f::make(4, 1, 4)}), MotionType::STATIC, {0, -1, 0});
        }
        const BodyId id = ccd_scene::blade(scene, shape, {-1, 0.6f, 0});
        step_world(world);
        CHECK(ctx, world.ccd.paths.length == 1 && world.ccd.results[0].tests == 1 && world.ccd.results[0].failed == 0);
        CHECK(ctx, step_events(world).contacts_added.length == 1);
        const Quatf q = rigid_body::get_quaternion(world, id);
        CHECK_NEAR(ctx, 0.6f + vec3f::y(vec3f::transform_quat(vec3f::make(-2, -0.025f, 0), q)), 0.005f, toi::TOLERANCE);
        release_world_scene(scene);
    }
}

void test_ccd_swept_rejected_nearer_and_equal_time_order(TestCtx &ctx) {
    for (int reverse = 0; reverse < 2; reverse++) {
        WorldScene scene = make_world_scene(ctx, gravity_off);
        World &world = *scene.world;
        const BodyId near = add_thin_wall(scene);
        const BodyId first = add_thin_wall(scene);
        const BodyId second = add_thin_wall(scene);
        rigid_body::set_position(world, near, vec3f::make(-1, 0, 0), false);
        if (reverse) {
            auto *a = bodies::get(world.bodies, first);
            auto *b = bodies::get(world.bodies, second);
            broadphase::remove_body(world.broadphase, a);
            broadphase::remove_body(world.broadphase, b);
            broadphase::add_body(world.broadphase, world.bodies, b, world.settings.layers);
            broadphase::add_body(world.broadphase, world.bodies, a, world.settings.layers);
        }
        auto &log = step_events(world);
        log.user = (void *)&near;
        log.reject_contact = [](EventLog &log, const ContactEvent &event) {
            return event.body_id_a == *static_cast<const BodyId *>(log.user);
        };
        const BodyId id = ccd_scene::blade(scene, sphere::create({.radius = 0.2f}), {-2, 0, 0});
        rigid_body::set_linear_velocity(world, id, vec3f::make(300, 0, 0));
        step_world(world);
        CHECK(ctx, log.contacts_added.length == 1 && log.contacts_added[0].body_id_a == first);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, id)), -0.3f, toi::TOLERANCE);
        release_world_scene(scene);
    }
}

void test_ccd_swept_incoming_hit_clips_reused_slot_before_its_wall(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, gravity_off);
    World &world = *scene.world;
    const BodyId removed = add_bullet(scene);
    const BodyId rear = ccd_scene::blade(scene, sphere::create({.radius = 0.2f}), {-2, 0, 0});
    CHECK(ctx, rigid_body::remove(world, removed));
    const BodyId front = ccd_scene::blade(scene, sphere::create({.radius = 0.2f}), {-1.5f, 0, 0});
    CHECK(ctx, body_id::index(front) < body_id::index(rear) && rear < front);
    rigid_body::set_linear_velocity(world, rear, vec3f::make(300, 0, 0));
    rigid_body::set_linear_velocity(world, front, vec3f::make(120, 0, 0));
    add_thin_wall(scene);
    step_world(world);
    const auto &a = ccd_body_of(scene, *bodies::get(world.bodies, rear));
    const auto &b = ccd_body_of(scene, *bodies::get(world.bodies, front));
    CHECK(ctx, step_events(world).contacts_added.length == 2);
    CHECK(ctx, a.hit_body_index == body_id::index(front) && b.hit_body_index == ~0u && b.fraction_plus_slop == a.fraction);
    CHECK(ctx, b.fraction > a.fraction);
    CHECK_NEAR(ctx, quatf::z(rigid_body::get_quaternion(world, front)), 0.00825f, 0.0002f);
    release_world_scene(scene);
}

void test_ccd_swept_equal_translation_and_locked_pivot(TestCtx &ctx) {
    for (int locked = 0; locked < 2; locked++) {
        WorldScene scene = make_world_scene(ctx, gravity_off);
        World &world = *scene.world;
        auto settings = body_settings(ccd_scene::rod(), scene.moving, MotionType::DYNAMIC, {0, 0.6f, 0});
        settings.motion_quality = MotionQuality::LINEAR_ANGULAR_CAST;
        if (locked) settings.allowed_degrees_of_freedom = dof::ROTATION_Z;
        const BodyId id = rigid_body::create(world, settings);
        rigid_body::set_angular_velocity(world, id, vec3f::make(0, 0, 30));
        settings = body_settings(sphere::create({.radius = 0.1f}), scene.moving, MotionType::DYNAMIC, {-1.8f, 0, 0});
        settings.motion_quality = MotionQuality::LINEAR_ANGULAR_CAST;
        const BodyId target = rigid_body::create(world, settings);
        if (!locked) {
            rigid_body::set_linear_velocity(world, id, vec3f::make(5, 0, 0));
            rigid_body::set_linear_velocity(world, target, vec3f::make(5, 0, 0));
        }
        step_world(world);
        CHECK(ctx, step_events(world).contacts_added.length == 1 && world.ccd.results[0].failed == 0);
        CHECK(ctx, vec3f::y(rigid_body::get_linear_velocity(world, target)) < 0);
        CHECK(ctx, vec3f::y(rigid_body::get_position(world, id)) == 0.6f);
        if (locked) CHECK(ctx, vec3f::exact_equals(rigid_body::get_linear_velocity(world, id), vec3f::zero()));
        release_world_scene(scene);
    }
}

void test_ccd_swept_admission_uses_both_motion_estimates(TestCtx &ctx) {
    BodySim sim = {};
    sim.quaternion = quatf::set_axis_angle(vec3f::axis_z(), 0.5f * scalar::PI);
    sim.max_extent = vec3f::make(20, 0.25f, 0.25f);
    BodyState state = body_state::at_rest();
    const auto fast = [&]() { return linear_angular_cast::fast_body(sim, state, state.position, 0.125f, 0.25f, 0.03f); };
    state.position = vec3f::make(0.125f, 0, 0);
    CHECK(ctx, !fast());
    state.position = vec3f::make(0.126f, 0, 0);
    CHECK(ctx, fast());
    state.position = vec3f::zero();
    state.linear_velocity = vec3f::make(1.01f, 0, 0);
    CHECK(ctx, fast());
    state.linear_velocity = vec3f::zero();
    state.angular_velocity = vec3f::axis_y();
    CHECK(ctx, !fast());
    state.angular_velocity = vec3f::axis_x();
    CHECK(ctx, fast());
    state.angular_velocity = vec3f::zero();
    state.rotation = quatf::set_axis_angle(vec3f::axis_x(), 0.01f);
    CHECK(ctx, fast());
}

void test_ccd_swept_slow_body_advances_without_a_cast(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, gravity_off);
    World &world = *scene.world;
    const BodyId id = ccd_scene::blade(scene, sphere::create({.radius = 1}), {}, MotionQuality::LINEAR_ANGULAR_CAST, quatf::identity(), {});
    rigid_body::set_linear_velocity(world, id, vec3f::make(6, 0, 0));
    step_world(world);
    CHECK(ctx, world.ccd.ccd_bodies.length == 0 && world.ccd.paths.length == 0);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, id)), 0.1f, 1e-6f);
    release_world_scene(scene);
}
