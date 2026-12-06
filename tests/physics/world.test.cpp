#include "tumble/physics/world.h"
#include "physics/event_log.h"

#include "tumble/util/alloc.h"
#include "tumble/util/error.h"
#include "tumble/util/mem.h"
#include "tumble/util/object.h"
#include "world_test_scene.h"
#include "test_math.h"


void test_world_create_copies_settings_and_destroy_frees(TestCtx &ctx) {
    dispatch::init();
    const size_t bytes_before = util::allocated_bytes();
    const size_t blocks_before = util::allocated_blocks();

    uint32_t moving, not_moving;
    WorldSettings settings = make_world_test_settings(moving, not_moving);
    settings.solver.relax_passes = 7;
    World *world = world::create(settings);
    CHECK(ctx, world != nullptr);

    // the defaults, the tuned value, and the layers, copied: the settings were released before any of this
    CHECK(ctx, world->settings.solver.relax_passes == 7);
    CHECK(ctx, world->settings.solver.push_passes == 1);
    CHECK(ctx, vec3f::y(world->settings.gravity) == -9.81f && world->settings.gravity_enabled);
    CHECK(ctx, world->settings.narrowphase.speculative_contact_distance == 0.02f);
    CHECK(ctx, world->settings.narrowphase.internal_edge_removal_vertex_tolerance_sq == 1e-8f);
    CHECK(ctx, world->settings.layers.object_layers == 2);
    CHECK(ctx, layers::object_layer_collides_with_object_layer(world->settings.layers, moving, not_moving));
    CHECK(ctx, !layers::object_layer_collides_with_object_layer(world->settings.layers, not_moving, not_moving));
    CHECK(ctx, world->broadphase.trees.length == 4);
    CHECK(ctx, world->previous_time_step == 0.0f && world->delta_time == 0.0f);

    // bodies, contacts, constraints and events in use, then every part freed
    Ref<Shape> floor_shape = box::create({.half_extents = vec3f::make(5.0f, 0.5f, 5.0f)});
    Ref<Shape> box_shape = box::create({.half_extents = vec3f::splat(0.5f)});
    rigid_body::create(*world, body_settings(floor_shape, not_moving, MotionType::STATIC, {0.0f, -0.5f, 0.0f}));
    rigid_body::create(*world, body_settings(box_shape, moving, MotionType::DYNAMIC, {0.0f, 0.5f, 0.0f}));
    for (uint32_t i = 0; i < 5; i++) step_world(*world);
    CHECK(ctx, world->contacts.contacts.length > 0);
    world::destroy(world);
    floor_shape = nullptr;
    box_shape = nullptr;
    settings = {};

    CHECK(ctx, util::allocated_blocks() == blocks_before);
    CHECK(ctx, util::allocated_bytes() == bytes_before);
}


void test_world_stale_contacts_removed_when_bodies_move_apart(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    World &world = *scene.world;
    Shape *shape = sphere::create({.radius = 1.0f});
    BodyId body_a = add_body(scene, shape, MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    BodyId body_b = add_body(scene, shape, MotionType::DYNAMIC, {0.5f, 0.0f, 0.0f});

    step_world(world);
    CHECK(ctx, step_events(world).contacts_added.length > 0);
    if (step_events(world).contacts_added.length > 0) {
        CHECK(ctx, step_events(world).contacts_added[0].body_id_a == body_a);
        CHECK(ctx, step_events(world).contacts_added[0].body_id_b == body_b);
    }
    CHECK(ctx, body_contact_count(world, body_a) > 0 && body_contact_count(world, body_b) > 0);

    // still touching: persisted
    step_world(world);
    CHECK(ctx, step_events(world).contacts_added.length == 0);
    CHECK(ctx, step_events(world).contacts_persisted.length > 0);
    if (step_events(world).contacts_persisted.length > 0) {
        CHECK(ctx, step_events(world).contacts_persisted[0].body_id_a == body_a);
        CHECK(ctx, step_events(world).contacts_persisted[0].body_id_b == body_b);
    }

    // far apart, beyond the broadphase: removed
    rigid_body::set_transform(world, body_a, vec3f::make(0.0f, 0.0f, 0.0f), quatf::identity(), false);
    rigid_body::set_transform(world, body_b, vec3f::make(100.0f, 0.0f, 0.0f), quatf::identity(), false);
    step_world(world);
    CHECK(ctx, step_events(world).contacts_removed.length > 0);
    if (step_events(world).contacts_removed.length > 0) {
        CHECK(ctx, step_events(world).contacts_removed[0].body_id_a == body_a);
        CHECK(ctx, step_events(world).contacts_removed[0].body_id_b == body_b);
    }
    CHECK(ctx, body_contact_count(world, body_a) == 0 && body_contact_count(world, body_b) == 0);
    release_world_scene(scene);
}

void test_world_stale_contacts_removed_when_shapes_stop_colliding(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    World &world = *scene.world;
    BodyId body_a = add_body(scene, sphere::create({.radius = 0.5f}), MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    add_body(scene, sphere::create({.radius = 0.5f}), MotionType::STATIC, {0.5f, 0.0f, 0.0f});

    step_world(world);
    CHECK(ctx, body_contact_count(world, body_a) > 0);

    // in broadphase reach, no longer colliding
    rigid_body::set_transform(world, body_a, vec3f::make(5.0f, 0.0f, 0.0f), quatf::identity(), false);
    step_world(world);
    CHECK(ctx, step_events(world).contacts_removed.length > 0);
    CHECK(ctx, body_contact_count(world, body_a) == 0);
    release_world_scene(scene);
}

void test_world_contacts_removed_the_step_after_body_removal(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    World &world = *scene.world;
    Shape *shape = sphere::create({.radius = 0.5f});
    BodyId body_a = add_body(scene, shape, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId body_b = add_body(scene, shape, MotionType::DYNAMIC, {0.5f, 0.0f, 0.0f});

    step_world(world);
    CHECK(ctx, body_contact_count(world, body_a) > 0);
    CHECK(ctx, step_events(world).contacts_removed.length == 0);

    // the removal queues the report; the buffers the caller reads after this step are untouched
    const BodyId body_b_id = body_b;
    CHECK(ctx, rigid_body::remove(world, body_b));
    CHECK(ctx, step_events(world).contacts_removed.length == 0);
    CHECK(ctx, body_contact_count(world, body_a) == 0);

    // the next step reports it, with the dead body's id
    step_world(world);
    CHECK(ctx, step_events(world).contacts_removed.length == 1);
    if (step_events(world).contacts_removed.length == 1) {
        CHECK(ctx, step_events(world).contacts_removed[0].body_id_a == body_a);
        CHECK(ctx, step_events(world).contacts_removed[0].body_id_b == body_b_id);
    }

    // exactly once
    step_world(world);
    CHECK(ctx, step_events(world).contacts_removed.length == 0);
    release_world_scene(scene);
}

void test_world_one_settings_makes_two_worlds(TestCtx &ctx) {
    dispatch::init();
    uint32_t moving, not_moving;
    WorldSettings settings = make_world_test_settings(moving, not_moving);
    World *first = world::create(settings);
    world_settings::disable_collision(settings, moving, not_moving);
    World *second = world::create(settings);

    // each world kept the layers as they were when it was made
    CHECK(ctx, layers::object_layer_collides_with_object_layer(first->settings.layers, moving, not_moving));
    CHECK(ctx, !layers::object_layer_collides_with_object_layer(second->settings.layers, moving, not_moving));
    CHECK(ctx, first->settings.layers.object_layer_pairs.data != second->settings.layers.object_layer_pairs.data);
    world::destroy(first);
    world::destroy(second);
}

/** the combined friction of the first contact the box makes with the floor, the floor's shape naming material 0 */
static float first_contact_friction(TestCtx &ctx, const WorldMaterial *materials, uint32_t count) {
    WorldScene scene = make_world_scene(ctx);
    world::set_materials(*scene.world, materials, count);
    Ref<Shape> floor_shape = box::create({.half_extents = vec3f::make(10.0f, 0.5f, 10.0f), .material_id = 0});
    RigidBodySettings floor = body_settings(floor_shape, scene.not_moving, MotionType::STATIC, {0.0f, -0.5f, 0.0f});
    floor.friction = 0.2f;
    rigid_body::create(*scene.world, floor);
    Ref<Shape> box_shape = box::create({.half_extents = vec3f::splat(0.5f)});
    RigidBodySettings box = body_settings(box_shape, scene.moving, MotionType::DYNAMIC, {0.0f, 0.5f, 0.0f});
    box.friction = 0.25f;
    rigid_body::create(*scene.world, box);
    step_world(*scene.world);
    const float friction = step_events(*scene.world).settings_added.length > 0 ? step_events(*scene.world).settings_added[0].combined_friction : -1.0f;
    release_world_scene(scene);
    box_shape = nullptr;
    floor_shape = nullptr;
    return friction;
}

void test_world_materials_stand_in_for_the_body_on_their_side(TestCtx &ctx) {
    // geometric means: the box's 0.25 against the material's 0.81, then against the floor body's own 0.2 with no table
    const WorldMaterial rough = {0.81f, 0.0f};
    CHECK_NEAR(ctx, first_contact_friction(ctx, &rough, 1), 0.45f, 1e-6f);
    CHECK_NEAR(ctx, first_contact_friction(ctx, nullptr, 0), scalar::sqrt(0.25f * 0.2f), 1e-6f);
}

void test_world_step_profile(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_body(scene, sphere::create({.radius = 0.5f}), MotionType::DYNAMIC, {0, 0, 0});
    auto clock = []() -> uint64_t {
        static uint64_t ticks = 0;
        return ++ticks;
    };
    const bool modes[] = {false, true, false};
    for (bool enabled : modes) {
        scene.world->settings.clock_ns = enabled ? +clock : nullptr;
        step_world(*scene.world);
        const StepProfile &p = world::get_profile(*scene.world);
        const uint64_t sum = p.begin + p.pair_discovery + p.add_found_pairs + p.pair_sweep + p.collide + p.contact_states_islands +
                             p.solve_prepare + p.solve_substeps + p.restitution_store + p.finish_positions + p.ccd_find +
                             p.ccd_sort_resolve + p.ccd_finish + p.sleep_islands;
        CHECK(ctx, sum <= p.total);
        CHECK(ctx, sum == (enabled ? 14u : 0u));
        CHECK(ctx, (p.total > 0) == enabled);
    }
    release_world_scene(scene);
}
