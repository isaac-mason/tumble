#include "tumble/math/quatf.h"
#include "physics/event_log.h"
#include "tumble/physics/character/kcc.h"
#include "tumble/physics/constraints/distance_constraint.h"
#include "tumble/physics/query.h"
#include "tumble/physics/shapes/triangle_mesh.h"
#include "tumble/util/alloc.h"
#include "tumble/util/ref.h"
#include "world_test_scene.h"

namespace {

constexpr uint32_t WARM_UP_STEPS = 480;
constexpr uint32_t MEASURED_STEPS = 120;

void no_sleeping(WorldSettings &settings) { settings.sleeping.allow_sleeping = false; }

struct Grid {
    static constexpr uint32_t MAX_CELLS = 16;
    float positions[(MAX_CELLS + 1) * (MAX_CELLS + 1) * 3];
    uint32_t indices[MAX_CELLS * MAX_CELLS * 6];
    uint32_t num_positions;
    uint32_t num_indices;
};

Shape *make_grid_mesh(Grid &grid, uint32_t cells, float size) {
    const float half = (float)cells * size * 0.5f;
    uint32_t p = 0;
    for (uint32_t z = 0; z <= cells; z++) {
        for (uint32_t x = 0; x <= cells; x++) {
            grid.positions[p++] = -half + (float)x * size;
            grid.positions[p++] = 0.0f;
            grid.positions[p++] = -half + (float)z * size;
        }
    }
    uint32_t n = 0;
    for (uint32_t z = 0; z < cells; z++) {
        for (uint32_t x = 0; x < cells; x++) {
            const uint32_t i = z * (cells + 1) + x;
            const uint32_t quad[6] = {i, i + cells + 1, i + 1, i + 1, i + cells + 1, i + cells + 2};
            for (uint32_t k = 0; k < 6; k++) grid.indices[n++] = quad[k];
        }
    }
    grid.num_positions = (cells + 1) * (cells + 1);
    grid.num_indices = n;
    TriangleMeshShapeSettings settings;
    settings.positions = grid.positions;
    settings.num_positions = grid.num_positions;
    settings.indices = grid.indices;
    settings.num_indices = grid.num_indices;
    return triangle_mesh::create(settings);
}

BodyId add_floor(WorldScene &scene) {
    return add_body(scene, box::create({.half_extents = vec3f::make(20.0f, 0.5f, 20.0f)}), MotionType::STATIC, {0.0f, -0.5f, 0.0f});
}

void add_box_pile(WorldScene &scene) {
    for (uint32_t y = 0; y < 4; y++) {
        for (uint32_t z = 0; z < 4; z++) {
            for (uint32_t x = 0; x < 4; x++) {
                add_body(scene, box::create({.half_extents = vec3f::splat(0.5f)}), MotionType::DYNAMIC,
                         {(float)x * 1.01f - 1.5f, 0.5f + (float)y * 1.01f, (float)z * 1.01f - 1.5f});
            }
        }
    }
}

size_t allocations_over_steps(World &world, uint32_t steps) {
    const size_t before = util::allocation_count();
    for (uint32_t i = 0; i < steps; i++) step_world(world);
    return util::allocation_count() - before;
}

bool reject_every_third(EventLog &, const ContactEvent &contact) { return contact.contact_index % 3 == 0; }

void conveyor_every_other(EventLog &, const ContactEvent &contact, ContactSettings &settings) {
    if (contact.contact_index % 2 == 0) settings.relative_linear_surface_velocity = vec3f::make(-1.0f, 0.0f, 0.0f);
}

void step_changing_contacts(World &world) {
    EventLog &log = step_events(world);
    log.reject_contact = reject_every_third;
    log.change_contact = conveyor_every_other;
    step_world(world);
}

}  // namespace

void test_allocations_box_pile_steps_without_allocating(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    add_floor(scene);
    add_box_pile(scene);
    allocations_over_steps(*scene.world, WARM_UP_STEPS);
    CHECK(ctx, allocations_over_steps(*scene.world, MEASURED_STEPS) == 0);
    release_world_scene(scene);
}

void test_allocations_constraint_chain_steps_without_allocating(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    scene.world->settings.gravity_enabled = false;
    BodyId floor = add_floor(scene);
    BodyId previous = add_body(scene, box::create({.half_extents = vec3f::splat(0.1f)}), MotionType::STATIC, {-8.0f, 9.0f, 0.0f});
    for (uint32_t i = 0; i < 24; i++) {
        BodyId link = add_body(scene, box::create({.half_extents = vec3f::splat(0.1f)}), MotionType::DYNAMIC, {-8.0f, 9.0f - (float)(i + 1) * 0.3f, 0.0f});
        DistanceConstraintSettings settings;
        settings.force_threshold = 0.0f;
        distance_constraint::create(*scene.world, previous, link, settings);
        previous = link;
    }
    add_box_pile(scene);
    // Move the floor out of reach and back. Gravity is off so the same awake bodies
    // supply the same workload on every cycle, including removal and re-creation of contacts.
    World &world = *scene.world;
    const auto step_floor = [&](float height) {
        rigid_body::set_position(world, floor, vec3f::make(0, height, 0), false);
        step_world(world);
        CHECK(ctx, world.events.joints.length == 24);
        return world.pairs.colliding_pairs.length;
    };
    const uint32_t separated_pairs = step_floor(-1.5f);
    const uint32_t touching_pairs = step_floor(-0.5f);
    CHECK(ctx, touching_pairs == separated_pairs + 16); // bottom layer of the 4-by-4 pile
    // Exercise removal once before measuring, so its event storage is warm too.
    CHECK(ctx, step_floor(-1.5f) == separated_pairs);
    CHECK(ctx, step_floor(-0.5f) == touching_pairs);

    const size_t before = util::allocation_count();
    for (uint32_t cycle = 0; cycle < MEASURED_STEPS / 2; ++cycle) {
        CHECK(ctx, step_floor(-1.5f) == separated_pairs);
        CHECK(ctx, step_events(world).contacts_removed.length == 16);
        CHECK(ctx, step_floor(-0.5f) == touching_pairs);
        CHECK(ctx, step_events(world).contacts_added.length == 16);
    }
    CHECK(ctx, util::allocation_count() == before);
    release_world_scene(scene);
}

void test_allocations_edge_removal_on_a_mesh_steps_without_allocating(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    static Grid grid;
    add_body(scene, make_grid_mesh(grid, 16, 1.0f), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    for (uint32_t i = 0; i < 8; i++) {
        const Float3 position = {(float)i * 1.5f - 5.0f, 0.6f, (float)(i % 3) - 1.0f};
        Shape *shape = i % 2 == 0 ? box::create({.half_extents = vec3f::splat(0.5f)}) : sphere::create({.radius = 0.5f});
        RigidBodySettings settings = body_settings(shape, scene.moving, MotionType::DYNAMIC, position);
        BodyId body = rigid_body::create(*scene.world, settings);
        rigid_body::set_linear_velocity(*scene.world, body, vec3f::make(i % 2 == 0 ? 2.0f : -2.0f, 0.0f, 1.0f));
    }
    allocations_over_steps(*scene.world, WARM_UP_STEPS);
    CHECK(ctx, allocations_over_steps(*scene.world, MEASURED_STEPS) == 0);
    release_world_scene(scene);
}

void test_allocations_rejected_and_changed_contacts_step_without_allocating(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    add_floor(scene);
    add_box_pile(scene);
    for (uint32_t i = 0; i < WARM_UP_STEPS; i++) step_changing_contacts(*scene.world);
    const size_t before = util::allocation_count();
    for (uint32_t i = 0; i < MEASURED_STEPS; i++) step_changing_contacts(*scene.world);
    CHECK(ctx, util::allocation_count() - before == 0);
    release_world_scene(scene);
}

void test_allocations_islands_coming_and_going_step_without_allocating(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    add_floor(scene);
    BodyId boxes[12];
    for (uint32_t i = 0; i < 12; i++) {
        boxes[i] = add_body(scene, box::create({.half_extents = vec3f::splat(0.5f)}), MotionType::DYNAMIC, {(float)i * 2.0f - 11.0f, 0.5f, 0.0f});
    }
    const auto cycle = [&](uint32_t steps) {
        const size_t before = util::allocation_count();
        for (uint32_t i = 0; i < steps; i++) {
            if (i % 8 == 0) {
                for (const BodyId body : boxes) rigid_body::sleep(*scene.world, body);
            } else if (i % 8 == 4) {
                for (const BodyId body : boxes) rigid_body::wake(*scene.world, body);
            }
            step_world(*scene.world);
        }
        return util::allocation_count() - before;
    };
    cycle(WARM_UP_STEPS);
    CHECK(ctx, cycle(MEASURED_STEPS) == 0);
    release_world_scene(scene);
}

void test_allocations_character_on_a_mesh_updates_without_allocating(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    World &world = *scene.world;
    static Grid grid;
    add_body(scene, make_grid_mesh(grid, 16, 1.0f), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    KCCSettings settings;
    settings.shape = capsule::create({.half_height_of_cylinder = 0.5f, .radius = 0.3f});
    settings.shape_offset = vec3f::make(0.0f, 0.8f, 0.0f);
    Ref<KCC> character = kcc::create(settings, vec3f::make(-6.0f, 0.5f, 0.0f), quatf::identity());
    character->enhanced_internal_edge_removal = true;
    Filter filter = filter::create(world.settings.layers);
    const KCCUpdateSettings update_settings;
    const Vec3f gravity = vec3f::make(0.0f, -10.0f, 0.0f);

    const auto walk = [&](uint32_t steps) {
        const size_t before = util::allocation_count();
        for (uint32_t i = 0; i < steps; i++) {
            const float direction = (i / 60) % 2 == 0 ? 3.0f : -3.0f;
            const Vec3f ground = character->ground.state == KCC::GroundState::ON_GROUND ? character->ground.velocity : vec3f::zero();
            character->linear_velocity = vec3f::add(vec3f::scale_and_add(ground, gravity, WORLD_TEST_DELTA_TIME), vec3f::make(direction, 0.0f, 0.0f));
            kcc::update(world, *character, WORLD_TEST_DELTA_TIME, gravity, update_settings, nullptr, filter);
            step_world(world);
        }
        return util::allocation_count() - before;
    };
    walk(WARM_UP_STEPS);
    CHECK(ctx, walk(MEASURED_STEPS) == 0);

    character = nullptr;
    release_world_scene(scene);
}

void test_allocations_queries_run_without_allocating(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    static Grid grid;
    add_body(scene, make_grid_mesh(grid, 16, 1.0f), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    add_floor(scene);
    add_box_pile(scene);
    Filter filter = filter::create(scene.world->settings.layers);
    Ref<Shape> sphere_shape = sphere::create({.radius = 0.7f});
    CastRayCollector ray_collector = cast_ray::create_collector(CollectorKind::ALL);
    CollideShapeCollector collide_collector = collide_shape::create_collector(CollectorKind::ALL);

    const auto run = [&](uint32_t rounds) {
        const size_t before = util::allocation_count();
        for (uint32_t i = 0; i < rounds; i++) {
            const float x = (float)(i % 8) - 4.0f;
            cast_ray::reset(ray_collector);
            query::cast_ray(*scene.world, ray_collector, cast_ray::default_settings(),
                            Rayf{vec3f::make(x, 10.0f, 0.3f), vec3f::make(0.0f, -1.0f, 0.0f), 20.0f}, filter);
            const Transform at = {vec3f::make(x, 0.3f, 0.2f), quatf::identity(), vec3f::splat(1.0f)};
            collide_shape::reset(collide_collector);
            query::collide_shape(*scene.world, collide_collector, collide_shape::default_settings(), sphere_shape.get(), at, filter);
            collide_shape::reset(collide_collector);
            query::collide_shape_with_internal_edge_removal(*scene.world, collide_collector, collide_shape::default_settings(),
                                                            sphere_shape.get(), at, filter);
        }
        return util::allocation_count() - before;
    };
    run(64);
    CHECK(ctx, run(64) == 0);

    sphere_shape = nullptr;
    release_world_scene(scene);
}

static void continuous_allocations(TestCtx &ctx, MotionQuality quality) {
    WorldScene scene = make_world_scene(ctx, no_sleeping);
    add_floor(scene);
    BodyId balls[8];
    for (uint32_t i = 0; i < 8; i++) {
        RigidBodySettings settings =
            body_settings(sphere::create({.radius = 0.2f}), scene.moving, MotionType::DYNAMIC, {(float)i - 4.0f, 6.0f, 0.0f});
        settings.motion_quality = quality;
        balls[i] = rigid_body::create(*scene.world, settings);
    }
    const auto throw_and_step = [&](uint32_t steps) {
        const size_t before = util::allocation_count();
        for (uint32_t i = 0; i < steps; i++) {
            if (i % 30 == 0) {
                for (uint32_t b = 0; b < 8; b++) {
                    rigid_body::set_transform(*scene.world, balls[b], vec3f::make((float)b - 4.0f, 6.0f, 0.0f), quatf::identity(), true);
                    rigid_body::set_linear_velocity(*scene.world, balls[b], vec3f::make(0.0f, -60.0f, 0.0f));
                }
            }
            step_world(*scene.world);
        }
        return util::allocation_count() - before;
    };
    throw_and_step(WARM_UP_STEPS);
    CHECK(ctx, throw_and_step(MEASURED_STEPS) == 0);
    release_world_scene(scene);
}

void test_allocations_continuous_collision_steps_without_allocating(TestCtx &ctx) {
    continuous_allocations(ctx, MotionQuality::LINEAR_CAST);
}

void test_allocations_linear_angular_cast_steps_without_allocating(TestCtx &ctx) {
    continuous_allocations(ctx, MotionQuality::LINEAR_ANGULAR_CAST);
}
