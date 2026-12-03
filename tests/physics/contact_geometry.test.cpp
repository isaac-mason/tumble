#include "physics/world_test_scene.h"
#include "tumble/physics/shapes/triangle_mesh.h"

static void check_translated_contact(TestCtx &ctx, bool mesh_ground, float height) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) {
        settings.gravity_enabled = false;
        settings.solver.warm_starting = false;
        settings.solver.velocity_iterations = 0;
        settings.solver.position_iterations = 0;
    });
    float vertices[] = {-2, 0, -2, -2, 0, 2, 2, 0, 2, 2, 0, -2};
    uint32_t indices[] = {0, 1, 2, 0, 2, 3};
    if (mesh_ground) {
        add_body(scene, triangle_mesh::create({.positions = vertices, .num_positions = 4, .indices = indices, .num_indices = 6}),
                 MotionType::STATIC, {0, height, 0});
        add_body(scene, box::create({.half_extents = vec3f::make(0.25f, 0.2578125f, 0.25f)}), MotionType::DYNAMIC, {0, height + 0.25f, 0});
    } else {
        add_body(scene, box::create({.half_extents = vec3f::make(2, 0.5f, 2)}), MotionType::STATIC, {0, height - 0.5f, 0});
        add_body(scene, sphere::create({.radius = 0.2578125f}), MotionType::DYNAMIC, {0, height + 0.25f, 0});
    }
    for (int frame = 0; frame < 2; ++frame) {
        World &world = *scene.world;
        step_world(world);
        CHECK(ctx, world.contact_constraints.contact_indices.length == 1);
        if (world.contact_constraints.contact_indices.length == 0) break;
        const auto &row = contact_constraints::constraint_at(world.contact_constraints, world.contacts, 0);
        CHECK(ctx, row.num_contact_points > 0);
        for (uint32_t i = 0; i < row.num_contact_points; ++i) {
            CHECK_NEAR(ctx, row.contact_points[i].anchor_b.y, -0.2578125f, 1e-6f);
            CHECK_NEAR(ctx, row.contact_points[i].separation, -0.0078125f, 1e-6f);
        }
    }
    release_world_scene(scene);
}

void test_contact_geometry_local_and_translated(TestCtx &ctx) {
    check_translated_contact(ctx, false, 0);
    check_translated_contact(ctx, false, 262144);
    check_translated_contact(ctx, true, 0);
    check_translated_contact(ctx, true, 262144);
}

// Follow retained witnesses back to their source triangle when two materials share a shallow seam.
void test_contact_geometry_reduced_seam_keeps_source_surfaces(TestCtx &ctx) {
    for (int order = 0; order < 2; ++order) {
        WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) {
            settings.gravity_enabled = false;
            settings.solver.velocity_iterations = settings.solver.position_iterations = 0;
            settings.solver.warm_starting = false;
        });
        float vertices[] = {-1,0,-1, -1,0,1, 0,0,1, 0,0,-1, 1,0.03125f,1, 1,0.03125f,-1};
        uint32_t indices[] = {0,1,2, 0,2,3, 3,2,4, 3,4,5};
        int32_t materials[] = {1,1,2,2};
        Shape *mesh = triangle_mesh::create({.positions = vertices, .num_positions = 6, .indices = indices,
                                             .num_indices = 12, .material_ids = materials});
        Shape *box_shape = box::create({.half_extents = vec3f::make(.25f,.2578125f,.25f)});
        const float altitude = 262144;
        if (order) add_body(scene, box_shape, MotionType::DYNAMIC, {0,altitude+.25f,0});
        add_body(scene, mesh, MotionType::STATIC, {0,altitude,0});
        if (!order) add_body(scene, box_shape, MotionType::DYNAMIC, {0,altitude+.25f,0});
        World &world = *scene.world;
        step_world(world);
        CHECK(ctx, world.contact_constraints.contact_indices.length == 1);
        const auto &added = step_events(world).contacts_added;
        CHECK(ctx, added.length == 1);
        const float initial_depth = added.length ? added[0].penetration : 0;
        bool flat = false, tilted = false;
        for (uint32_t j = 0; j < world.contact_constraints.contact_indices.length; ++j) {
            const auto &contact = contact_constraints::manifold_at(world.contact_constraints, world.contacts, j);
            for (uint32_t i = 0; i < contact.constraint.num_contact_points; ++i) {
                const auto &point = contact.constraint.contact_points[i];
                const auto &source = contact.sources[i];
                CHECK(ctx, source.primitive != UINT32_MAX);
                int material = shapes::get_shape_material(mesh, order ? source.leaf_b : source.leaf_a);
                const Float3 &terrain = order ? point.anchor_b : point.anchor_a;
                const Float3 &box_point = order ? point.anchor_a : point.anchor_b;
                flat |= material == 1;
                tilted |= material == 2;
                CHECK_NEAR(ctx, terrain.y, material == 1 ? 0 : .03125f * terrain.x, 1e-5f);
                CHECK_NEAR(ctx, box_point.y, -.2578125f, 1e-5f);
            }
        }
        CHECK(ctx, flat && tilted);
        step_world(world);
        const auto &persisted = step_events(world).contacts_persisted;
        CHECK(ctx, persisted.length == 1);
        if (persisted.length) CHECK_NEAR(ctx, persisted[0].penetration, initial_depth, 1e-7f);
        release_world_scene(scene);
    }
}

#include "physics/contact_test_scene.h"

void test_contact_geometry_claims_each_old_impulse_once(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId a = add_contact_body(scene, box::create({.half_extents = vec3f::splat(1)}), MotionType::STATIC, {0,-1,0});
    const BodyId b = add_contact_body(scene, box::create({.half_extents = vec3f::splat(.004f)}), MotionType::DYNAMIC, {0,.004f,0});
    Float3 points[] = {{-.004f,0,0}, {.004f,0,0}};
    ContactManifold m = touching_manifold(points, 2, {0,1,0});
    for (int keyed = 0; keyed < 2; ++keyed) {
        m.relative_contact_points_on_a[0] = m.relative_contact_points_on_b[0] = vec3f::load(points[0]);
        m.relative_contact_points_on_a[1] = m.relative_contact_points_on_b[1] = vec3f::load(points[1]);
        if (keyed) {
            m.sources[0] = {1,2,0,0};
            m.sources[1] = {1,2,1,0};
        }
        begin_contact_step(scene);
        CHECK(ctx, add_contact(scene,a,b,m));
        auto &c = contact_constraints::constraint_at(scene.world->contact_constraints,scene.world->contacts,0);
        c.contact_points[0].normal_lambda = 3;
        c.contact_points[1].normal_lambda = 1;
        {
            const ContactPointSource first = m.sources[0];
            m.sources[0] = m.sources[1];
            m.sources[1] = first;
            m.relative_contact_points_on_a[0] = m.relative_contact_points_on_b[0] = vec3f::load(points[1]);
            m.relative_contact_points_on_a[1] = m.relative_contact_points_on_b[1] = vec3f::load(points[0]);
        }
        begin_contact_step(scene);
        CHECK(ctx, add_contact(scene,a,b,m));
        CHECK(ctx, c.contact_points[0].normal_lambda == 1);
        CHECK(ctx, c.contact_points[1].normal_lambda == 3);
        if (!keyed) {
            m.sources[0].leaf_a = 42;
            m.sources[1].leaf_a = 43;
            begin_contact_step(scene);
            CHECK(ctx, add_contact(scene,a,b,m));
            CHECK(ctx, c.contact_points[0].normal_lambda == 0 && c.contact_points[1].normal_lambda == 0);
        }
    }
    release_contact_scene(scene);
}

void test_contact_cached_rotation_keeps_witnesses_on_surfaces(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    World &world = *scene.world;
    world.settings.gravity_enabled = false;
    world.settings.solver.velocity_iterations = world.settings.solver.position_iterations = 0;
    add_body(scene, box::create({.half_extents = vec3f::make(2,.5f,2)}), MotionType::STATIC, {0,-.5f,0});
    const BodyId box_body = add_body(scene, box::create({.half_extents = vec3f::make(.25f,.2578125f,.25f)}), MotionType::DYNAMIC, {0,.25f,0});
    step_world(world);
    const Quatf rotation = quatf::set_axis_angle(vec3f::make(0,0,1), .025f);
    rigid_body::set_quaternion(world, box_body, rotation, false);
    step_world(world);
    const auto &contacts = step_events(world).contacts_persisted;
    CHECK(ctx, contacts.length == 1);
    if (contacts.length) {
        for (uint32_t i = 0; i < contacts[0].num_points; ++i) {
            CHECK_NEAR(ctx, vec3f::y(contacts[0].points_a[i]), 0, 1e-6f);
            const Vec3f local = vec3f::transform_quat(vec3f::subtract(contacts[0].points_b[i], rigid_body::get_position(*scene.world, box_body)), quatf::conjugate(rotation));
            CHECK_NEAR(ctx, vec3f::y(local), -.2578125f, 1e-6f);
        }
    }
    release_world_scene(scene);
}

static void configure_warm_start_probe(WorldSettings &settings) {
    settings.gravity_enabled = false;
    settings.narrowphase.use_body_pair_contact_cache = false;
    settings.solver.substeps = 1;
    settings.solver.velocity_iterations = 0;
    settings.solver.position_iterations = 0;
}

static void check_sliding_box_impulse(TestCtx &ctx, float slide, float limit, bool inherits) {
    WorldScene scene = make_world_scene(ctx, configure_warm_start_probe);
    World &world = *scene.world;
    world.settings.contacts.contact_point_preserve_lambda_max_dist_sq = limit * limit;
    add_body(scene, box::create({.half_extents = vec3f::make(2, .5f, 2)}), MotionType::STATIC, {0, -.5f, 0});
    const BodyId body = add_body(scene, box::create({.half_extents = vec3f::splat(.25f)}), MotionType::DYNAMIC, {0, .25f, 0});
    step_world(world);
    auto &rows = world.contact_constraints.contact_indices;
    CHECK(ctx, rows.length == 1);
    if (rows.length == 1) {
        auto &old = first_manifold(world, rows[0]);
        CHECK(ctx, old.constraint.num_contact_points == 4);
        for (uint32_t i = 0; i < old.constraint.num_contact_points; ++i) old.constraint.contact_points[i].normal_lambda = 1;
        rigid_body::set_position(world, body, vec3f::make(slide, .25f, 0), false);
        step_world(world);
        CHECK(ctx, rows.length == 1);
        if (rows.length == 1) {
            const auto &fresh = first_manifold(world, rows[0]).constraint;
            CHECK(ctx, fresh.num_contact_points == 4);
            for (uint32_t i = 0; i < fresh.num_contact_points; ++i)
                CHECK(ctx, fresh.contact_points[i].normal_lambda == (inherits ? 1.0f : 0.0f));
        }
    }
    release_world_scene(scene);
}

void test_contact_geometry_keyed_slide_obeys_distance_setting(TestCtx &ctx) {
    check_sliding_box_impulse(ctx, 0, .01f, true);
    check_sliding_box_impulse(ctx, .005f, .01f, true);
    check_sliding_box_impulse(ctx, .005f, .002f, false);
    check_sliding_box_impulse(ctx, .056f, .01f, false);
}

void test_contact_geometry_slide_across_material_seam(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, configure_warm_start_probe);
    World &world = *scene.world;
    world.settings.contacts.contact_point_preserve_lambda_max_dist_sq = .002f * .002f;
    float vertices[] = {-1,0,-1, -1,0,1, 0,0,1, 0,0,-1, 1,0,1, 1,0,-1};
    uint32_t indices[] = {0,1,2, 0,2,3, 3,2,4, 3,4,5};
    int32_t materials[] = {1,1,2,2};
    Shape *mesh = triangle_mesh::create({.positions = vertices, .num_positions = 6, .indices = indices,
                                         .num_indices = 12, .material_ids = materials});
    add_body(scene, mesh, MotionType::STATIC, {0,0,0});
    const BodyId body = add_body(scene, box::create({.half_extents = vec3f::splat(.25f)}), MotionType::DYNAMIC, {-.2505f,.249f,0});
    step_world(world);
    auto &rows = world.contact_constraints.contact_indices;
    CHECK(ctx, rows.length == 1);
    if (rows.length == 1) {
        auto &old = first_manifold(world, rows[0]);
        for (uint32_t i = 0; i < old.constraint.num_contact_points; ++i) {
            CHECK(ctx, shapes::get_shape_material(mesh, old.sources[i].leaf_a) == 1);
            old.constraint.contact_points[i].normal_lambda = 1;
        }
    }
    rigid_body::set_position(world, body, vec3f::make(-.2495f,.249f,0), false);
    step_world(world);
    CHECK(ctx, rows.length == 1);
    bool kept = false, crossed = false;
    if (rows.length == 1) {
        const auto &fresh = first_manifold(world, rows[0]);
        for (uint32_t i = 0; i < fresh.constraint.num_contact_points; ++i) {
            const auto &point = fresh.constraint.contact_points[i];
            if (shapes::get_shape_material(mesh, fresh.sources[i].leaf_a) == 2) {
                crossed = true;
                CHECK(ctx, point.normal_lambda == 0);
                CHECK_NEAR(ctx, point.anchor_a.x, .0005f, 1e-5f);
            } else if (point.normal_lambda == 1) {
                kept = true;
            }
        }
    }
    CHECK(ctx, kept && crossed);
    release_world_scene(scene);
}
