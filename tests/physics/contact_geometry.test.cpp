#include "physics/contact_test_scene.h"
#include "physics/world_test_scene.h"
#include "tumble/physics/shapes/triangle_mesh.h"

static void check_translated_contact(TestCtx &ctx, bool mesh_ground, float height) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) {
        settings.gravity_enabled = false;
        settings.solver.warm_starting = false;
        settings.solver.relax_passes = 0;
        settings.solver.push_passes = 0;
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
        CHECK(ctx, world.contact_constraints.rows.length == 1);
        if (world.contact_constraints.rows.length == 0) break;
        const auto &row = contact_constraints::manifold_of(world.contact_constraints, world.contacts, 0);
        CHECK(ctx, row.point_count > 0);
        const auto &events = frame == 0 ? step_events(world).contacts_added : step_events(world).contacts_persisted;
        CHECK(ctx, events.length == 1);
        if (events.length) CHECK_NEAR(ctx, events[0].penetration, 0.0078125f, 1e-6f);
        ContactScene solve = {&world, scene.moving, {}};
        begin_contact_solve(solve);
        CHECK(ctx, solve.solver.points.length == row.point_count);
        for (uint32_t i = 0; i < row.point_count; ++i) {
            CHECK_NEAR(ctx, row.points[i].anchor_b.y, -0.2578125f, 1e-6f);
            CHECK_NEAR(ctx, row.points[i].separation, -0.0078125f, 1e-6f);
            if (i < solve.solver.points.length) {
                const float base = v4f::lane<0>(solve.solver.points[i].base_separation);
                CHECK_NEAR(ctx, base, mesh_ground ? 0.245f : 0.75f, 1e-6f);
            }
        }
        end_contact_solve(solve);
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
            settings.solver.relax_passes = settings.solver.push_passes = 0;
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
        CHECK(ctx, world.contact_constraints.rows.length == 1);
        const auto &added = step_events(world).contacts_added;
        CHECK(ctx, added.length == 1);
        const float initial_depth = added.length ? added[0].penetration : 0;
        bool flat = false, tilted = false;
        for (uint32_t j = 0; j < world.contact_constraints.rows.length; ++j) {
            const auto &contact = contact_constraints::manifold_of(world.contact_constraints, world.contacts, j);
            for (uint32_t i = 0; i < contact.point_count; ++i) {
                const auto &point = contact.points[i];
                const Float3 &terrain = order ? point.anchor_b : point.anchor_a;
                const int material = terrain.x > 0 ? 2 : 1;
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

void test_contact_geometry_claims_each_old_impulse_once(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId a = add_contact_body(scene, box::create({.half_extents = vec3f::splat(1)}), MotionType::STATIC, {0,-1,0});
    const BodyId b = add_contact_body(scene, box::create({.half_extents = vec3f::splat(.004f)}), MotionType::DYNAMIC, {0,.004f,0});
    Float3 points[] = {{-.004f,0,0}, {.004f,0,0}};
    ContactManifold m = touching_manifold(points, 2, {0,1,0});
    uint32_t primitives[2] = {0, 0};
    for (int keyed = 0; keyed < 2; ++keyed) {
        m.relative_contact_points_on_a[0] = m.relative_contact_points_on_b[0] = vec3f::load(points[0]);
        m.relative_contact_points_on_a[1] = m.relative_contact_points_on_b[1] = vec3f::load(points[1]);
        if (keyed) {
            primitives[0] = 0;
            primitives[1] = 1;
        }
        begin_contact_step(scene);
        CHECK(ctx, add_contact(scene,a,b,m,nullptr,primitives));
        auto &c = contact_constraints::manifold_of(scene.world->contact_constraints,scene.world->contacts,0);
        c.points[0].normal_impulse = 3;
        c.points[1].normal_impulse = 1;
        {
            const uint32_t first = primitives[0];
            primitives[0] = primitives[1];
            primitives[1] = first;
            m.relative_contact_points_on_a[0] = m.relative_contact_points_on_b[0] = vec3f::load(points[1]);
            m.relative_contact_points_on_a[1] = m.relative_contact_points_on_b[1] = vec3f::load(points[0]);
        }
        begin_contact_step(scene);
        CHECK(ctx, add_contact(scene,a,b,m,nullptr,primitives));
        if (keyed) {
            CHECK(ctx, c.points[0].normal_impulse == 1);
            CHECK(ctx, c.points[1].normal_impulse == 3);
            primitives[0] = 42;
            primitives[1] = 43;
            begin_contact_step(scene);
            CHECK(ctx, add_contact(scene,a,b,m,nullptr,primitives));
            CHECK(ctx, c.points[0].normal_impulse == 0 && c.points[1].normal_impulse == 0);
        } else {
            CHECK(ctx, c.points[0].normal_impulse == 3);
            CHECK(ctx, c.points[1].normal_impulse == 1);
        }
    }
    release_contact_scene(scene);
}

void test_contact_cached_rotation_keeps_witnesses_on_surfaces(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    World &world = *scene.world;
    world.settings.gravity_enabled = false;
    world.settings.solver.relax_passes = world.settings.solver.push_passes = 0;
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
    settings.narrowphase.contact_recycle_distance = 0.0f;
    settings.solver.substeps = 1;
    settings.solver.relax_passes = 0;
    settings.solver.push_passes = 0;
}

static void check_sliding_box_impulse(TestCtx &ctx, float slide) {
    WorldScene scene = make_world_scene(ctx, configure_warm_start_probe);
    World &world = *scene.world;
    add_body(scene, box::create({.half_extents = vec3f::make(2, .5f, 2)}), MotionType::STATIC, {0, -.5f, 0});
    const BodyId body = add_body(scene, box::create({.half_extents = vec3f::splat(.25f)}), MotionType::DYNAMIC, {0, .25f, 0});
    step_world(world);
    auto &rows = world.contact_constraints.rows;
    CHECK(ctx, rows.length == 1);
    if (rows.length == 1) {
        auto &old = first_manifold(world, rows[0].contact_index);
        CHECK(ctx, old.point_count == 4);
        for (uint32_t i = 0; i < old.point_count; ++i) old.points[i].normal_impulse = 1;
        rigid_body::set_position(world, body, vec3f::make(slide, .25f, 0), false);
        step_world(world);
        CHECK(ctx, rows.length == 1);
        if (rows.length == 1) {
            const auto &fresh = first_manifold(world, rows[0].contact_index);
            CHECK(ctx, fresh.point_count == 4);
            for (uint32_t i = 0; i < fresh.point_count; ++i) CHECK(ctx, fresh.points[i].normal_impulse == 1.0f);
        }
    }
    release_world_scene(scene);
}

void test_contact_geometry_keyed_slide_keeps_impulses_by_feature(TestCtx &ctx) {
    check_sliding_box_impulse(ctx, 0);
    check_sliding_box_impulse(ctx, .005f);
    check_sliding_box_impulse(ctx, .056f);
}

void test_contact_geometry_slide_across_material_seam(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, configure_warm_start_probe);
    World &world = *scene.world;
    float vertices[] = {-1,0,-1, -1,0,1, 0,0,1, 0,0,-1, 1,0,1, 1,0,-1};
    uint32_t indices[] = {0,1,2, 0,2,3, 3,2,4, 3,4,5};
    int32_t materials[] = {1,1,2,2};
    Shape *mesh = triangle_mesh::create({.positions = vertices, .num_positions = 6, .indices = indices,
                                         .num_indices = 12, .material_ids = materials});
    add_body(scene, mesh, MotionType::STATIC, {0,0,0});
    const BodyId body = add_body(scene, box::create({.half_extents = vec3f::splat(.25f)}), MotionType::DYNAMIC, {-.2505f,.249f,0});
    step_world(world);
    auto &rows = world.contact_constraints.rows;
    CHECK(ctx, rows.length == 1);
    if (rows.length == 1) {
        auto &old = first_manifold(world, rows[0].contact_index);
        for (uint32_t i = 0; i < old.point_count; ++i) {
            CHECK(ctx, old.points[i].anchor_a.x < 0);
            old.points[i].normal_impulse = 1;
        }
    }
    rigid_body::set_position(world, body, vec3f::make(-.2495f,.249f,0), false);
    step_world(world);
    CHECK(ctx, rows.length == 1);
    bool kept = false, crossed = false;
    if (rows.length == 1) {
        const auto &fresh = first_manifold(world, rows[0].contact_index);
        for (uint32_t i = 0; i < fresh.point_count; ++i) {
            const auto &point = fresh.points[i];
            if (point.anchor_a.x > -1e-5f) {
                crossed = true;
                CHECK(ctx, point.normal_impulse == 0);
                CHECK_NEAR(ctx, point.anchor_a.x, 0.0005f, 1e-5f);
            } else if (point.normal_impulse == 1) {
                kept = true;
            }
        }
    }
    CHECK(ctx, kept && crossed);
    release_world_scene(scene);
}

void test_contact_geometry_changing_mesh_triangle_drops_friction_and_twist(TestCtx &ctx) {
    for (int mesh_first = 0; mesh_first < 2; ++mesh_first) {
        WorldScene scene = make_world_scene(ctx, configure_warm_start_probe);
        World &world = *scene.world;
        const float vertices[] = {-2, 0, -2, 2, 0, -2, 2, 0, 2, -2, 0, 2};
        const uint32_t indices[] = {0, 3, 2, 0, 2, 1};
        Shape *mesh = triangle_mesh::create({.positions = vertices, .num_positions = 4, .indices = indices, .num_indices = 6});
        if (mesh_first) add_body(scene, mesh, MotionType::STATIC, {0, 0, 0});
        const BodyId body = add_body(scene, box::create({.half_extents = vec3f::splat(0.25f)}), MotionType::DYNAMIC, {-1, 0.25f, 0});
        if (!mesh_first) add_body(scene, mesh, MotionType::STATIC, {0, 0, 0});
        step_world(world);
        const auto &rows = world.contact_constraints.rows;
        CHECK(ctx, rows.length == 1);
        if (rows.length == 1) {
            Manifold &old = contact_constraints::row_manifold(world.contacts, rows[0]);
            old.friction_impulse_1 = 1.0f;
            old.friction_impulse_2 = 2.0f;
            old.twist_impulse = 3.0f;
        }
        rigid_body::set_position(world, body, vec3f::make(1, 0.25f, 0), false);
        step_world(world);
        CHECK(ctx, rows.length == 1);
        if (rows.length == 1) {
            const Manifold &fresh = contact_constraints::row_manifold(world.contacts, rows[0]);
            CHECK(ctx, fresh.friction_impulse_1 == 0 && fresh.friction_impulse_2 == 0 && fresh.twist_impulse == 0);
            CHECK(ctx, vec3f::exact_equals(rigid_body::get_linear_velocity(world, body), vec3f::zero()));
            CHECK(ctx, vec3f::exact_equals(rigid_body::get_angular_velocity(world, body), vec3f::zero()));
        }
        release_world_scene(scene);
    }
}

void test_contact_cached_witnesses_report_only_live_points(TestCtx &ctx) {
    const Float3 points[] = {{-.5f, 0, .25f}, {.5f, 0, -.25f}, {.25f, 0, .75f}, {-.125f, 0, -.625f}};
    for (uint32_t count = 1; count <= manifold::MAX_CONTACT_POINTS; count++) {
        ContactScene scene = make_contact_scene();
        World &world = *scene.world;
        const BodyId a = add_contact_body(scene, box::create({.half_extents = vec3f::splat(1)}), MotionType::DYNAMIC, {0, -1, 0});
        const BodyId b = add_contact_body(scene, box::create({.half_extents = vec3f::splat(1)}), MotionType::DYNAMIC, {0, 1, 0}, {.sensor = true});
        begin_contact_step(scene);
        CHECK(ctx, !add_contact(scene, a, b, touching_manifold(points, count, {0, 1, 0})));
        RigidBody &body_a = *bodies::get(world.bodies, a);
        RigidBody &body_b = *bodies::get(world.bodies, b);
        const int32_t index = contacts::find_contact(world.contacts, body_a, body_b);
        Manifold &record = first_manifold(world, index);
        for (uint32_t i = count; i < manifold::MAX_CONTACT_POINTS; i++) record.points[i].separation = -100.0f;

        begin_contact_step(scene);
        BodySim &sim_a = bodies::sim(world.bodies, body_a);
        BodySim &sim_b = bodies::sim(world.bodies, body_b);
        sim_a.quaternion = quatf::set_axis_angle(vec3f::axis_x(), .019f);
        sim_b.quaternion = quatf::set_axis_angle(vec3f::axis_z(), -.012f);
        ContactOutput out;
        CHECK(ctx, !contact_constraints::add_contact_constraint_from_cache(out, world.contacts, world.bodies, body_a, body_b, index, 0,
                                                                           sim_a.quaternion, sim_b.quaternion, vec3f::make(0, 2, 0), world.events));
        CHECK(ctx, out.rows.length == 0);
        const auto &events = step_events(world).contacts_persisted;
        CHECK(ctx, events.length == 1);
        if (events.length == 1) {
            const ContactEvent &event = events[0];
            CHECK(ctx, event.num_points == count);
            float penetration = -scalar::FLOAT_MAX;
            for (uint32_t i = 0; i < count; i++) {
                const Vec3f ra = vec3f::transform_quat(vec3f::load(record.points[i].anchor_a), sim_a.quaternion);
                const Vec3f rb = vec3f::transform_quat(vec3f::load(record.points[i].anchor_b), sim_b.quaternion);
                CHECK(ctx, vec3f::exact_equals(event.points_a[i], vec3f::add(sim_a.center_of_mass_position, ra)));
                CHECK(ctx, vec3f::exact_equals(event.points_b[i], vec3f::add(sim_b.center_of_mass_position, rb)));
                const float separation = 2.0f + vec3f::y(rb) - vec3f::y(ra);
                CHECK(ctx, record.points[i].separation == separation);
                penetration = scalar::max(penetration, -separation);
            }
            CHECK(ctx, event.penetration == penetration);
            for (uint32_t i = count; i < manifold::MAX_CONTACT_POINTS; i++) CHECK(ctx, record.points[i].separation == -100.0f);
        }
        release_contact_scene(scene);
    }
}
