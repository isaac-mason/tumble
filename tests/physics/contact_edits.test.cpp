#include "physics/validate_islands.h"
#include "physics/leaf_cache_scene.h"
#include "tumble/physics/constraints/point_constraint.h"

namespace {

using convex_manifold::Axis;

uint32_t compound_collision(TestCtx &ctx, bool compound_first, Axis axis, bool change_type) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) {
        settings.gravity_enabled = false;
        settings.solver.push_passes = settings.solver.relax_passes = 0;
    });
    World &world = *scene.world;
    const CompoundShapeSettings::Child child = {vec3f::zero(), quatf::identity(), leaf_cache_scene::many_faces()};
    Ref<Shape> shape = compound::create({.children = &child, .num_children = 1});
    Ref<Shape> tetra = leaf_cache_scene::tetrahedron();
    const auto &small = shapes::as<ConvexHullShape>(tetra).data->polytope;
    const Float3 position = axis == Axis::FACE_B ? Float3{0, 0.75f, 0.5f} : Float3{0, 0, 1.25f};
    RigidBodySettings settings = body_settings(shape, scene.moving, change_type ? MotionType::KINEMATIC : MotionType::DYNAMIC, {});
    settings.observes_contacts = true;
    if (!compound_first) add_body(scene, tetra, MotionType::DYNAMIC, position);
    const BodyId body = rigid_body::create(world, settings);
    if (compound_first) add_body(scene, tetra, MotionType::DYNAMIC, position);
    if (change_type) {
        step_world(world);
        CHECK(ctx, world::contact_begin_events(world).length == 1);
        const SatCache &old = world.contacts.leaf_caches[0].leaves.wide[0].sat[0];
        CHECK(ctx, old.type == axis);
        if (axis == Axis::FACE_B) CHECK(ctx, old.index_b >= small.face_count);
        if (axis == Axis::EDGE_PAIR) CHECK(ctx, old.index_b >= small.half_edge_count);
        rigid_body::set_motion_type(world, body, MotionType::DYNAMIC, true);
        CHECK(ctx, world.contacts.contact_count == 0 && world.contacts.free_leaf_caches.length == 1);
        CHECK(ctx, world::contact_end_events(world).length == 0);
        if (world.contacts.contact_count != 0) {
            release_world_scene(scene);
            return 0;
        }
    }
    step_world(world);
    CHECK(ctx, world::contact_end_events(world).length == uint32_t(change_type));
    CHECK(ctx, step_events(world).contacts_removed.length == uint32_t(change_type));
    CHECK(ctx, world::contact_begin_events(world).length == 1 && step_events(world).contacts_added.length == 1);
    CHECK(ctx, body_contact_count(world, body) == 1 && islands::validate(world));
    const SatCache &fresh = world.contacts.leaf_caches[0].leaves.wide[0].sat[0];
    CHECK(ctx, !fresh.hit);
    const auto &large = shapes::as<ConvexHullShape>(child.shape).data->polytope;
    const auto &poly_a = compound_first ? large : small;
    const auto &poly_b = compound_first ? small : large;
    if (axis == Axis::FACE_B) CHECK(ctx, fresh.type == Axis::FACE_B && fresh.index_b < poly_b.face_count);
    if (axis == Axis::EDGE_PAIR) {
        CHECK(ctx, fresh.type == Axis::EDGE_PAIR);
        CHECK(ctx, fresh.index_a + 1u < poly_a.half_edge_count && fresh.index_b + 1u < poly_b.half_edge_count);
    }
    const Manifold &m = first_manifold(world, 0);
    collide_scene::Hash hash;
    hash.vec3(vec3f::load(m.normal));
    hash.word(m.sub_shape_id_a);
    hash.word(m.sub_shape_id_b);
    hash.word(m.point_count);
    for (uint32_t i = 0; i < m.point_count; i++) {
        const ContactPoint &point = m.points[i];
        hash.vec3(vec3f::load(point.anchor_a));
        hash.vec3(vec3f::load(point.anchor_b));
        hash.real(point.separation);
        hash.word(point.feature_id);
        hash.word(point.primitive);
    }
    step_world(world);
    CHECK(ctx, world::contact_end_events(world).length == 0 && world::contact_begin_events(world).length == 0);
    release_world_scene(scene);
    return hash.value;
}

WorldScene spheres(TestCtx &ctx) {
    return make_world_scene(ctx, [](WorldSettings &settings) { settings.gravity_enabled = false; });
}

BodyId sphere_at(WorldScene &scene, MotionType type, float x, bool sensor = false) {
    const uint32_t layer = type == MotionType::STATIC ? scene.not_moving : scene.moving;
    auto settings = body_settings(sphere::create({.radius = 0.5f}), layer, type, {x, 0, 0});
    settings.observes_contacts = true;
    settings.sensor = sensor;
    return rigid_body::create(*scene.world, settings);
}

}

void test_contact_edits_compound_axes_match_cold_collision(TestCtx &ctx) {
    const Axis axes[] = {Axis::FACE_B, Axis::EDGE_PAIR};
    for (Axis axis : axes) {
        for (int order = 0; order < 2; order++) {
            const uint32_t cold = compound_collision(ctx, order == 0, axis, false);
            CHECK(ctx, compound_collision(ctx, order == 0, axis, true) == cold);
        }
    }
}

void test_contact_edits_stationary_motion_type_change(TestCtx &ctx) {
    for (int flags = 0; flags < 8; flags++) {
        WorldScene scene = spheres(ctx);
        World &world = *scene.world;
        const bool sensor = flags & 1;
        const bool sleep = flags & 2;
        const bool reverse = flags & 4;
        BodyId b = body_id::INVALID_BODY_ID;
        if (reverse) b = sphere_at(scene, MotionType::KINEMATIC, 0.9f);
        const BodyId a = sphere_at(scene, MotionType::STATIC, 0, sensor);
        if (!reverse) b = sphere_at(scene, MotionType::KINEMATIC, 0.9f);
        step_world(world);
        CHECK(ctx, pair_contact_count(world, a, b) == uint32_t(sensor));
        rigid_body::set_motion_type(world, b, MotionType::DYNAMIC, true);
        CHECK(ctx, world.contacts.contact_count == 0);
        step_world(world);
        CHECK(ctx, pair_contact_count(world, a, b) == 1 && world::contact_begin_events(world).length == 1);
        CHECK(ctx, world::contact_end_events(world).length == uint32_t(sensor));
        CHECK(ctx, world.contact_constraints.rows.length == uint32_t(!sensor));
        if (!sensor) CHECK(ctx, vec3f::x(rigid_body::get_position(world, b)) > 0.9f);
        if (sleep) rigid_body::sleep(world, b);
        rigid_body::set_motion_type(world, b, MotionType::KINEMATIC, false);
        CHECK(ctx, world.contacts.contact_count == 0);
        step_world(world);
        CHECK(ctx, world::contact_end_events(world).length == 1 && world::contact_begin_events(world).length == uint32_t(sensor));
        CHECK(ctx, pair_contact_count(world, a, b) == uint32_t(sensor) && world.contact_constraints.rows.length == 0);
        CHECK(ctx, islands::validate(world));
        release_world_scene(scene);
    }
}

void test_contact_edits_layer_exclusion_before_wake(TestCtx &ctx) {
    enum Edit { ASLEEP, AWAKE, LAYER_TABLE };
    const Edit edits[] = {ASLEEP, AWAKE, LAYER_TABLE};
    for (Edit edit : edits) {
        WorldScene scene = spheres(ctx);
        World &world = *scene.world;
        const BodyId a = sphere_at(scene, MotionType::STATIC, 0);
        const BodyId b = sphere_at(scene, MotionType::DYNAMIC, 1);
        step_world(world);
        if (edit != AWAKE) rigid_body::sleep(world, b);
        step_world(world);
        CHECK(ctx, pair_contact_count(world, a, b) == 1);
        if (edit == LAYER_TABLE) {
            layers::disable_collision(world.settings.layers, scene.not_moving, scene.moving);
        } else {
            rigid_body::set_object_layer(world, b, scene.not_moving);
            CHECK(ctx, world.contacts.contact_count == 0 && world::contact_end_events(world).length == 0);
            CHECK(ctx, rigid_body::is_active(world, b));
        }
        const BodyId c = sphere_at(scene, MotionType::DYNAMIC, 1.99f);
        step_world(world);
        CHECK(ctx, pair_contact_count(world, a, b) == 0 && pair_contact_count(world, b, c) == 1);
        const RigidBody &middle = *bodies::get(world.bodies, b);
        const RigidBody &right = *bodies::get(world.bodies, c);
        const auto &rows = world.contact_constraints.rows;
        CHECK(ctx, rows.length == 1 && rows[0].body_index_a == middle.index && rows[0].body_index_b == right.index);
        CHECK(ctx, middle.island.island == right.island.island && world.islands.list[middle.island.island].contacts.count == 1);
        CHECK(ctx, islands::validate(world));
        const auto ends = world::contact_end_events(world);
        CHECK(ctx, ends.length == 1 && ends[0].body_id_a == a && ends[0].body_id_b == b);
        CHECK(ctx, step_events(world).contacts_removed.length == 1 && step_events(world).pairs.length == 1);
        step_world(world);
        CHECK(ctx, world::contact_end_events(world).length == 0 && step_events(world).contacts_removed.length == 0);
        release_world_scene(scene);
    }
}

void test_contact_edits_kinematic_opt_in_and_layer_rediscovery(TestCtx &ctx) {
    WorldScene scene = spheres(ctx);
    World &world = *scene.world;
    const BodyId a = sphere_at(scene, MotionType::STATIC, 0);
    const BodyId b = sphere_at(scene, MotionType::KINEMATIC, 0.9f);
    step_world(world);
    rigid_body::set_collide_kinematic_vs_non_dynamic(world, b, true);
    step_world(world);
    CHECK(ctx, pair_contact_count(world, a, b) == 1 && step_events(world).pairs.length == 1);
    rigid_body::set_collide_kinematic_vs_non_dynamic(world, b, false);
    CHECK(ctx, world.contacts.contact_count == 0);
    step_world(world);
    CHECK(ctx, world::contact_end_events(world).length == 1 && step_events(world).pairs.length == 0);
    rigid_body::set_object_layer(world, b, scene.not_moving);
    rigid_body::set_motion_type(world, b, MotionType::DYNAMIC, true);
    step_world(world);
    CHECK(ctx, world.contacts.contact_count == 0);
    rigid_body::set_object_layer(world, b, scene.moving);
    step_world(world);
    CHECK(ctx, pair_contact_count(world, a, b) == 1);
    const BodyId c = sphere_at(scene, MotionType::DYNAMIC, 1.8f, true);
    step_world(world);
    CHECK(ctx, body_contact_count(world, b) == 2);
    rigid_body::set_object_layer(world, b, scene.not_moving);
    CHECK(ctx, body_contact_count(world, b) == 1 && pair_contact_count(world, b, c) == 1);
    step_world(world, 0);
    CHECK(ctx, world::contact_end_events(world).length == 0);
    step_world(world);
    CHECK(ctx, world::contact_end_events(world).length == 1 && world::contact_begin_events(world).length == 0);
    CHECK(ctx, step_events(world).contacts_persisted.length == 1);
    release_world_scene(scene);
}

void test_contact_edits_disabled_joint_and_mask_still_filter_pairs(TestCtx &ctx) {
    WorldScene scene = spheres(ctx);
    World &world = *scene.world;
    const BodyId a = sphere_at(scene, MotionType::STATIC, 0);
    const BodyId b = sphere_at(scene, MotionType::KINEMATIC, 0.9f);
    auto masked = body_settings(sphere::create({.radius = 0.5f}), scene.not_moving, MotionType::STATIC, {1.8f, 0, 0});
    masked.collision_mask = 0;
    rigid_body::create(world, masked);
    const ConstraintId id = point_constraint::create(world, a, b, {});
    CHECK(ctx, constraints::set_enabled(world, id, false));
    step_world(world);
    rigid_body::set_motion_type(world, b, MotionType::DYNAMIC, true);
    step_world(world);
    const ConstraintBase &joint = *constraints::get(world.constraints, id);
    CHECK(ctx, joint.island.island == islands::NONE && joint.set_index == solver_set::NONE);
    CHECK(ctx, world.contacts.contact_count == 0 && step_events(world).pairs.length == 0);
    CHECK(ctx, constraints::set_collide_connected(world, id, true));
    step_world(world);
    CHECK(ctx, world.contacts.contact_count == 1 && pair_contact_count(world, a, b) == 1);
    CHECK(ctx, step_events(world).pairs.length == 1 && islands::validate(world));
    release_world_scene(scene);
}

void test_contact_edits_event_order_matches_across_workers(TestCtx &ctx) {
    dispatch::init();
    const auto run = [&](const WorldSettings::Tasks &tasks) {
        WorldScene scene = {};
        WorldSettings settings = make_world_test_settings(scene.moving, scene.not_moving);
        settings.tasks = tasks;
        settings.gravity_enabled = false;
        scene.world = world::create(settings);
        World &world = *scene.world;
        constexpr uint32_t count = 448;
        BodyId bodies[count];
        for (uint32_t i = 0; i < count; i++) {
            sphere_at(scene, MotionType::STATIC, 4.0f * i, true);
            bodies[i] = sphere_at(scene, MotionType::KINEMATIC, 4.0f * i + 0.875f);
        }
        step_world(world);
        CHECK(ctx, world::contact_begin_events(world).length == count);
        for (uint32_t i = 0; i < count; i++) {
            if (i % 2 == 0) rigid_body::set_motion_type(world, bodies[i], MotionType::DYNAMIC, true);
            else rigid_body::set_object_layer(world, bodies[i], scene.not_moving);
        }
        step_world(world);
        CHECK(ctx, world::contact_end_events(world).length == count && world::contact_begin_events(world).length == count / 2);
        CHECK(ctx, islands::validate(world));
        collide_scene::Hash hash;
        collide_scene::hash_events(hash, world);
        collide_scene::hash_world(hash, world);
        release_world_scene(scene);
        return hash.value;
    };
    const uint32_t serial = run({});
    const uint32_t workers[] = {2, 3, 7};
    for (uint32_t n : workers) CHECK(ctx, run({n, collide_scene::run_task_now, collide_scene::finish_task_that_ran}) == serial);
}
