#pragma once

#include "physics/collide_scene.h"
#include "tumble/physics/shapes/convex_hull.h"

namespace leaf_cache_scene {

inline Shape *mesh() {
    const float positions[] = {0, 0, 4, 4, 0, 0, 0, 0, -4};
    const uint32_t indices[] = {0, 1, 2};
    return triangle_mesh::create({.positions = positions, .num_positions = 3, .indices = indices, .num_indices = 3});
}

inline Shape *many_faces() {
    Vec3f points[12];
    uint32_t n = 0;
    for (float a = -0.5f; a <= 0.5f; a += 1.0f) {
        for (float b = -0.8125f; b <= 0.8125f; b += 1.625f) {
            points[n++] = vec3f::make(0, a, b);
            points[n++] = vec3f::make(a, b, 0);
            points[n++] = vec3f::make(b, 0, a);
        }
    }
    return convex_hull::create({points, 12});
}

inline Shape *tetrahedron() {
    const Vec3f points[] = {vec3f::make(-1, -1, -1), vec3f::make(1, -1, 1), vec3f::make(1, 1, -1), vec3f::make(-1, 1, 1)};
    return convex_hull::create({points, 4});
}

enum class Start { COLD, SWAP, RECYCLE };

inline uint32_t run(TestCtx &ctx, const WorldSettings::Tasks &tasks, Start start) {
    WorldScene scene = {};
    WorldSettings settings = make_world_test_settings(scene.moving, scene.not_moving);
    settings.tasks = tasks;
    settings.gravity_enabled = false;
    settings.solver.push_passes = settings.solver.relax_passes = 0;
    scene.world = world::create(settings);
    World &world = *scene.world;
    constexpr uint32_t COUNT = 448;
    BodyId floors[COUNT], bodies[COUNT];
    Ref<Shape> small = tetrahedron();
    Ref<Shape> floor = mesh();
    const auto populate = [&](Shape *shape, bool sliding) {
        for (uint32_t i = 0; i < COUNT; i++) {
            const float z = 12.0f * (float)i;
            floors[i] = add_body(scene, floor, MotionType::STATIC, {0, 0, z});
            RigidBodySettings body = body_settings(shape, scene.moving, MotionType::DYNAMIC,
                                                  sliding ? Float3{-0.25f, 0.75f, z} : Float3{-0.5625f, 0.75f, z + 0.125f});
            body.observes_contacts = true;
            bodies[i] = rigid_body::create(world, body);
        }
    };
    if (start != Start::COLD) {
        Ref<Shape> large = many_faces();
        populate(large, true);
        step_world(world);
        CHECK(ctx, world::contact_begin_events(world).length == COUNT);
        for (uint32_t i = 0; i < COUNT; i++) {
            rigid_body::set_position(world, bodies[i], vec3f::make(-0.5625f, 0.75f, 12.0f * (float)i + 0.125f), true);
        }
        step_world(world);
        CHECK(ctx, world::contact_end_events(world).length == COUNT);
        CHECK(ctx, world.contacts.leaf_cache_count == COUNT);
        const Polytope &tetra = shapes::as<ConvexHullShape>(small).data->polytope;
        for (uint32_t i = 0; i < world.contacts.leaf_cache_count; i++) {
            const auto &triangles = world.contacts.leaf_caches[i].leaves.triangles;
            CHECK(ctx, triangles.length == 1 && leaf_index(triangles[0]) == 0);
            if (!triangles.length) continue;
            const SatCache &axis = triangles[0].sat;
            CHECK(ctx, axis.type == convex_manifold::Axis::FACE_B && axis.index_b >= tetra.face_count);
        }
        if (start == Start::SWAP) {
            for (BodyId id : bodies) rigid_body::set_shape(world, id, small, true);
        } else {
            for (uint32_t i = COUNT; i > 0; i--) {
                CHECK(ctx, rigid_body::remove(world, bodies[i - 1]));
                CHECK(ctx, rigid_body::remove(world, floors[i - 1]));
            }
            CHECK(ctx, world.contacts.free_leaf_caches.length == COUNT);
            floor = mesh();
            populate(small, false);
        }
    } else {
        populate(small, false);
    }
    step_world(world);
    CHECK(ctx, world.contacts.leaf_cache_count == COUNT && world.contacts.free_leaf_caches.length == 0);
    if (tasks.worker_count > 1) CHECK(ctx, world.collide_outputs.blocks.length >= tasks.worker_count);
    const auto begins = world::contact_begin_events(world);
    CHECK(ctx, begins.length == COUNT && world::contact_end_events(world).length == 0);
    collide_scene::Hash hash;
    for (uint32_t i = 0; i < begins.length && i < COUNT; i++) {
        const ContactBeginEvent &event = begins[i];
        CHECK(ctx, event.body_id_a == floors[i] && event.body_id_b == bodies[i]);
        hash.word((uint32_t)event.contact_index);
        hash.word(event.sub_shape_id_a);
        hash.word(event.sub_shape_id_b);
        const auto &contact = world.contacts.contacts[(uint32_t)event.contact_index];
        CHECK(ctx, contact.manifold_count == 1 && contact.leaf_cache_index >= 0);
        if (!contact.manifold_count || contact.leaf_cache_index < 0) continue;
        const auto &triangles = world.contacts.leaf_caches[(uint32_t)contact.leaf_cache_index].leaves.triangles;
        CHECK(ctx, triangles.length == 1 && leaf_index(triangles[0]) == 0 && !triangles[0].sat.hit);
        const Manifold &m = first_manifold(world, (uint32_t)event.contact_index);
        hash.word(m.sub_shape_id_a);
        hash.word(m.sub_shape_id_b);
        hash.vec3(vec3f::load(m.normal));
        hash.word(m.point_count);
        for (uint32_t p = 0; p < m.point_count; p++) {
            hash.word(m.points[p].feature_id);
            hash.word(m.points[p].primitive);
            hash.real(m.points[p].separation);
        }
    }
    release_world_scene(scene);
    return hash.value;
}

}
