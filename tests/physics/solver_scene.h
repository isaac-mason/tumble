#pragma once

#include "physics/collide_scene.h"
#include "tumble/physics/constraints/hinge_constraint.h"
#include "tumble/physics/constraints/point_constraint.h"

namespace solver_scene {

using collide_scene::Hash;

inline constexpr uint32_t STEP_COUNT = 240;

struct Scene {
    WorldScene world_scene;
    BodyId platform;
    BodyId heavy_ball;
};

inline BodyId add_with(Scene &scene, Shape *shape, MotionType motion_type, const Float3 &position, float restitution, bool sleepy) {
    const uint32_t layer = motion_type == MotionType::STATIC ? scene.world_scene.not_moving : scene.world_scene.moving;
    RigidBodySettings settings = body_settings(shape, layer, motion_type, position);
    settings.restitution = restitution;
    settings.allow_sleeping = sleepy;
    return rigid_body::create(*scene.world_scene.world, settings);
}

inline void add_chain(Scene &scene, Shape *link_shape, const Float3 &anchor_position, uint32_t length, bool hinged) {
    World &world = *scene.world_scene.world;
    BodyId previous = add_body(scene.world_scene, box::create({.half_extents = vec3f::splat(0.15f)}), MotionType::STATIC, anchor_position);
    float previous_y = anchor_position.y;
    for (uint32_t i = 0; i < length; i++) {
        const float y = previous_y - 0.62f;
        const BodyId link = add_body(scene.world_scene, link_shape, MotionType::DYNAMIC, {anchor_position.x + 0.05f * (float)(i % 3), y, anchor_position.z});
        const Vec3f pivot = vec3f::make(anchor_position.x, previous_y - 0.31f, anchor_position.z);
        if (hinged && i % 2 == 0) {
            HingeConstraintSettings settings;
            settings.point_a = settings.point_b = pivot;
            settings.hinge_axis_a = settings.hinge_axis_b = vec3f::axis_z();
            settings.normal_axis_a = settings.normal_axis_b = vec3f::axis_x();
            settings.force_threshold = 0.0f;
            hinge_constraint::create(world, previous, link, settings);
        } else {
            PointConstraintSettings settings;
            settings.point_a = settings.point_b = pivot;
            settings.force_threshold = 0.0f;
            point_constraint::create(world, previous, link, settings);
        }
        previous = link;
        previous_y = y;
    }
}

inline Scene make_scene(const WorldSettings::Tasks &tasks) {
    Scene scene = {};
    WorldSettings settings = make_world_test_settings(scene.world_scene.moving, scene.world_scene.not_moving);
    settings.tasks = tasks;
    scene.world_scene.world = world::create(settings);
    WorldScene &w = scene.world_scene;
    add_body(w, collide_scene::make_grid_floor(), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    add_body(w, box::create({.half_extents = vec3f::make(1.5f, 0.3f, 6.0f)}), MotionType::STATIC, {-10.0f, 0.3f, 0.0f});
    add_body(w, box::create({.half_extents = vec3f::make(6.0f, 0.2f, 1.0f)}), MotionType::STATIC, {0.0f, 0.2f, 10.5f});

    Shape *block = box::create({.half_extents = vec3f::make(0.45f, 0.4f, 0.4f)});
    Shape *ball = sphere::create({.radius = 0.4f});
    Shape *pill = capsule::create({.half_height_of_cylinder = 0.3f, .radius = 0.25f});
    Shape *compound_shape = collide_scene::make_dynamic_compound();
    for (uint32_t i = 0; i < 360; i++) {
        const uint32_t column = i % 12;
        const uint32_t row = (i / 12) % 10;
        const uint32_t layer = i / 120;
        const Float3 position = {1.05f * (float)column - 5.5f + 0.05f * (float)(layer % 2), 0.7f + 1.2f * (float)layer + 0.03f * (float)(i % 7),
                                 1.0f * (float)row - 4.5f + 0.04f * (float)(i % 5)};
        Shape *shape = i % 7 == 0 ? compound_shape : (i % 5 == 0 ? ball : (i % 3 == 0 ? pill : block));
        add_with(scene, shape, MotionType::DYNAMIC, position, i % 4 == 0 ? 0.4f : 0.0f, true);
    }

    for (uint32_t c = 0; c < 5; c++) add_chain(scene, c % 2 == 0 ? block : pill, {-8.0f + 4.0f * (float)c, 9.0f, -9.0f}, 10, c % 2 == 1);

    for (uint32_t i = 0; i < 24; i++) {
        add_with(scene, block, MotionType::DYNAMIC, {-10.2f + 0.5f * (float)(i % 6), 0.9f + 0.85f * (float)(i / 6), -4.0f + 2.8f * (float)(i % 3)}, 0.0f, true);
    }

    scene.platform = add_body(w, box::create({.half_extents = vec3f::make(3.0f, 0.25f, 3.0f)}), MotionType::KINEMATIC, {9.0f, 0.5f, -2.0f});
    for (uint32_t i = 0; i < 18; i++) {
        add_with(scene, i % 2 == 0 ? block : ball, MotionType::DYNAMIC, {7.2f + 1.1f * (float)(i % 4), 1.1f + 1.0f * (float)(i / 4), -3.2f + 1.1f * (float)(i % 3)}, 0.0f, true);
    }

    add_body(w, box::create({.half_extents = vec3f::make(5.0f, 0.3f, 5.0f)}), MotionType::STATIC, {14.0f, 0.3f, 12.0f});
    const BodyId plate = add_with(scene, box::create({.half_extents = vec3f::make(3.6f, 0.15f, 3.6f)}), MotionType::DYNAMIC, {14.0f, 0.75f, 12.0f}, 0.0f, false);
    Shape *crate = box::create({.half_extents = vec3f::splat(0.28f)});
    for (uint32_t i = 0; i < 49; i++) {
        add_with(scene, crate, MotionType::DYNAMIC, {11.6f + 0.8f * (float)(i % 7), 1.25f + 0.02f * (float)(i % 3), 9.6f + 0.8f * (float)(i / 7)}, 0.0f, false);
    }
    PointConstraintSettings tether;
    tether.point_a = tether.point_b = vec3f::make(14.0f, 0.75f, 12.0f);
    tether.force_threshold = 0.0f;
    point_constraint::create(*w.world, add_body(w, box::create({.half_extents = vec3f::splat(0.2f)}), MotionType::STATIC, {14.0f, 0.75f, 12.0f}), plate, tether);

    for (uint32_t i = 0; i < 6; i++) {
        add_with(scene, block, MotionType::DYNAMIC, {6.0f + 0.04f * (float)i, 0.7f + 0.85f * (float)i, 8.5f}, 0.0f, true);
    }
    scene.heavy_ball = body_id::INVALID_BODY_ID;
    return scene;
}

inline void act(Scene &scene, uint32_t step) {
    World &world = *scene.world_scene.world;
    const float t = (float)step;
    rigid_body::set_linear_velocity(world, scene.platform, vec3f::make(2.0f * scalar::sin(0.05f * t), 0.0f, 1.5f * scalar::cos(0.05f * t)));
    if (step == 150) {
        RigidBodySettings settings = body_settings(sphere::create({.radius = 0.9f}), scene.world_scene.moving, MotionType::DYNAMIC, {5.0f, 6.0f, 9.0f});
        scene.heavy_ball = rigid_body::create(world, settings);
    }
    if (step == 170) rigid_body::set_linear_velocity(world, scene.heavy_ball, vec3f::make(0.0f, -8.0f, -2.0f));
}

inline uint32_t dense_pile_hash(TestCtx &ctx, const WorldSettings::Tasks &tasks) {
    WorldScene scene = {};
    WorldSettings settings = make_world_test_settings(scene.moving, scene.not_moving);
    settings.tasks = tasks;
    scene.world = world::create(settings);
    Shape *ball = sphere::create({.radius = 0.5f});
    BodyId removed = add_body(scene, ball, MotionType::DYNAMIC, {-5.0f, 0.0f, 0.0f});
    for (uint32_t z = 0; z < 8; z++) {
        for (uint32_t y = 0; y < 8; y++) {
            for (uint32_t x = 0; x < 8; x++) {
                add_body(scene, ball, MotionType::DYNAMIC, {0.95f * (float)x, 0.95f * (float)y, 0.95f * (float)z});
            }
        }
    }
    rigid_body::remove(*scene.world, removed);
    step_world(*scene.world);
    CHECK(ctx, scene.world->contact_constraints.rows.length >= scene.world->bodies.pool.length);
    Hash hash;
    collide_scene::hash_world(hash, *scene.world);
    release_world_scene(scene);
    return hash.value;
}

struct Trace {
    collections::Array<uint32_t> step_hashes;
    uint32_t sleeping_peak;
    uint32_t joint_events;
};

inline Trace run(const WorldSettings::Tasks &tasks) {
    Scene scene = make_scene(tasks);
    World &world = *scene.world_scene.world;
    Trace trace = {};
    for (uint32_t step = 0; step < STEP_COUNT; step++) {
        act(scene, step);
        step_world(world);
        Hash hash;
        collide_scene::hash_world(hash, world);
        for (uint32_t i = 0; i < world.events.joints.length; i++) hash.word(world.events.joints[i].constraint_id);
        trace.joint_events += world.events.joints.length;
        trace.step_hashes.push(hash.value);
        uint32_t sleeping = 0;
        for (uint32_t i = 0; i < world.bodies.pool.length; i++) {
            const RigidBody *body = world.bodies.pool[i];
            if (body != nullptr && bodies::is_sleeping(*body) && body->motion_type == MotionType::DYNAMIC) sleeping++;
        }
        if (sleeping > trace.sleeping_peak) trace.sleeping_peak = sleeping;
    }
    release_world_scene(scene.world_scene);
    return trace;
}

}  // namespace solver_scene
