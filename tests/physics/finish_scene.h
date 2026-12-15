#pragma once

#include "physics/validate_islands.h"
#include "physics/collide_scene.h"

namespace finish_scene {

using collide_scene::Hash;

inline constexpr uint32_t STEP_COUNT = 150;
inline constexpr uint32_t SLEEPING_COLUMNS = 40;
inline constexpr uint32_t SLEEPING_ROWS = 20;
inline constexpr uint32_t TOWER_COUNT = 40;
inline constexpr uint32_t SLEEPLESS_COLUMNS = 40;
inline constexpr uint32_t SLEEPLESS_ROWS = 16;

struct Scene {
    WorldScene world_scene;
    BodyId towers[TOWER_COUNT][3];
};

inline BodyId add_dynamic(Scene &scene, Shape *shape, const Float3 &position, bool sleepy, MotionQuality quality = MotionQuality::DISCRETE) {
    RigidBodySettings settings = body_settings(shape, scene.world_scene.moving, MotionType::DYNAMIC, position);
    settings.allow_sleeping = sleepy;
    settings.motion_quality = quality;
    return rigid_body::create(*scene.world_scene.world, settings);
}

inline Scene make_scene(const WorldSettings::Tasks &tasks) {
    Scene scene = {};
    WorldSettings settings = make_world_test_settings(scene.world_scene.moving, scene.world_scene.not_moving);
    settings.tasks = tasks;
    scene.world_scene.world = world::create(settings);
    WorldScene &w = scene.world_scene;
    add_body(w, box::create({.half_extents = vec3f::make(60.0f, 0.5f, 60.0f)}), MotionType::STATIC, {0.0f, -0.5f, 0.0f});
    add_body(w, box::create({.half_extents = vec3f::make(40.0f, 4.0f, 0.3f)}), MotionType::STATIC, {0.0f, 4.0f, 42.0f});
    add_body(w, box::create({.half_extents = vec3f::make(0.3f, 4.0f, 30.0f)}), MotionType::STATIC, {-44.0f, 4.0f, 0.0f});

    Shape *crate = box::create({.half_extents = vec3f::splat(0.25f)});
    Shape *ball = sphere::create({.radius = 0.25f});
    for (uint32_t i = 0; i < SLEEPING_COLUMNS * SLEEPING_ROWS; i++) {
        const Float3 position = {1.0f * (float)(i % SLEEPING_COLUMNS) - 20.0f, 0.27f, 1.0f * (float)(i / SLEEPING_COLUMNS) - 30.0f};
        add_dynamic(scene, i % 5 == 0 ? ball : crate, position, true);
    }
    for (uint32_t t = 0; t < TOWER_COUNT; t++) {
        for (uint32_t level = 0; level < 3; level++) {
            const Float3 position = {1.0f * (float)(t % 20) - 20.0f, 0.26f + 0.5f * (float)level, 1.0f * (float)(t / 20) - 8.0f};
            scene.towers[t][level] = add_dynamic(scene, crate, position, true);
        }
    }
    for (uint32_t i = 0; i < SLEEPLESS_COLUMNS * SLEEPLESS_ROWS; i++) {
        const Float3 position = {1.0f * (float)(i % SLEEPLESS_COLUMNS) - 20.0f, 0.27f + 0.01f * (float)(i % 3), 1.0f * (float)(i / SLEEPLESS_COLUMNS) + 6.0f};
        add_dynamic(scene, i % 4 == 0 ? ball : crate, position, false);
    }
    return scene;
}

inline void fire(Scene &scene, const Float3 &position, const Float3 &velocity) {
    World &world = *scene.world_scene.world;
    const BodyId bullet = add_dynamic(scene, sphere::create({.radius = 0.2f}), position, true, MotionQuality::LINEAR_CAST);
    rigid_body::set_linear_velocity(world, bullet, vec3f::load(velocity));
}

inline void act(Scene &scene, uint32_t step) {
    World &world = *scene.world_scene.world;
    if (step == 4) {
        for (uint32_t t = 0; t < TOWER_COUNT; t += 2) rigid_body::set_linear_velocity(world, scene.towers[t][2], vec3f::make(3.0f, 2.0f, 0.0f));
        for (uint32_t t = 1; t < TOWER_COUNT; t += 4) rigid_body::set_linear_velocity(world, scene.towers[t][1], vec3f::make(0.0f, 1.0f, -2.5f));
    }
    if (step == 10) {
        for (uint32_t i = 0; i < 12; i++) fire(scene, {-22.0f, 0.5f, 8.0f + 1.0f * (float)i}, {240.0f, 0.0f, 0.0f});
        for (uint32_t i = 0; i < 8; i++) fire(scene, {-10.0f + 3.0f * (float)i, 1.0f, 20.0f}, {0.0f, 0.0f, 260.0f});
    }
    if (step == 12) {
        for (uint32_t i = 0; i < 6; i++) {
            fire(scene, {-30.0f, 6.0f + 0.5f * (float)i, -38.0f}, {300.0f, 0.0f, 0.0f});
            fire(scene, {-4.0f, 6.0f + 0.5f * (float)i, -38.0f}, {-300.0f, 0.0f, 0.0f});
        }
    }
    if (step == 70) {
        for (uint32_t i = 0; i < 10; i++) fire(scene, {-22.0f, 0.27f, -30.0f + 2.0f * (float)i}, {220.0f, 0.0f, 0.0f});
        for (uint32_t i = 0; i < 6; i++) fire(scene, {-22.0f, 0.27f, -9.0f + 1.0f * (float)i}, {220.0f, 0.0f, 0.0f});
    }
}

struct Trace {
    collections::Array<uint32_t> step_hashes;
    uint32_t ccd_bodies;
    uint32_t tower_splits;
    uint32_t sleeping_peak;
    uint32_t wakes;
    uint32_t islands_at_end;
    bool valid;
};

inline Trace run(const WorldSettings::Tasks &tasks) {
    Scene scene = make_scene(tasks);
    World &world = *scene.world_scene.world;
    Trace trace = {};
    trace.valid = true;
    uint32_t previous_sleeping = 0;
    for (uint32_t step = 0; step < STEP_COUNT; step++) {
        act(scene, step);
        const auto connected = [&](uint32_t t) {
            return bodies::get(world.bodies, scene.towers[t][0])->island.island == bodies::get(world.bodies, scene.towers[t][2])->island.island;
        };
        bool together[TOWER_COUNT];
        for (uint32_t t = 0; t < TOWER_COUNT; t++) together[t] = connected(t);
        step_world(world);
        for (uint32_t t = 0; t < TOWER_COUNT; t++) trace.tower_splits += together[t] && !connected(t);
        Hash hash;
        collide_scene::hash_world(hash, world);
        hash.word(world.islands.split_pending);
        collide_scene::hash_events(hash, world);
        hash.word(world.ccd.ccd_bodies.length);
        trace.ccd_bodies += world.ccd.ccd_bodies.length;
        hash.word(world.broadphase.next_tree_to_optimize);
        for (uint32_t i = 0; i < world.broadphase.trees.length; i++) {
            const QuadTree &tree = world.broadphase.trees[i];
            hash.word(tree.root_node);
            hash.word(tree.num_bodies_at_rebuild);
        }
        uint32_t sleeping = 0;
        for (uint32_t i = 0; i < world.bodies.pool.length; i++) {
            const RigidBody *body = world.bodies.pool[i];
            if (body == nullptr) continue;
            hash.word((uint32_t)body->broadphase_node);
            if (bodies::is_sleeping(*body) && body->motion_type == MotionType::DYNAMIC) sleeping++;
        }
        trace.step_hashes.push(hash.value);
        if (sleeping > trace.sleeping_peak) trace.sleeping_peak = sleeping;
        if (sleeping < previous_sleeping) trace.wakes += previous_sleeping - sleeping;
        previous_sleeping = sleeping;
        trace.valid = trace.valid && islands::validate(world);
    }
    for (uint32_t i = 0; i < world.islands.list.length; i++) trace.islands_at_end += world.islands.list[i].set_index != solver_set::NONE ? 1u : 0u;
    release_world_scene(scene.world_scene);
    return trace;
}

}  // namespace finish_scene
