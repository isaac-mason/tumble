#pragma once

#include "physics/collide_scene.h"

namespace pairs_scene {

using collide_scene::Hash;

inline constexpr uint32_t STEP_COUNT = 170;
inline constexpr uint32_t COLUMNS = 10;
inline constexpr uint32_t ROWS = 10;
inline constexpr uint32_t LEVELS = 11;
inline constexpr uint32_t BODY_COUNT = COLUMNS * ROWS * LEVELS;

struct Layers {
    uint32_t walkers;
    uint32_t drifters;
    uint32_t ground;
    uint32_t platforms;
};

struct Scene {
    World *world;
    Layers layers;
    BodyId lattice[BODY_COUNT];
    BodyId platform;
};

inline WorldSettings make_settings(Layers &layers, const WorldSettings::Tasks &tasks) {
    WorldSettings settings = world_settings::create();
    settings.tasks = tasks;
    layers.walkers = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    layers.drifters = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    layers.ground = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    layers.platforms = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, layers.walkers, layers.walkers);
    world_settings::enable_collision(settings, layers.walkers, layers.drifters);
    world_settings::enable_collision(settings, layers.drifters, layers.drifters);
    world_settings::enable_collision(settings, layers.walkers, layers.ground);
    world_settings::enable_collision(settings, layers.drifters, layers.ground);
    world_settings::enable_collision(settings, layers.walkers, layers.platforms);
    world_settings::enable_collision(settings, layers.drifters, layers.platforms);
    return settings;
}

inline BodyId add_body(Scene &scene, Shape *shape, uint32_t layer, MotionType motion_type, const Float3 &position, bool sleepy, bool observes) {
    RigidBodySettings settings = body_settings(shape, layer, motion_type, position);
    settings.allow_sleeping = sleepy;
    settings.observes_contacts = observes;
    return rigid_body::create(*scene.world, settings);
}

inline Float3 lattice_position(uint32_t i) {
    const uint32_t column = i % COLUMNS;
    const uint32_t row = (i / COLUMNS) % ROWS;
    const uint32_t level = i / (COLUMNS * ROWS);
    return {0.95f * (float)column - 4.3f + 0.03f * (float)(level % 3), 0.5f + 0.97f * (float)level, 0.95f * (float)row - 4.3f - 0.02f * (float)(level % 2)};
}

inline Scene make_scene(const WorldSettings::Tasks &tasks) {
    Scene scene = {};
    WorldSettings settings = make_settings(scene.layers, tasks);
    scene.world = world::create(settings);
    scene.world->pairs.discover_min_moved = 24;
    scene.world->pairs.records_min_range = 96;
    scene.world->pairs.sweep_min_range = 384;

    add_body(scene, box::create({.half_extents = vec3f::make(30.0f, 0.5f, 30.0f)}), scene.layers.ground, MotionType::STATIC, {0.0f, -0.5f, 0.0f}, true, false);
    add_body(scene, box::create({.half_extents = vec3f::make(6.0f, 1.5f, 0.3f)}), scene.layers.ground, MotionType::STATIC, {0.0f, 1.0f, -5.8f}, true, false);
    add_body(scene, box::create({.half_extents = vec3f::make(6.0f, 1.5f, 0.3f)}), scene.layers.ground, MotionType::STATIC, {0.0f, 1.0f, 5.8f}, true, false);
    add_body(scene, box::create({.half_extents = vec3f::make(0.3f, 1.5f, 6.0f)}), scene.layers.ground, MotionType::STATIC, {-5.8f, 1.0f, 0.0f}, true, false);
    add_body(scene, box::create({.half_extents = vec3f::make(0.3f, 1.5f, 6.0f)}), scene.layers.ground, MotionType::STATIC, {5.8f, 1.0f, 0.0f}, true, false);

    Shape *crate = box::create({.half_extents = vec3f::make(0.42f, 0.4f, 0.41f)});
    Shape *ball = sphere::create({.radius = 0.43f});
    Shape *rod = capsule::create({.half_height_of_cylinder = 0.2f, .radius = 0.3f});
    for (uint32_t i = 0; i < BODY_COUNT; i++) {
        Shape *shape = i % 7 == 0 ? ball : i % 11 == 0 ? rod : crate;
        const uint32_t layer = i % 3 == 0 ? scene.layers.drifters : scene.layers.walkers;
        scene.lattice[i] = add_body(scene, shape, layer, MotionType::DYNAMIC, lattice_position(i), i % 5 != 0, i % 3 != 0);
    }
    scene.platform = add_body(scene, box::create({.half_extents = vec3f::make(1.5f, 0.2f, 1.5f)}), scene.layers.platforms, MotionType::KINEMATIC,
                              {-9.0f, 1.2f, 0.0f}, false, false);
    return scene;
}

inline void act(Scene &scene, uint32_t step) {
    World &world = *scene.world;
    if (step == 40) {
        for (uint32_t i = 3; i < BODY_COUNT; i += 17) rigid_body::set_linear_velocity(world, scene.lattice[i], vec3f::make(0.0f, 7.0f, 0.5f));
    }
    if (step >= 55 && step < 130) {
        const float t = 0.12f * (float)(step - 55);
        rigid_body::move_kinematic(world, scene.platform, vec3f::make(-9.0f + t, 1.2f + 0.002f * (float)step, 0.4f * scalar::sin(0.2f * (float)step)), quatf::identity(), WORLD_TEST_DELTA_TIME);
    }
    if (step == 70) add_body(scene, box::create({.half_extents = vec3f::make(1.2f, 0.5f, 1.2f)}), scene.layers.ground, MotionType::STATIC, {-1.5f, 1.0f, 2.0f}, true, false);
    if (step == 90) {
        for (uint32_t i = 1; i < BODY_COUNT; i += 29) rigid_body::set_transform(world, scene.lattice[i], vec3f::make(14.0f + 0.01f * (float)i, 3.0f, -14.0f), quatf::identity(), true);
        for (uint32_t i = 2; i < BODY_COUNT; i += 41) rigid_body::remove(world, scene.lattice[i]);
    }
    if (step == 96) {
        Shape *ball = sphere::create({.radius = 0.4f});
        for (uint32_t i = 0; i < 40; i++) {
            const Float3 position = {0.8f * (float)(i % 8) - 3.0f, 8.0f + 0.9f * (float)(i / 8), 0.8f * (float)(i % 5) - 2.0f};
            add_body(scene, ball, i % 2 == 0 ? scene.layers.walkers : scene.layers.drifters, MotionType::DYNAMIC, position, true, true);
        }
    }
    if (step == 105) {
        for (uint32_t i = 6; i < BODY_COUNT; i += 37) {
            if (rigid_body::is_valid(world, scene.lattice[i])) rigid_body::set_object_layer(world, scene.lattice[i], scene.layers.drifters);
        }
    }
    if (step == 140) {
        for (uint32_t i = 0; i < BODY_COUNT; i += 53) {
            if (rigid_body::is_valid(world, scene.lattice[i])) rigid_body::add_impulse(world, scene.lattice[i], vec3f::make(0.0f, 4.0f, -1.0f));
        }
    }
}

struct Trace {
    collections::Array<uint32_t> step_hashes;
    uint32_t begins_seen;
    uint32_t ends_seen;
    uint32_t contacts_peak;
    uint32_t sleeping_peak;
    uint32_t wakes;
    uint32_t moved_peak;
    bool found_on_a_later_worker;
    bool swept_on_a_later_worker;
    bool valid;
};

inline Trace run(const WorldSettings::Tasks &tasks) {
    Scene scene = make_scene(tasks);
    World &world = *scene.world;
    Trace trace = {};
    trace.valid = true;
    uint32_t previous_sleeping = 0;
    for (uint32_t step = 0; step < STEP_COUNT; step++) {
        act(scene, step);
        trace.moved_peak = trace.moved_peak > world.pairs.moved.length ? trace.moved_peak : world.pairs.moved.length;
        step_world(world);
        Hash hash;
        collide_scene::hash_world(hash, world);
        collide_scene::hash_events(hash, world);
        hash.word(world.pairs.colliding_pairs.length);
        trace.step_hashes.push(hash.value);
        trace.begins_seen += world::contact_begin_events(world).length;
        trace.ends_seen += world::contact_end_events(world).length;
        trace.contacts_peak = trace.contacts_peak > world.contacts.contact_count ? trace.contacts_peak : world.contacts.contact_count;
        uint32_t sleeping = 0;
        for (uint32_t i = 0; i < world.bodies.pool.length; i++) {
            const RigidBody *body = world.bodies.pool[i];
            if (body != nullptr && bodies::is_sleeping(*body) && body->motion_type == MotionType::DYNAMIC) sleeping++;
        }
        if (sleeping > trace.sleeping_peak) trace.sleeping_peak = sleeping;
        if (sleeping < previous_sleeping) trace.wakes += previous_sleeping - sleeping;
        previous_sleeping = sleeping;
        trace.valid = trace.valid && islands::validate(world);
    }
    for (uint32_t w = 1; w < world.workers.length; w++) {
        trace.found_on_a_later_worker = trace.found_on_a_later_worker || world.workers[w].pairs.found.capacity != 0;
        trace.swept_on_a_later_worker = trace.swept_on_a_later_worker || world.workers[w].pairs.emitted.capacity != 0;
    }
    world::destroy(scene.world);
    return trace;
}

}  // namespace pairs_scene
