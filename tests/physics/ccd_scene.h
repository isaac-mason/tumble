#pragma once

#include "physics/collide_scene.h"
#include "tumble/physics/shapes/transformed.h"

namespace ccd_scene {

using collide_scene::Hash;

inline WorldScene make_scene(const WorldSettings::Tasks &tasks) {
    WorldScene scene = {};
    WorldSettings settings = make_world_test_settings(scene.moving, scene.not_moving);
    settings.tasks = tasks;
    settings.gravity_enabled = false;
    scene.world = world::create(settings);
    return scene;
}

inline BodyId fire(WorldScene &scene, float x, float y, float speed, Shape *shape = nullptr) {
    if (!shape) shape = sphere::create({.radius = 0.2f});
    RigidBodySettings settings = body_settings(shape, scene.moving, MotionType::DYNAMIC, {x, y, 0});
    settings.motion_quality = MotionQuality::LINEAR_CAST;
    settings.observes_contacts = true;
    BodyId id = rigid_body::create(*scene.world, settings);
    rigid_body::set_linear_velocity(*scene.world, id, vec3f::make(speed, 0, 0));
    return id;
}

inline void trace(Hash &hash, const World &world, BodyId id) {
    hash.vec3(rigid_body::get_center_of_mass_position(world, id));
    hash.vec3(rigid_body::get_linear_velocity(world, id));
    const auto begins = world::contact_begin_events(world);
    hash.word(begins.length);
    for (uint32_t i = 0; i < begins.length; i++) {
        const auto &event = begins[i];
        hash.word(event.body_id_a);
        hash.word(event.body_id_b);
        hash.word(event.sub_shape_id_a);
        hash.word(event.sub_shape_id_b);
        hash.word(event.contact_index);
    }
}

inline void approaching(TestCtx &ctx, Hash &hash, const WorldSettings::Tasks &tasks) {
    for (int reverse = 0; reverse < 2; reverse++) {
        WorldScene scene = make_scene(tasks);
        World &world = *scene.world;
        BodyId first = reverse ? fire(scene, 3, 0, -300) : fire(scene, -3, 0, 120);
        BodyId second = reverse ? fire(scene, -3, 0, 120) : fire(scene, 3, 0, -300);
        step_world(world);
        CHECK(ctx, world::contact_begin_events(world).length == 1);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, first)), -90, 0.2f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, second)), -90, 0.2f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, reverse ? second : first)), -1.4f, 0.025f);
        trace(hash, world, first);
        trace(hash, world, second);
        release_world_scene(scene);
    }
}

inline void offset(TestCtx &ctx, Hash &hash, const WorldSettings::Tasks &tasks) {
    float direct = 0;
    for (int child = 0; child < 2; child++) {
        WorldScene scene = make_scene(tasks);
        World &world = *scene.world;
        add_body(scene, sphere::create({.radius = 0.2f}), MotionType::STATIC, {0, 2, 0});
        Shape *shape = sphere::create({.radius = 0.2f});
        if (child) shape = transformed::create({.shape = shape, .position = vec3f::make(0, 2, 0)});
        BodyId id = fire(scene, -2, child ? 0 : 2, 300, shape);
        step_world(world);
        const float x = vec3f::x(rigid_body::get_center_of_mass_position(world, id));
        CHECK(ctx, world::contact_begin_events(world).length == 1);
        CHECK_NEAR(ctx, x, -0.4f, 0.025f);
        if (child) CHECK(ctx, x == direct);
        direct = x;
        trace(hash, world, id);
        release_world_scene(scene);
    }
}

inline void late_impact(TestCtx &ctx, Hash &hash, const WorldSettings::Tasks &tasks) {
    float speed = 0, travel = 0;
    for (int frame = 29; frame <= 31; frame++) {
        WorldScene scene = make_scene(tasks);
        World &world = *scene.world;
        BodyId target = add_body(scene, sphere::create({.radius = 0.2f}), MotionType::DYNAMIC, {0, 0, 0});
        for (int i = 1; i < frame; i++) step_world(world);
        CHECK(ctx, rigid_body::is_sleeping(world, target) == (frame == 31));
        fire(scene, -2, 0, 300);
        BodyActivationRecorder recorder = {};
        body_activation::init_recorder(recorder);
        world::set_body_activation_listener(world, &recorder.listener);
        step_world(world);
        CHECK(ctx, !rigid_body::is_sleeping(world, target));
        CHECK(ctx, recorder.events.length == (frame == 31 ? 1u : 0u));
        if (recorder.events.length) CHECK(ctx, recorder.events[0].body_id == target && recorder.events[0].activated);
        CHECK(ctx, bodies::sim(world.bodies, *bodies::get(world.bodies, target)).motion.sleep_test_timer == 0);
        const float vx = vec3f::x(rigid_body::get_linear_velocity(world, target));
        CHECK_NEAR(ctx, vx, 150, 0.2f);
        trace(hash, world, target);
        step_world(world);
        const float x = vec3f::x(rigid_body::get_position(world, target));
        CHECK(ctx, x > 2.4f);
        if (frame > 29) CHECK(ctx, vx == speed && x == travel);
        speed = vx;
        travel = x;
        trace(hash, world, target);
        release_world_scene(scene);
    }
}

enum Policy { NONE, PASS, REJECT_PAIR, REJECT_MANIFOLD, SENSOR };

struct Listener : ContactListener {
    Policy policy;
    BodyId near;
    uint32_t near_pairs;
    collections::Array<BodyId> added;
};

inline void obstacles(TestCtx &ctx, Hash &hash, const WorldSettings::Tasks &tasks, Policy policy, bool reverse, bool overlapping) {
    WorldScene scene = make_scene(tasks);
    World &world = *scene.world;
    auto wall = [&](float x) {
        return add_body(scene, box::create({.half_extents = vec3f::make(0.1f, 40, 1)}), MotionType::STATIC, {x, 0, 0});
    };
    BodyId first = wall(reverse ? 2 : 0);
    BodyId second = wall(reverse ? 0 : 2);
    const BodyId near = reverse ? second : first, far = reverse ? first : second;
    Listener listener = {};
    listener.policy = policy;
    listener.near = near;
    listener.on_body_pair_validate = [](ContactListener &self, const PairEvent &pair) {
        Listener &l = static_cast<Listener &>(self);
        if (pair.body_id_a != l.near) return true;
        l.near_pairs++;
        return l.policy != REJECT_PAIR;
    };
    listener.on_contact_validate = [](ContactListener &self, const ContactEvent &event) {
        Listener &l = static_cast<Listener &>(self);
        return l.policy != REJECT_MANIFOLD || event.body_id_a != l.near;
    };
    listener.on_contact_added = [](ContactListener &self, const ContactEvent &event, ContactSettings &settings) {
        Listener &l = static_cast<Listener &>(self);
        l.added.push(event.body_id_a);
        if (l.policy == SENSOR && event.body_id_a == l.near) {
            settings.is_sensor = true;
            settings.inv_mass_scale_2 = 0;
        }
    };
    if (policy != NONE) world::set_contact_listener(world, &listener);
    BodyId bullets[29];
    const uint32_t count = overlapping ? 1 : 29;
    for (uint32_t i = 0; i < count; i++) bullets[i] = fire(scene, overlapping ? -0.29f : -2, (float)i, 300);
    step_world(world);
    const auto begins = world::contact_begin_events(world);
    const bool blocks = policy == NONE || policy == PASS;
    const uint32_t stride = policy == SENSOR ? 2 : 1;
    CHECK(ctx, begins.length == stride * count);
    CHECK(ctx, listener.near_pairs == (policy == NONE ? 0 : count));
    CHECK(ctx, listener.added.length == (policy == NONE ? 0 : begins.length));
    for (uint32_t i = 0; i < count; i++) {
        BodyId id = bullets[i];
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, id)), blocks ? -0.3f : 1.7f, 0.025f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, id)), 0, 0.1f);
        BodyContactData data[2];
        CHECK(ctx, rigid_body::get_contact_data(data, 2, world, id) == 0);
        if (policy == REJECT_PAIR || policy == REJECT_MANIFOLD) CHECK(ctx, pair_contact_count(world, near, id) == 0);
        for (uint32_t j = 0; j < stride; j++) {
            const uint32_t k = j * count + i;
            const BodyId obstacle = blocks || (policy == SENSOR && j == 0) ? near : far;
            CHECK(ctx, k < begins.length && begins[k].body_id_a == obstacle);
            uint32_t matches = 0;
            for (uint32_t n = 0; n < begins.length; n++) matches += begins[n].body_id_a == obstacle && begins[n].body_id_b == id;
            CHECK(ctx, matches == 1);
            if (policy != NONE) CHECK(ctx, k < listener.added.length && listener.added[k] == obstacle);
        }
        trace(hash, world, id);
    }
    release_world_scene(scene);
}

inline void unblocked(TestCtx &ctx, Hash &hash, const WorldSettings::Tasks &tasks, Policy policy) {
    WorldScene scene = make_scene(tasks);
    World &world = *scene.world;
    BodyId wall = add_body(scene, box::create({.half_extents = vec3f::make(0.1f, 1, 1)}), MotionType::STATIC, {0, 0, 0});
    BodyId bullet = fire(scene, -2, 0, 300);
    ContactListener listener = {};
    if (policy == REJECT_PAIR) listener.on_body_pair_validate = [](ContactListener &, const PairEvent &) { return false; };
    if (policy == REJECT_MANIFOLD) listener.on_contact_validate = [](ContactListener &, const ContactEvent &) { return false; };
    if (policy == SENSOR) listener.on_contact_added = [](ContactListener &, const ContactEvent &, ContactSettings &s) { s.is_sensor = true; };
    world::set_contact_listener(world, &listener);
    step_world(world);
    const CCD::Body &body = world.ccd.ccd_bodies[0];
    CHECK(ctx, body.fraction == 1 && body.fraction_plus_slop == 1 && body.hit_body_index == ~0u);
    CHECK(ctx, vec3f::x(rigid_body::get_position(world, bullet)) > 2.9f);
    CHECK(ctx, world::contact_begin_events(world).length == (policy == SENSOR ? 1u : 0u));
    BodyContactData data;
    CHECK(ctx, rigid_body::get_contact_data(&data, 1, world, wall) == 0);
    CHECK(ctx, rigid_body::get_contact_data(&data, 1, world, bullet) == 0);
    trace(hash, world, bullet);
    step_world(world);
    CHECK(ctx, world::contact_end_events(world).length == (policy == SENSOR ? 1u : 0u));
    release_world_scene(scene);
}

inline uint32_t run(TestCtx &ctx, const WorldSettings::Tasks &tasks) {
    dispatch::init();
    Hash hash;
    approaching(ctx, hash, tasks);
    offset(ctx, hash, tasks);
    late_impact(ctx, hash, tasks);
    const Policy policies[] = {NONE, PASS, REJECT_PAIR, REJECT_MANIFOLD, SENSOR};
    for (Policy policy : policies) {
        obstacles(ctx, hash, tasks, policy, false, false);
        obstacles(ctx, hash, tasks, policy, true, false);
        if (policy != NONE && policy != PASS) unblocked(ctx, hash, tasks, policy);
    }
    obstacles(ctx, hash, tasks, REJECT_PAIR, false, true);
    return hash.value;
}

}  // namespace ccd_scene
