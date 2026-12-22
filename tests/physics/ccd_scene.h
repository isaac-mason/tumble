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

inline void approaching_outside_each_others_cast(TestCtx &ctx, Hash &hash, const WorldSettings::Tasks &tasks) {
    for (int reverse = 0; reverse < 2; reverse++) {
        WorldScene scene = make_scene(tasks);
        World &world = *scene.world;
        BodyId first = reverse ? fire(scene, 3, 0, -300) : fire(scene, -3, 0, 120);
        BodyId second = reverse ? fire(scene, -3, 0, 120) : fire(scene, 3, 0, -300);
        step_world(world);
        CHECK(ctx, world::contact_begin_events(world).length == 0);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, first)), reverse ? -299.75f : 119.90f, 0.01f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, second)), reverse ? 119.90f : -299.75f, 0.01f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, reverse ? second : first)), -1.0f, 0.002f);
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
    uint32_t cast_pairs;
    uint32_t cast_points;
    struct Added {
        BodyId obstacle;
        int32_t index;
    };
    collections::Array<Added> added;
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
        if (pair.contact_index == contacts::INVALID_CONTACT_KEY) __atomic_fetch_add(&l.cast_pairs, 1u, __ATOMIC_RELAXED);
        if (pair.body_id_a != l.near) return true;
        __atomic_fetch_add(&l.near_pairs, 1u, __ATOMIC_RELAXED);
        return l.policy != REJECT_PAIR;
    };
    listener.on_contact_validate = [](ContactListener &self, const ContactEvent &event) {
        Listener &l = static_cast<Listener &>(self);
        if (event.contact_index == contacts::INVALID_CONTACT_KEY) __atomic_fetch_add(&l.cast_points, 1u, __ATOMIC_RELAXED);
        return l.policy != REJECT_MANIFOLD || event.body_id_a != l.near;
    };
    listener.on_contact_added = [](ContactListener &self, const ContactEvent &event, ContactSettings &settings) {
        Listener &l = static_cast<Listener &>(self);
        l.added.push({event.body_id_a, event.contact_index});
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
    const bool sensor_cancels_cast = policy == SENSOR;
    CHECK(ctx, begins.length == count);
    CHECK(ctx, listener.near_pairs == (policy == NONE ? 0 : count));
    CHECK(ctx, listener.added.length == (policy == NONE ? 0 : begins.length));
    if (!overlapping) {
        CHECK(ctx, world.contacts.contact_count == count);
        if (tasks.worker_count > 1) CHECK(ctx, world.ccd_outputs.blocks.length > 1);
    }
    if (policy != NONE && !overlapping) {
        const bool rejected = policy == REJECT_PAIR || policy == REJECT_MANIFOLD;
        CHECK(ctx, listener.cast_pairs == (rejected ? 2 * count : count));
        CHECK(ctx, listener.cast_points == (policy == REJECT_MANIFOLD ? 2 * count : count));
    } else if (overlapping) {
        CHECK(ctx, listener.cast_pairs >= count);
        CHECK(ctx, listener.cast_points >= count);
    }
    for (uint32_t i = 0; i < count; i++) {
        BodyId id = bullets[i];
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_position(world, id)), sensor_cancels_cast ? 3.0f : blocks ? -0.3f : 1.7f, 0.025f);
        CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(world, id)), sensor_cancels_cast ? 299.75f : 0.0f, 0.1f);
        BodyContactData data[2];
        CHECK(ctx, rigid_body::get_contact_data(data, 2, world, id) == 0);
        if (policy == REJECT_PAIR || policy == REJECT_MANIFOLD) CHECK(ctx, pair_contact_count(world, near, id) == 0);
        const BodyId obstacle = blocks || sensor_cancels_cast ? near : far;
        CHECK(ctx, i < begins.length && begins[i].body_id_a == obstacle && begins[i].body_id_b == id);
        if (policy != NONE) {
            CHECK(ctx, i < listener.added.length && listener.added[i].obstacle == obstacle);
            CHECK(ctx, i < listener.added.length && i < begins.length && listener.added[i].index >= 0 &&
                       listener.added[i].index == begins[i].contact_index);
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
    CHECK(ctx, (policy == SENSOR ? body.fraction < 1 : body.fraction == 1) && body.fraction_plus_slop == 1 && body.hit_body_index == ~0u);
    CHECK(ctx, vec3f::x(rigid_body::get_position(world, bullet)) > 2.9f);
    CHECK(ctx, world::contact_begin_events(world).length == (policy == SENSOR ? 1u : 0u));
    CHECK(ctx, world.contacts.contact_count == (policy == SENSOR ? 1u : 0u));
    BodyContactData data;
    CHECK(ctx, rigid_body::get_contact_data(&data, 1, world, wall) == 0);
    CHECK(ctx, rigid_body::get_contact_data(&data, 1, world, bullet) == 0);
    trace(hash, world, bullet);
    step_world(world);
    CHECK(ctx, world::contact_end_events(world).length == (policy == SENSOR ? 1u : 0u));
    release_world_scene(scene);
}

inline BodyId blade(WorldScene &scene, Shape *shape, Float3 position, MotionQuality quality = MotionQuality::LINEAR_ANGULAR_CAST,
                    Quatf rotation = quatf::identity(), Vec3f spin = vec3f::make(0, 0, 30)) {
    RigidBodySettings settings = body_settings(shape, scene.moving, MotionType::DYNAMIC, position);
    settings.motion_quality = quality;
    settings.quaternion = rotation;
    settings.angular_damping = settings.linear_damping = settings.gravity_factor = 0;
    settings.observes_contacts = true;
    const BodyId id = rigid_body::create(*scene.world, settings);
    rigid_body::set_angular_velocity(*scene.world, id, spin);
    return id;
}

inline Shape *rod() {
    return box::create({.half_extents = vec3f::make(2, 0.025f, 0.025f)});
}

inline void spinning_blades(TestCtx &ctx, Hash &hash, const WorldSettings::Tasks &tasks, Policy policy) {
    WorldScene scene = make_scene(tasks);
    World &world = *scene.world;
    ContactListener listener = {};
    if (policy == SENSOR) listener.on_contact_added = [](ContactListener &, const ContactEvent &, ContactSettings &s) { s.is_sensor = true; };
    if (policy == REJECT_MANIFOLD) listener.on_contact_validate = [](ContactListener &, const ContactEvent &) { return false; };
    if (policy == REJECT_PAIR) listener.on_body_pair_validate = [](ContactListener &, const PairEvent &) { return false; };
    if (policy != NONE) world::set_contact_listener(world, &listener);
    BodyId blades[32];
    for (uint32_t i = 0; i < 32; i++) {
        const float z = 2.0f * (float)i;
        blades[i] = blade(scene, rod(), {0, 0.6f, z});
        add_body(scene, box::create({.half_extents = vec3f::make(0.15f, 0.5f, 0.2f)}), MotionType::STATIC, {-1.8f, -0.5f, z});
    }
    step_world(world);
    const bool blocked = policy == NONE || policy == PASS;
    CHECK(ctx, world::contact_begin_events(world).length == (blocked || policy == SENSOR ? 32u : 0u));
    CHECK(ctx, world.ccd.paths.length == 32);
    for (uint32_t i = 0; i < world.ccd.paths.length; i++) {
        const auto &cast = world.ccd.ccd_bodies[i];
        CHECK(ctx, world.ccd.results[i].tests == 1 && world.ccd.results[i].failed == 0);
        CHECK(ctx, (cast.fraction_plus_slop < 1.0f) == blocked);
        CHECK(ctx, (cast.fraction < 1.0f) == (blocked || policy == SENSOR));
        trace(hash, world, blades[i]);
        hash.real(cast.fraction);
        hash.quat(rigid_body::get_quaternion(world, blades[i]));
        hash.vec3(rigid_body::get_angular_velocity(world, blades[i]));
    }
    release_world_scene(scene);
}

inline uint32_t run(TestCtx &ctx, const WorldSettings::Tasks &tasks) {
    dispatch::init();
    Hash hash;
    approaching_outside_each_others_cast(ctx, hash, tasks);
    offset(ctx, hash, tasks);
    late_impact(ctx, hash, tasks);
    const Policy policies[] = {NONE, PASS, REJECT_PAIR, REJECT_MANIFOLD, SENSOR};
    for (Policy policy : policies) {
        spinning_blades(ctx, hash, tasks, policy);
        obstacles(ctx, hash, tasks, policy, false, false);
        obstacles(ctx, hash, tasks, policy, true, false);
        if (policy != NONE && policy != PASS) unblocked(ctx, hash, tasks, policy);
    }
    obstacles(ctx, hash, tasks, REJECT_PAIR, false, true);
    return hash.value;
}

}  // namespace ccd_scene
