#include <stdio.h>

#include <mutex>
#include <thread>

#include "tumble/tumble.h"
#include "tumble_thread_pool/thread_pool.h"

using namespace tumble;

static constexpr int CRATES = 64;
static constexpr int READERS = 4;

static World *make_crates(BodyId (&ids)[CRATES], const WorldSettings &base, Shape *ground_shape, Shape *crate_shape) {
    WorldSettings settings = base;
    const uint32_t moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    const uint32_t not_moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, moving, moving);
    world_settings::enable_collision(settings, moving, not_moving);
    World *world = world::create(settings);
    rigid_body::create(*world, {
        .shape = ground_shape,
        .object_layer = not_moving,
        .motion_type = MotionType::STATIC,
        .position = vec3f::make(0.0f, -0.5f, 0.0f),
    });
    for (int i = 0; i < CRATES; i++) {
        ids[i] = rigid_body::create(*world, {
            .shape = crate_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make((float)(i % 8) - 3.5f, 0.5f + 1.1f * (float)(i / 8), 0.0f),
        });
    }
    return world;
}

/* SNIPPET_START: mutex */
/** one lock: the step takes it, and so does every thread that reads or writes the world */
struct SharedWorld {
    World *world;
    std::mutex lock;
};

void step_shared(SharedWorld &shared, float delta_time) {
    std::lock_guard<std::mutex> guard(shared.lock);
    world::step(*shared.world, delta_time);
}

bool ray_hits_shared(SharedWorld &shared, const Rayf &ray) {
    std::lock_guard<std::mutex> guard(shared.lock);
    Filter filter = filter::create(shared.world->settings.layers);
    CastRayCollector collector = cast_ray::create_collector(CollectorKind::ANY);
    query::cast_ray(*shared.world, collector, cast_ray::default_settings(), ray, filter);
    return collector.has_hit;
}
/* SNIPPET_END: mutex */

int main() {
    dispatch::init();
    Ref<Shape> ground_shape = box::create({.half_extents = vec3f::make(20.0f, 0.5f, 20.0f)});
    Ref<Shape> crate_shape = box::create({.half_extents = vec3f::splat(0.5f)});

    /* HIDE_START */
    BodyId serial_ids[CRATES];
    World *serial = make_crates(serial_ids, world_settings::create(), ground_shape, crate_shape);
    /* HIDE_END */
    /* SNIPPET_START: pool */
    // four threads per step: the one that calls world::step and three of the pool's
    ThreadPool *pool = thread_pool::create(4);
    WorldSettings settings = world_settings::create();
    thread_pool::use(settings.tasks, *pool);
    BodyId ids[CRATES];
    World *world = make_crates(ids, settings, ground_shape, crate_shape);
    for (int i = 0; i < 120; i++) world::step(*world, 1.0f / 60.0f);
    /* SNIPPET_END: pool */
    /* HIDE_START */
    for (int i = 0; i < 120; i++) world::step(*serial, 1.0f / 60.0f);
    for (int i = 0; i < CRATES; i++) {
        const Vec3f a = rigid_body::get_position(*world, ids[i]);
        const Vec3f b = rigid_body::get_position(*serial, serial_ids[i]);
        if (vec3f::x(a) != vec3f::x(b) || vec3f::y(a) != vec3f::y(b) || vec3f::z(a) != vec3f::z(b)) return 1;
    }
    /* HIDE_END */

    /* SNIPPET_START: readers */
    // between steps, any number of threads may query the world at once
    int hits[READERS] = {};
    std::thread readers[READERS];
    for (int r = 0; r < READERS; r++) {
        readers[r] = std::thread([world, r, &hits] {
            Filter filter = filter::create(world->settings.layers);
            for (int i = 0; i < 16; i++) {
                const Vec3f origin = vec3f::make((float)i * 0.5f - 4.0f, 20.0f, (float)r * 0.1f);
            const Rayf ray = {origin, vec3f::make(0.0f, -1.0f, 0.0f), 40.0f};
                CastRayCollector collector = cast_ray::create_collector(CollectorKind::CLOSEST);
                query::cast_ray(*world, collector, cast_ray::default_settings(), ray, filter);
                hits[r] += collector.has_hit;
            }
        });
    }
    for (std::thread &reader : readers) reader.join();
    /* SNIPPET_END: readers */
    /* HIDE_START */
    for (int r = 0; r < READERS; r++) {
        if (hits[r] != 16) return 1;
    }
    SharedWorld shared = {world, {}};
    step_shared(shared, 1.0f / 60.0f);
    if (!ray_hits_shared(shared, {vec3f::make(0.0f, 20.0f, 0.0f), vec3f::make(0.0f, -1.0f, 0.0f), 40.0f})) return 1;
    printf("%d readers, %d hits each\n", READERS, hits[0]);
    world::destroy(serial);
    /* HIDE_END */

    /* SNIPPET_START: pool-free */
    // the pool outlives every world stepped over it
    world::destroy(world);
    thread_pool::destroy(pool);
    /* SNIPPET_END: pool-free */
    return 0;
}
