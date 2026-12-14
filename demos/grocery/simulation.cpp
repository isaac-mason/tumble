#include "simulation.h"

#include <atomic>
#include <chrono>
#include <thread>

#include "tumble/tumble.h"
#include "tumble_thread_pool/thread_pool.h"

using namespace tumble;
using Clock = std::chrono::steady_clock;

static constexpr int WORKERS = 4;
static constexpr int READY = 4;
static Frame frames[3];
static std::atomic<int> pending{2};
static std::atomic<bool> running;
static std::thread simulation;

const Frame &latest_frame() {
    static int front = 0;
    if (pending.load() & READY) front = pending.exchange(front) & ~READY;
    return frames[front];
}

static void simulate() {
    dispatch::init();
    ThreadPool *pool = thread_pool::create(WORKERS);
    WorldSettings settings{};
    thread_pool::use(settings.tasks, *pool);
    const auto moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    const auto fixed = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, moving, moving);
    world_settings::enable_collision(settings, moving, fixed);
    World *world = world::create(settings);
    Ref<Shape> ground = box::create({.half_extents = vec3f::make(50, 0.5f, 50)});
    rigid_body::create(*world, {.shape = ground, .object_layer = fixed, .motion_type = MotionType::STATIC,
                                .position = vec3f::make(0, -0.5f, 0)});
    Ref<Shape> cube = box::create({.half_extents = vec3f::splat(0.5f)});
    BodyId bodies[1000];
    for (int i = 0; i < 1000; ++i) {
        bodies[i] = rigid_body::create(*world, {.shape = cube, .object_layer = moving, .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(i % 10 * 1.05f - 5, 2 + i / 100 * 1.25f, i / 10 % 10 * 1.05f - 5)});
    }

    int back = 1;
    auto next = Clock::now();
    while (running) {
        Frame &frame = frames[back];
        const auto start = Clock::now();
        world::step(*world, 1.0f / 60);
        frame.milliseconds = std::chrono::duration<float, std::milli>(Clock::now() - start).count();
        frame.workers = world->settings.tasks.worker_count;
        frame.count = 0;
        for (BodyId body : bodies) {
            Instance &item = frame.instances[frame.count++];
            vec3f::store(item.position, rigid_body::get_position(*world, body));
            quatf::store(item.rotation, rigid_body::get_quaternion(*world, body));
            item.size = {1, 1, 1};
            item.color = 0xff56abff;
        }
        back = pending.exchange(back | READY) & ~READY;
        next = std::max(next + std::chrono::nanoseconds(16666667), Clock::now());
        std::this_thread::sleep_until(next);
    }
    world::destroy(world);
    thread_pool::destroy(pool);
}

void start_simulation() {
    running = true;
    simulation = std::thread(simulate);
}

void stop_simulation() {
    running = false;
#ifndef __EMSCRIPTEN__
    simulation.join();
#endif
}
