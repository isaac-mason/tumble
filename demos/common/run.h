#pragma once

#include <algorithm>
#include <atomic>
#include <thread>

#include "simulation.h"
#include "tumble/tumble.h"
#include "tumble_thread_pool/thread_pool.h"

extern std::atomic<bool> running;
extern std::atomic<unsigned> controls;
Frame &next_frame();
void publish();

template <class Scene> void simulate() {
    using namespace tumble;
    using Clock = std::chrono::steady_clock;
    constexpr int WORKERS = 4;
    dispatch::init();
    ThreadPool *pool = thread_pool::create(WORKERS);
    WorldSettings settings{};
    thread_pool::use(settings.tasks, *pool);
    const auto moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    const auto fixed = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, moving, moving);
    world_settings::enable_collision(settings, moving, fixed);
    settings.ccd.linear_cast_threshold = 0.65f;

    uint32_t generation = 0, scene_id = 0;
    while (running) {
        World *world = world::create(settings);
        {
            Scene scene(*world, moving, fixed);
            ++scene_id;
            ++generation;
            auto next = Clock::now();
            while (running) {
                unsigned keys = controls.fetch_and(~PRESSED);
                if (keys & THREADS) {
                    auto &count = settings.tasks.worker_count;
                    count = count == 1 ? WORKERS : 1;
                    world::set_worker_count(*world, count);
                }
                if (keys & REBUILD) break;
                if (keys & CAMERA_CUT) ++generation;
                Frame &frame = next_frame();
                frame.time = next;
                frame.scene_id = scene_id;
                frame.generation = generation;
                const auto start = Clock::now();
                scene.step(keys & ~THREADS);
                frame.milliseconds = std::chrono::duration<float, std::milli>(Clock::now() - start).count();
                frame.workers = world->settings.tasks.worker_count;
                scene.snapshot(frame);
                publish();
                next = std::max(next + std::chrono::nanoseconds(16666667), Clock::now());
                std::this_thread::sleep_until(next);
            }
        }
        world::destroy(world);
    }
    thread_pool::destroy(pool);
}
