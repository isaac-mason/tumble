#include "simulation.h"

#include <atomic>
#include <chrono>
#include <thread>

#include "store.h"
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

static std::atomic<unsigned> controls;

void control(unsigned key, bool down) {
    if (down) controls.fetch_or(key);
    else controls.fetch_and(~key);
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
    settings.ccd.linear_cast_threshold = 0.65f;

    int back = 1;
    auto next = Clock::now();
    while (running) {
        World *world = world::create(settings);
        {
            Store store(*world, moving, fixed);
            while (running) {
                unsigned keys = controls.fetch_and(~(RESET | RESTOCK | THREADS));
                if (keys & THREADS) {
                    auto &count = settings.tasks.worker_count;
                    count = count == 1 ? WORKERS : 1;
                    world::set_worker_count(*world, count);
                }
                if (keys & RESTOCK) break;
                Frame &frame = frames[back];
                const auto start = Clock::now();
                store.drive(keys & ~(THREADS | RESTOCK));
                world::step(*world, STEP);
                store.collapse_displays();
                frame.milliseconds = std::chrono::duration<float, std::milli>(Clock::now() - start).count();
                frame.workers = world->settings.tasks.worker_count;
                store.snapshot(frame);
                back = pending.exchange(back | READY) & ~READY;
                next = std::max(next + std::chrono::nanoseconds(16666667), Clock::now());
                std::this_thread::sleep_until(next);
            }
        }
        world::destroy(world);
    }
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
