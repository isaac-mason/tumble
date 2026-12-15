#include "store.h"
#include "tumble_thread_pool/thread_pool.h"

#include <algorithm>
#include <atomic>
#include <thread>

using namespace tumble;
using Clock = std::chrono::steady_clock;

static constexpr int WORKERS = 4;
static constexpr auto interval =
    std::chrono::round<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / steps_per_second));
static std::atomic<bool> running;
static std::thread simulation;
static std::atomic<unsigned> controls;

void control(unsigned key, bool down) {
    if (down) controls.fetch_or(key);
    else controls.fetch_and(~key);
}

static void run_store(Store &store, uint32_t &generation, uint32_t restock) {
    World &world = store.world;
    auto next = Clock::now();
    while (running) {
        unsigned keys = controls.fetch_and(~(RESET | RESTOCK | THREADS));
        if (keys & THREADS) world::set_worker_count(world, world.settings.tasks.worker_count == 1 ? WORKERS : 1);
        if (keys & RESTOCK) return;
        if (keys & RESET) ++generation;

        const auto start = Clock::now();
        store.drive(keys & ~THREADS);
        world::step(world, STEP);
        store.collapse_displays();
        const auto elapsed = Clock::now() - start;

        Frame &frame = writable_frame();
        frame.time = next;
        frame.generation = generation;
        frame.store = restock;
        frame.milliseconds = std::chrono::duration<float, std::milli>(elapsed).count();
        frame.workers = world.settings.tasks.worker_count;
        store.record_impacts();
        store.snapshot(frame);
        publish_frame();

        next = std::max(next + interval, Clock::now());
        std::this_thread::sleep_until(next);
    }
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

    uint32_t generation = 0, restocks = 0;
    while (running) {
        World *world = world::create(settings);
        {
            Store store(*world, moving, fixed);
            ++generation;
            run_store(store, generation, ++restocks);
        }
        settings.tasks.worker_count = world->settings.tasks.worker_count;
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
