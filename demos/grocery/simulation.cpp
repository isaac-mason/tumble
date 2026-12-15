#include "simulation.h"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <chrono>
#include <thread>

#include "store.h"
#include "samples/app/vec.h"
#include "tumble_thread_pool/thread_pool.h"

using namespace tumble;
using Clock = std::chrono::steady_clock;

static constexpr int WORKERS = 4;
static constexpr int READY = 8;
static Frame frames[5];
static std::atomic<int> pending{2};
static std::atomic<bool> running;
static std::thread simulation;

Instance Playback::pose(int index) const {
    const Instance &a = from.instances[index];
    const Instance &b = to.instances[index];
    if (fraction >= 1 || std::memcmp(&a, &b, sizeof(Instance)) == 0) return b;
    Instance item = b;
    item.position = vec::lerp(a.position, b.position, fraction);
    item.rotation = vec::quat_slerp(a.rotation, b.rotation, fraction);
    return item;
}

Playback playback() {
    static int oldest = 4, previous = 3, latest = 0;
    if (pending.load() & READY) {
        int acquired = pending.exchange(oldest) & ~READY;
        oldest = previous;
        previous = latest;
        latest = acquired;
    }
    const auto time = Clock::now() - std::chrono::milliseconds(25);
    const Frame &newest = frames[latest];
    const Frame &middle = frames[previous];
    bool earlier = time < middle.time && middle.generation == newest.generation;
    const Frame &a = earlier ? frames[oldest] : middle;
    const Frame &b = earlier ? middle : newest;
    if (a.generation != b.generation || a.time >= b.time) return {b, b, 1};
    float fraction = std::chrono::duration<float>(time - a.time) / std::chrono::duration<float>(b.time - a.time);
    return {a, b, std::clamp(fraction, 0.0f, 1.0f)};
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
    uint32_t generation = 0, restocks = 0;
    while (running) {
        World *world = world::create(settings);
        {
            Store store(*world, moving, fixed);
            ++restocks;
            ++generation;
            auto next = Clock::now();
            while (running) {
                unsigned keys = controls.fetch_and(~(RESET | RESTOCK | THREADS));
                if (keys & THREADS) {
                    auto &count = settings.tasks.worker_count;
                    count = count == 1 ? WORKERS : 1;
                    world::set_worker_count(*world, count);
                }
                if (keys & RESTOCK) break;
                if (keys & RESET) ++generation;
                Frame &frame = frames[back];
                frame.time = next;
                frame.generation = generation;
                frame.store = restocks;
                const auto start = Clock::now();
                store.drive(keys & ~(THREADS | RESTOCK));
                world::step(*world, STEP);
                store.collapse_displays();
                frame.milliseconds = std::chrono::duration<float, std::milli>(Clock::now() - start).count();
                frame.workers = world->settings.tasks.worker_count;
                store.record_impacts();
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
