#include "run.h"
#include "samples/app/vec.h"
#include <cstring>

using Clock = std::chrono::steady_clock;

static constexpr int READY = 8;
static Frame frames[5];
static int back = 1;
static std::atomic<int> pending{2};
std::atomic<bool> running;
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

std::atomic<unsigned> controls;

void control(unsigned key, bool down) {
    if (down) controls.fetch_or(key);
    else controls.fetch_and(~key);
}

void run_simulation();

Frame &next_frame() { return frames[back]; }

void publish() {
    back = pending.exchange(back | READY) & ~READY;
}

void start_simulation() {
    running = true;
    simulation = std::thread(run_simulation);
}

void stop_simulation() {
    running = false;
#ifndef __EMSCRIPTEN__
    simulation.join();
#endif
}
