#include "simulation.h"
#include "draw_math.h"

#include <algorithm>
#include <atomic>
#include <cstring>

using Clock = std::chrono::steady_clock;

static Frame frames[5];
static int writing = 0;
static std::atomic<int> mailbox{1};
static int oldest = 2, previous = 3, latest = 4;
static constexpr int ready = 1 << 3;

Frame &writable_frame() { return frames[writing]; }

void publish_frame() { writing = mailbox.exchange(writing | ready) & ~ready; }

Instance Playback::pose(int index) const {
    const Instance &a = from.instances[index];
    const Instance &b = to.instances[index];
    if (fraction >= 1 || index >= from.count || from.count != to.count || a.mesh != b.mesh || std::memcmp(&a, &b, sizeof(Instance)) == 0) return b;
    Instance item = b;
    item.position = vec::lerp(a.position, b.position, fraction);
    item.rotation = vec::quat_slerp(a.rotation, b.rotation, fraction);
    return item;
}

Playback playback() {
    if (mailbox.load() & ready) {
        int acquired = mailbox.exchange(oldest) & ~ready;
        oldest = previous;
        previous = latest;
        latest = acquired;
    }
    constexpr auto interpolation_delay = std::chrono::milliseconds(25);
    const auto time = Clock::now() - interpolation_delay;
    const Frame &newest = frames[latest];
    const Frame &middle = frames[previous];
    bool earlier = time < middle.time && middle.generation == newest.generation;
    const Frame &a = earlier ? frames[oldest] : middle;
    const Frame &b = earlier ? middle : newest;
    if (a.generation != b.generation || a.time >= b.time) return {b, b, 1};
    float fraction = std::chrono::duration<float>(time - a.time) / std::chrono::duration<float>(b.time - a.time);
    return {a, b, std::clamp(fraction, 0.0f, 1.0f)};
}

static Session sessions[3];
static std::atomic<int> pending{1};
static int editing = 0, driving = 2;

void start_race(Session session) {
    sessions[editing] = session;
    editing = pending.exchange(editing | ready) & ~ready;
}

bool next_race(Session &session) {
    if (!(pending.load() & ready)) return false;
    driving = pending.exchange(driving) & ~ready;
    session = sessions[driving];
    return true;
}
bool race_pending() { return pending.load() & ready; }
