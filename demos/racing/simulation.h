#pragma once

#include "track.h"
#include <chrono>
#include <vector>

constexpr int frequency = 60;
constexpr float STEP = 1.f / frequency;

enum Control : unsigned { GAS = 1, REVERSE = 2, LEFT = 4, RIGHT = 8, BRAKE = 16, RESET = 32, THREADS = 64 };

enum Material : uint32_t {
    PLAIN, CHECKERS, PAD, LIT, GHOST, WOOD, BODY, LIGHTS, EXHAUST, GRASS, ROAD_EDGE
};

struct Instance {
    Float3 position;
    Float4 rotation;
    Float3 size;
    uint32_t color;
    Mesh mesh;
};

inline uint32_t tint(uint32_t rgb, Material material = PLAIN) {
    return (material << 24) | ((rgb & 255) << 16) | (rgb & 0xff00) | (rgb >> 16);
}

constexpr int racers = 5, race_laps = 3;

struct Standing {
    int car, instance, lap, place, time;
};

struct Frame {
    std::array<Standing, racers> standings;
    bool race;
    std::vector<Instance> instances;
    std::chrono::steady_clock::time_point time;
    uint32_t generation, revision;
    int workers, bodies, awake, lap, ticks, best, last, gates, total;
    float milliseconds, speed, boost;
    bool sliding, grounded;
    Float4 heading;
    int count;
};

Frame &writable_frame();
void publish_frame();

struct Playback {
    const Frame &from;
    const Frame &to;
    float fraction;

    Instance pose(int index) const;
};

Playback playback();

struct Session {
    Track track;
    int car = 0;
    uint32_t revision = 1;
    bool race = true;
};

void start_race(Session session);
bool next_race(Session &session);
bool race_pending();
