#pragma once

#include <chrono>

#include "tumble/math/types.h"

enum Mesh : int;

struct Instance {
    tumble::Float3 position;
    tumble::Float4 rotation;
    tumble::Float3 size;
    uint32_t color;
    Mesh mesh;
};

struct FrameStats {
    std::chrono::steady_clock::time_point time;
    uint32_t generation, scene_id;
    int count;
    int workers;
    int bodies;
    int awake;
    float milliseconds;
};

struct Frame;
void start_simulation();
void stop_simulation();
void control(unsigned key, bool down);
struct Playback {
    const Frame &from;
    const Frame &to;
    float fraction;

    Instance pose(int index) const;
};

Playback playback();

constexpr float STEP = 1.0f / 60;
