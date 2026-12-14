#pragma once

#include <chrono>

#include "tumble/math/types.h"

enum Control : unsigned { GAS = 1, REVERSE = 2, LEFT = 4, RIGHT = 8, BRAKE = 16, RESET = 32, RESTOCK = 64, THREADS = 128 };

enum Mesh { CUBE, TRUCK, WHEEL, CAN, CARTON, BOTTLE, APPLE, CEREAL, FRIDGE, BASKET, CASTERS, FLOOR, MESH_COUNT };

struct Instance {
    tumble::Float3 position;
    tumble::Float4 rotation;
    tumble::Float3 size;
    uint32_t color;
    Mesh mesh;
};

struct Frame {
    Instance instances[12288];
    std::chrono::steady_clock::time_point time;
    uint32_t generation;
    int count;
    struct Obstacle {
        int instance;
        tumble::Float3 half_size;
    };
    Obstacle fixtures[64];
    int fixture_count;
    int workers;
    int bodies;
    int awake;
    float milliseconds;
};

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
