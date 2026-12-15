#pragma once

#include <chrono>
#include "tumble/math/types.h"

enum Mesh : int { BLOCK, DRUM, BALL, FLOOR, SHADOW, MOTES, MESH_COUNT };
enum Weapon { ROCKET, CANNON, REMOTE, WEAPON_COUNT };
enum Control : unsigned {
    FORWARD = 1,
    BACK = 2,
    LEFT = 4,
    RIGHT = 8,
    JUMP = 16,
    FIRE = 32,
    DETONATE = 64,
    DEMOLISH = 128,
    RESET = 256,
    THREADS = 512,
    TRIGGER = 1024,
    SPRINT = 2048
};

constexpr float STEP = 1.0f / 60;
constexpr int COOLDOWN = 30;
constexpr auto TITLE = "Tumble | Destruction";
constexpr int MAX_INSTANCES = 32768;
constexpr int MAX_DRAW = MAX_INSTANCES * 2 + 4096;
constexpr int MAX_ROCKETS = 8, MAX_BALLS = 16, MAX_CHARGES = 8;
constexpr int MAX_BLASTS = 16;

struct Instance {
    tumble::Float3 position;
    tumble::Float4 rotation;
    tumble::Float3 size;
    uint32_t color;
    Mesh mesh;
};

struct Aim {
    float yaw = -.392f;
    float pitch = .365f;
    tumble::Float3 direction() const;
};

enum Effect { EXPLOSION, SHOCKWAVE, IMPACT };

struct Blast {
    tumble::Float3 center;
    float radius;
    uint32_t tick;
    Effect effect;
};

struct Trail {
    tumble::Float3 start, end;
    uint32_t tick, last;
};

struct Frame {
    std::chrono::steady_clock::time_point time;
    uint32_t generation, tick, fired;
    int count, workers, bodies, awake, dynamic, chunks, placed;
    float milliseconds;
    Instance instances[MAX_INSTANCES];
    int shot_start;
    uint32_t shot_ids[MAX_BALLS + MAX_CHARGES];
    tumble::Float3 eye;
    float sway;
    Weapon weapon;
    Blast blasts[MAX_BLASTS];
    Trail trails[MAX_ROCKETS];
};

struct Playback {
    const Frame &from;
    const Frame &to;
    float fraction;
    Instance pose(int index) const;
};

void aim(Aim value);
void select_weapon(Weapon weapon);
void start_simulation();
void stop_simulation();
void control(unsigned key, bool down);
Playback playback();
