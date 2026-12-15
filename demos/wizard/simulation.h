#pragma once

#include <chrono>
#include "tumble/math/types.h"

enum Mesh : int { BLOCK, DRUM, BALL, FLOOR, SHADOW, MOTES, MESH_COUNT };
enum Spell { FIREBALL, TELEKINESIS, BLACK_HOLE, LEVITATE, METEORS, FREEZE, SHOCKWAVE, EARTH_WALL, SPELL_COUNT };
constexpr uint32_t colors[SPELL_COUNT] = {0xff6729, 0x54fff2, 0xcb61ff, 0x82ff81, 0xffb52e, 0x71caff, 0xffe789, 0xff9850};
enum Control : unsigned {
    FORWARD = 1,
    BACK = 2,
    LEFT = 4,
    RIGHT = 8,
    JUMP = 16,
    FIRE = 32,
    RESET = 64,
    THREADS = 128,
    TRIGGER = 256,
    SPRINT = 512
};

constexpr int steps_per_second = 60;
constexpr float STEP = 1.0f / steps_per_second;
constexpr int COOLDOWN = 22;
constexpr int MAX_INSTANCES = 8192;
constexpr int MAX_SHOTS = 64, MAX_STONES = 140;
constexpr int MAX_BLASTS = 24, MAX_MOTES = 4096;
constexpr int MAX_STAFF = 24;
constexpr int MAX_DRAW = MAX_INSTANCES * 2 + MAX_MOTES + MAX_STAFF;

struct Instance {
    tumble::Float3 position;
    tumble::Float4 rotation;
    tumble::Float3 size;
    uint32_t color;
    Mesh mesh;
};

struct Aim {
    float yaw = 0;
    float pitch = .135f;
    tumble::Float3 direction() const;
};

struct Zone {
    tumble::Float3 center{};
    float radius = 0;
    uint32_t tick = 0;
};

struct Flight {
    float age;
    tumble::Float3 position, velocity;
    Spell spell;
};

struct Lights {
    Zone hole, lift, ice, wave, wall;
    Zone blasts[MAX_BLASTS];
    tumble::Float3 tether{};
    bool holding = false;
};

struct Frame {
    std::chrono::steady_clock::time_point time;
    uint32_t generation, tick, fired;
    int count, workers, bodies, awake, dynamic, chunks;
    float milliseconds;
    Instance instances[MAX_INSTANCES];
    int spawn_start;
    uint32_t spawn_ids[MAX_STONES + MAX_SHOTS];
    tumble::Float3 eye;
    float sway;
    Spell spell;
    Lights lights;
    int flights;
    Flight flight[MAX_SHOTS];
};

struct Playback {
    const Frame &from;
    const Frame &to;
    float fraction;
    Instance pose(int index) const;
};

Frame &writable_frame();
void publish_frame();
Playback playback();
