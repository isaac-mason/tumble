#pragma once

#include <chrono>

#include "tumble/math/types.h"

constexpr float WALL = 47;
constexpr float ENTRY = 37;
constexpr float SIGN_ROW = 17.5f;

enum Control : unsigned { GAS = 1, REVERSE = 2, LEFT = 4, RIGHT = 8, BRAKE = 16, RESET = 32, RESTOCK = 64, THREADS = 128 };

enum Mesh {
    CUBE,
    TRUCK,
    WHEEL,
    CAN,
    CARTON,
    BOTTLE,
    APPLE,
    CEREAL,
    FRIDGE,
    BASKET,
    CASTERS,
    FLOOR,
    ORANGE,
    BANANA,
    AVOCADO,
    CARROT,
    PUMPKIN,
    LETTUCE,
    LOAF,
    BAGUETTE,
    CAKE,
    STEAK,
    EGG,
    FISH,
    BAG,
    SACK,
    CANDY,
    SAUCE,
    PLANT,
    PARCEL,
    AWNING,
    WRAP,
    ROUND_FRUIT,
    TOY,
    SHADOW,
    DECAL,
    MOTES,
    MESH_COUNT
};

struct Instance {
    tumble::Float3 position;
    tumble::Float4 rotation;
    tumble::Float3 size;
    uint32_t color;
    Mesh mesh;
};

constexpr uint32_t LAMP = 1u << 24, HOUSING = 2u << 24, COLD = 3u << 24, EXIT_LIGHT = 4u << 24, FLASH = 5u << 24;
constexpr int MARK_LIMIT = 1024;
constexpr int PARTICLE_LIMIT = 128;
constexpr int HIT_LIMIT = 128;

struct Impact {
    tumble::Float3 point, normal;
    float speed;
    uint16_t first, end;
    bool direct, fixture, crash;
};

struct Impacts {
    Impact data[HIT_LIMIT];
    uint32_t total = 0;
};

struct Frame {
    Impacts impacts;
    uint32_t store;
    bool sliding;

    Instance instances[24576];
    std::chrono::steady_clock::time_point time;
    uint32_t generation;
    int count;
    struct Obstacle {
        int instance;
        tumble::Float3 half_size;
    };
    Obstacle fixtures[384];
    int fixture_count;
    uint16_t casters[12288];
    int caster_count;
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
