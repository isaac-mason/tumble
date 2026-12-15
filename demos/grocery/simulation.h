#pragma once

#include <chrono>

#include "tumble/math/types.h"

enum Control : unsigned {
    PUSH = 1, BACK = 2, LEFT = 4, RIGHT = 8, RIDE = 16, RESET = 32, RESTOCK = 64, THREADS = 128,
    SPRINT = 256, RIGHT_SPRINT = 512
};

enum Mesh {
    CUBE,
    TROLLEY,
    CASTER,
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
    PANEL,
    SHADOW,
    DECAL,
    MOTES,
    MESH_COUNT
};

inline uint32_t swap_red_blue(uint32_t color) {
    return (color & 0xff00ff00) | (color & 255) << 16 | ((color >> 16) & 255);
}

struct Instance {
    tumble::Float3 position;
    tumble::Float4 rotation;
    tumble::Float3 size;
    uint32_t color;
    Mesh mesh;
};

constexpr uint32_t LAMP = 1u << 24, HOUSING = 2u << 24, COLD = 3u << 24, EXIT_LIGHT = 4u << 24, PRICE_RAIL = 6u << 24;
constexpr int MARK_LIMIT = 1024;
constexpr int PARTICLE_LIMIT = 128;
constexpr int HIT_LIMIT = 128;

struct Impact {
    tumble::Float3 point;
    float speed;
    Mesh mesh;
    bool fixture;
};

struct Impacts {
    Impact data[HIT_LIMIT];
    uint32_t total = 0;
};

enum class Activity { PUSHING, RIDING, FLYING, DOWN, WALKING };

struct Frame {
    static constexpr int basket = 0, rear_wheels = 3;
    static constexpr int max_instances = 24576, max_casters = 12288;
    Impacts impacts;
    uint32_t store;
    bool sliding;
    int groceries;
    Activity activity;
    bool detached() const { return activity != Activity::PUSHING && activity != Activity::RIDING; }
    int hip;
    tumble::Float4 facing;

    Instance instances[max_instances];
    std::chrono::steady_clock::time_point time;
    uint32_t generation;
    int count;
    struct Obstacle {
        int instance;
        tumble::Float3 half_size;
    };
    Obstacle fixtures[384];
    int fixture_count;
    uint16_t casters[max_casters];
    int caster_count;
    int workers;
    int bodies;
    int awake;
    float milliseconds;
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
