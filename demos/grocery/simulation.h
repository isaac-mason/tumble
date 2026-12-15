#pragma once

#include "frame.h"

constexpr float WALL = 47;
constexpr float ENTRY = 37;
constexpr float SIGN_ROW = 17.5f;

enum Control : unsigned { GAS = 1, REVERSE = 2, LEFT = 4, RIGHT = 8, BRAKE = 16, RESET = 32, RESTOCK = 64, THREADS = 128 };

enum Mesh : int {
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
    PANEL,
    SHADOW,
    DECAL,
    MOTES,
    MESH_COUNT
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

struct Frame : FrameStats {
    Impacts impacts;
    uint32_t store;
    bool sliding;

    Instance instances[24576];
    struct Obstacle {
        int instance;
        tumble::Float3 half_size;
    };
    Obstacle fixtures[384];
    int fixture_count;
    uint16_t casters[12288];
    int caster_count;
};

constexpr unsigned PRESSED = RESET | RESTOCK | THREADS;
constexpr unsigned REBUILD = RESTOCK;
constexpr unsigned CAMERA_CUT = RESET;
constexpr int MAX_DRAW = sizeof(Frame::instances) / sizeof(Instance) + sizeof(Frame::casters) / sizeof(uint16_t) + MARK_LIMIT + PARTICLE_LIMIT;
constexpr auto TITLE = "Tumble | Grocery";
const char *hints(int width);
