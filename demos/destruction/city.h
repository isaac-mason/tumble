#pragma once

#include <vector>
#include "simulation.h"
#include "tumble/tumble.h"

enum Surface : uint32_t {
    MATTE,
    WINDOW,
    BRICKS,
    GLOW,
    SKY,
    ROAD,
    WOOD,
    BARREL,
    STRIPE,
    CANOPY,
    LIT_WINDOW,
    FLAME,
    SPARK,
    RING,
    SMOKE,
    SIGN = 16
};

struct Part {
    tumble::Float3 center;
    tumble::Float3 size;
    uint32_t color;
    Surface surface = MATTE;
    Mesh mesh = BLOCK;
    tumble::Float4 rotation{0, 0, 0, 1};
};

struct Bond {
    int a, b;
    float capacity;
    float health = 1;
    int other(int i) const { return a == i ? b : a; }
};

struct Chunk {
    tumble::BodyId body;
    int building;
    std::vector<int> bonds;
    float mass, foundation;
    float load = 0;
    int distance = -1;
    bool loose = false;
};

struct Building {
    int first, end;
    bool dirty = false;
    uint32_t next_check = 0;
};

struct Prop {
    tumble::BodyId body;
    int first, end;
};

struct Shot {
    tumble::BodyId body = tumble::body_id::INVALID_BODY_ID;
    tumble::BodyId hit = tumble::body_id::INVALID_BODY_ID;
    uint32_t fired = 0;
    uint32_t detonate = 0;
    bool attached = false;
    tumble::Vec3f velocity{};
};

struct Stride {
    float phase = 0, amount = 0, bob = 0, sway = 0;
    float lateral = 0, vertical = 0, x = 0, y = 0;
    bool grounded = false;
    void update(float speed, bool on_ground, bool sprint);
};

constexpr uint32_t projectile_group = 1;

struct City {
    tumble::World &world;
    uint32_t moving, fixed;
    tumble::Filter filter;
    tumble::Ref<tumble::KCC> player;
    Stride stride;
    tumble::Float3 boost{};
    Aim view{};
    Weapon weapon = ROCKET;
    std::vector<Instance> instances;
    std::vector<Chunk> chunks;
    std::vector<Bond> bonds;
    std::vector<Building> buildings;
    std::vector<int> loose;
    std::vector<Prop> props;

    Shot rockets[MAX_ROCKETS], balls[MAX_BALLS], charges[MAX_CHARGES];
    Trail trails[MAX_ROCKETS]{};
    Blast blasts[MAX_BLASTS]{};
    uint32_t tick = 0, fired = 0, explosions = 0;
    int num_rockets = 0, num_balls = 0, placed = 0, countdown = -1;

    City(tumble::World &world, uint32_t moving, uint32_t fixed);
    ~City();
    void step(unsigned keys);
    void snapshot(Frame &frame) const;
    void create_player();
    void walk(unsigned keys);
    tumble::Float3 eye() const;
    tumble::Float3 muzzle() const;
    void knockback(tumble::Float3 center, float radius);

    void skyline();
    void streets();
    void chunk(Part part);
    void connect_building(int first);
    void damage(tumble::BodyId body, float amount);
    void release_unsupported();
    std::vector<int> support_order(const Building &building);
    void stress(Building &building, const std::vector<int> &order);

    void shoot();
    void contacts();
    void projectiles(unsigned keys);
    void punch(Shot &ball);
    void explode(tumble::Float3 center, float radius, Effect effect = EXPLOSION);
    void demolition();
};

Instance model(Part part);
