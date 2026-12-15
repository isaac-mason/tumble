#pragma once

#include <span>
#include <vector>
#include "simulation.h"
#include "tumble/tumble.h"

enum Surface : uint32_t {
    MATTE,
    WINDOW,
    BRICKS,
    GLOW,
    SKY,
    TILES,
    WOOD,
    BARREL,
    BANNER,
    CANOPY,
    PLASTER,
    FLAME,
    SPARK,
    RING,
    VORTEX,
    CRYSTAL,
    HOURGLASS,
    STAR,
    LANTERN,
    STRAW,
    RUNES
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

constexpr float orb_radius = .19f;
constexpr uint32_t projectile_group = 1;
constexpr auto NONE = tumble::body_id::INVALID_BODY_ID;

struct Shot {
    tumble::BodyId body = NONE;
    uint32_t start;
    Spell spell;
    bool hit = false;
};

constexpr tumble::Float3 stone_size = {1.15f, .84f, .92f};
constexpr uint32_t RISE = 32;

struct Stone {
    tumble::BodyId body = NONE;
    tumble::Float3 goal;
    uint32_t start;
};

struct Grab {
    tumble::BodyId anchor = NONE, body = NONE;
    tumble::ConstraintId spring{};
    tumble::Float3 aim{}, velocity{};
    float distance = 0;
};

struct Weight {
    tumble::BodyId body;
    float gravity;
};

struct Frozen {
    tumble::BodyId body;
    tumble::Vec3f linear, angular;
};

struct Target {
    tumble::Float3 point;
    tumble::BodyId body = NONE;
};

struct Object {
    tumble::Ref<tumble::Shape> shape;
    float mass;
    std::span<const Part> parts;
};

struct Stride {
    float phase = 0, amount = 0, bob = 0, sway = 0;
    float lateral = 0, vertical = 0, x = 0, y = 0;
    bool grounded = false;
    void update(float speed, bool on_ground, bool sprint);
};

struct Village {
    tumble::World &world;
    uint32_t moving, fixed;
    tumble::Filter filter;
    tumble::Ref<tumble::KCC> player;
    Stride stride;
    tumble::Float3 boost{};
    Aim view{};
    Spell spell = FIREBALL;
    std::vector<Instance> instances;
    std::vector<Chunk> chunks;
    std::vector<Bond> bonds;
    std::vector<Building> buildings;
    std::vector<int> loose;
    std::vector<Prop> props;

    Shot shots[MAX_SHOTS]{};
    Stone stones[MAX_STONES]{};
    Grab grab;
    Lights lights;
    Zone shower;
    std::vector<Weight> floating;
    std::vector<Frozen> frozen;
    std::vector<tumble::BodyId> pushed;
    uint32_t tick = 0, fired = 0, blasts = 0, launched = 0, raised = 0;

    Village(tumble::World &world, uint32_t moving, uint32_t fixed);
    ~Village();
    void step(unsigned keys);
    void snapshot(Frame &frame) const;
    void create_player();
    void walk(unsigned keys);
    void knockback(tumble::Float3 center, float radius);
    tumble::Float3 eye() const;
    tumble::Float3 staff_tip() const;

    void castle();
    void landmarks();
    void market();
    tumble::BodyId place(tumble::Float3 center, const Object &object);
    void chunk(Part part);
    void connect_building(int first);
    void damage(tumble::BodyId body, float amount);
    void release_unsupported();
    std::vector<int> support_order(const Building &building);
    void stress(Building &building, const std::vector<int> &order);

    Target target(float reach = 44) const;
    std::vector<tumble::BodyId> nearby(Zone area) const;
    void magic(unsigned keys);
    void contacts();
    void launch(Spell type, tumble::Float3 origin, tumble::Float3 velocity);
    void explode(tumble::Float3 center, float radius);
    void telekinesis(unsigned keys);
    void black_hole();
    void levitate(bool cast);
    void meteors(bool cast);
    void freeze(bool cast);
    void shockwave(bool cast);
    void earth_wall(bool cast);
};

tumble::Ref<tumble::Shape> box_shape(tumble::Float3 size);
Instance model(Part part);
