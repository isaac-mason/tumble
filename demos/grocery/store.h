#pragma once

#include <vector>

#include "simulation.h"
#include "tumble/tumble.h"

enum Goods {
    FLAKES,
    TIN,
    SPAGHETTI,
    KETCHUP,
    CRISPS,
    SODA,
    CLEANER,
    KIBBLE,
    BALL,
    JUICE,
    WATER,
    MELON,
    POME,
    CITRUS,
    BUNCH,
    AVOCADOS,
    ROOT,
    SQUASH,
    GREENS,
    BREAD,
    STICK,
    GATEAU,
    CUT,
    COD,
    MILK,
    CHEDDAR,
    EGGS,
    BAR,
    BOX,
    GOODS_COUNT
};

struct Store {
    struct Object {
        tumble::BodyId body;
        Instance instance;
    };
    tumble::World &world;
    uint32_t moving;
    uint32_t fixed;
    tumble::BodyId truck;
    tumble::Filter road;
    tumble::CastRayCollector ray;
    float steer = 0;
    float spin = 0;
    float travel[4]{};
    int bodies = 0;
    std::vector<Object> objects;

    struct Fixture {
        tumble::BodyId body;
        size_t details, stock, end;
        tumble::Float3 half_size;
        bool is_rack = false;
        bool disturbed = false;
        bool tipped = false;
    };
    std::vector<Fixture> fixtures;
    float approach_speed = 0;
    tumble::Vec3f approach{};
    struct BodyView {
        Mesh mesh;
        uint32_t next_hit;
    };
    std::vector<BodyView> views;
    Impacts impacts{};
    uint32_t tick = 0;
    bool sliding = false;
    void record_impacts();
    std::vector<tumble::BodyId> displays[2];

    tumble::Ref<tumble::Shape> shapes[GOODS_COUNT];
    tumble::BodyId doors[2];
    float opening = 4.05f;
    tumble::BodyId ceiling;
    Store(tumble::World &world, uint32_t moving, uint32_t fixed);
    void collapse_displays();
    void drive(unsigned keys);
    void snapshot(Frame &frame) const;
    void build();
    void interior();
    void aisles();
    void promotions();
    void entrance();
    void slide_doors(bool reset);
    void front();
    void produce();
    void fresh();
    void shelving(tumble::Float3 p, float width, float depth, float bottom, float pitch, int levels, uint32_t color);
    void chilled();
    void receiving();
    void cart(float x, float z);
    void pallet(float x, float y, float z);
    void rack_details(uint32_t color);
    void marquee(tumble::Float3 center, float width, float yaw, const char *name, uint32_t color);
    void rotate_group(size_t first, tumble::Float3 center, tumble::Quatf rotation);
    void partition(tumble::Float3 p, tumble::Float3 size, uint32_t color);
    void stand(tumble::Float3 position, tumble::Float3 size, uint32_t color, float mass, float yaw = 0);
    void trim(tumble::Float3 local, tumble::Float3 size, uint32_t color, Mesh mesh = CUBE);
    void stocked();
    static float height(Goods kind);
    void put(Goods kind, float x, float bottom, float z, uint32_t color);
    static tumble::Ref<tumble::Shape> block(tumble::Float3 size);
    void checkout_details();
    void register_details();
    void sign_details(int number);
    void attach(tumble::BodyId body, size_t begin);
    void text(float x, float y, float z, float step, const char *word, uint32_t color);
    void panel(tumble::Float3 p, float width, float height, uint32_t color);
    void decorate(tumble::Float3 p, tumble::Float3 size, uint32_t color, Mesh mesh = CUBE);
    tumble::BodyId spawn(tumble::Shape *shape, tumble::Float3 p, float mass,
                         tumble::MotionQuality quality = tumble::MotionQuality::LINEAR_CAST);
    tumble::BodyId product(tumble::Shape *shape, tumble::Float3 p, tumble::Float3 size, uint32_t color, Mesh mesh,
                           float mass = 1);
};

constexpr float STEP = 1.0f / 60;
