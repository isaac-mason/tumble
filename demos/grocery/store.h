#pragma once

#include <vector>

#include "simulation.h"
#include "tumble/tumble.h"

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
    std::vector<tumble::BodyId> displays[2];

    Store(tumble::World &world, uint32_t moving, uint32_t fixed);
    void collapse_displays();
    void drive(unsigned keys);
    void snapshot(Frame &frame) const;
    void build();
    void interior();
    void rack_details();
    void checkout_details();
    void register_details();
    void sign_details(int number);
    void attach(tumble::BodyId body, size_t begin);
    void text(float x, float y, float z, float step, const char *word, uint32_t color);
    void decorate(tumble::Float3 p, tumble::Float3 size, uint32_t color, Mesh mesh = CUBE);
    tumble::BodyId spawn(tumble::Shape *shape, tumble::Float3 p, float mass,
                         tumble::MotionQuality quality = tumble::MotionQuality::LINEAR_CAST);
    tumble::BodyId product(tumble::Shape *shape, tumble::Float3 p, tumble::Float3 size, uint32_t color, Mesh mesh,
                           float mass = 1);
};

constexpr float STEP = 1.0f / 60;
