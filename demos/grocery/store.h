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

    struct Rack {
        tumble::BodyId body;
        size_t begin, end;
        float x;
    };
    std::vector<Rack> racks;
    float approach_speed = 0;
    std::vector<tumble::BodyId> displays[2];

    Store(tumble::World &world, uint32_t moving, uint32_t fixed);
    void collapse_displays();
    void drive(unsigned keys);
    void snapshot(Frame &frame) const;
    void build();
    void interior();
    void decorate(tumble::Float3 p, tumble::Float3 size, uint32_t color, Mesh mesh = CUBE);
    tumble::BodyId spawn(tumble::Shape *shape, tumble::Float3 p, float mass);
    tumble::BodyId product(tumble::Shape *shape, tumble::Float3 p, tumble::Float3 size, uint32_t color, Mesh mesh,
                           float mass = 1);
};

constexpr float STEP = 1.0f / 60;
