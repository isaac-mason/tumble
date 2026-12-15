#pragma once

#include "simulation.h"
#include "tumble/tumble.h"

struct Prop {
    Instance model;
    float mass;
};

struct Circuit {
    std::vector<Instance> scenery;
    std::vector<Instance> walls;
    std::vector<Prop> toys;

    explicit Circuit(const Track &track);
    void roadside(const Track &track);
    void obstacles(Tile piece, Float3 at);
    void road(Tile piece, Float3 at);
};

struct RaceLayers {
    uint32_t moving, fixed, surface;
};

struct Course {
    struct Object {
        tumble::Ref<tumble::Shape> shape;
        Instance model;
        float mass;
    };
    tumble::Ref<tumble::Shape> surface;
    std::vector<Object> walls;
    std::vector<Object> toys;

    explicit Course(const Track &track);
    std::vector<tumble::BodyId> populate(tumble::World &world, RaceLayers layers) const;
};
