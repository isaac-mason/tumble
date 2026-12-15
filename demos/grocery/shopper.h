#pragma once

#include "simulation.h"
#include "tumble/tumble.h"

struct Trolley {
    static constexpr float width = 1.64f, depth = 2.02f, wall = .09f;
    static constexpr float base = .48f, rim = 1.46f, handle = 1.25f;
    static constexpr float axle = .16f, mass = 1800;
    static constexpr tumble::Float3 start{0, 0, 37.8f};
};

struct Shopper {
    static constexpr float reach = .76f, stance = Trolley::handle + reach;
    tumble::Ref<tumble::KCC> character;
    tumble::Filter path;
    float phase = 0, stride = 0, ride = 0, turn = 0, spin = 0;

    Shopper(tumble::World &world, uint32_t moving);
    void reset(tumble::World &world);
    tumble::Vec3f follow(tumble::World &world, tumble::Vec3f target, tumble::Quatf heading);
    void draw(Frame &frame, tumble::Vec3f origin, tumble::Quatf heading) const;
};
