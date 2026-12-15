#pragma once

#include "circuit.h"

struct Tuning {
    const char *name;
    uint32_t color;
    float mass, acceleration, top_speed, turn_rate, grip;
    float ride = .76f, gravity = 18, spring = 440, damping = 31;
    float wheel_radius = .45f, axle = 1.33f, half_track = .93f;
    float brake = 24, drift_grip = 2.3f, drift_turn = 1.38f;
    float boost_speed = 42, boost_time = .8f;
};

constexpr Tuning garage[] = {
    {"COMET", 0xff343e, 760, 16, 30, 2.05f, 11},
    {"WASP", 0xffc623, 580, 18, 27, 2.4f, 14},
    {"TIDAL", 0x30dbe8, 950, 14, 34, 1.85f, 8},
    {"VIPER", 0x83ef46, 690, 17, 29, 2.2f, 12},
    {"NOVA", 0xd555ff, 825, 15, 32, 2.f, 10}
};
static_assert(std::size(garage) == racers);

struct Start {
    Float3 position, velocity{};
    Float4 rotation;
    float yaw = 0, steer = 0, boost = 0, pitch = 0, spin = 0;
};

Start spawn(const Track &track, int checkpoint);

struct Car {
    tumble::World &world;
    const Tuning &tune;
    tumble::BodyId body;
    tumble::Filter road;
    tumble::CastRayCollector ray;
    Start state;
    float speed = 0;
    bool grounded = false, sliding = false;

    Car(tumble::World &world, RaceLayers layers, const Tuning &tune, Start start);
    void reset(Start start);
    void drive(const Track &track, unsigned keys);
    void read();
    void draw(Frame &frame, bool ghost) const;
    Float3 mount(int wheel) const;
    float suspension();
};
