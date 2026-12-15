#pragma once

#include "car.h"

struct Replay {
    Start initial;
    std::vector<uint8_t> inputs;
};

struct Lap {
    const Track &track;
    int finish, checkpoint;
    int total = 0, passed = 0;
    bool visited[cells]{};
    float previous = 0;
    Replay recording;

    Lap(const Track &track, Start start);
    bool advance(const Car &car);
    void restart();
};

struct Run {
    const Course &course;
    tumble::World *world;
    std::vector<tumble::BodyId> toys;
    Car car;
    Lap lap;

    Run(const tumble::WorldSettings &settings, RaceLayers layers, const Session &session, const Course &course, Start start);
    ~Run();
    bool step(unsigned keys);
    void snapshot(Frame &frame) const;
};
