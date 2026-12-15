#pragma once

#include "lap.h"
#include "line.h"

struct Driver {
    float progress = 0, furthest = 0;
    int lap = 1, time = 0, stalled = 0;
    int route = 0;
};

struct Rival {
    Car car;
    Lap lap;
    Rival(Run &player, RaceLayers layers, int model, Start start);
};

struct Race {
    Run &player;
    Line lines[2];
    std::vector<Rival> rivals;
    Driver drivers[racers];
    int model, ticks = -3 * frequency, finished = 0;

    Race(Run &player, RaceLayers layers, int model);
    void step(unsigned keys);
    void snapshot(Frame &frame) const;
    void update(int i, Car &car, Lap &lap);
    unsigned steer(int i, Car &car, const Lap &lap);
    float distance(int i) const;
};
