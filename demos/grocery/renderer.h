#pragma once

#include "simulation.h"

struct View {
    tumble::Float3 eye, target;
    bool night = false;
};

void orbit_camera(float dx, float dy);
void reset_camera();
View chase_camera(const Playback &sample, float dt);

void init_renderer();
void render(const Playback &sample, const View &view, float dt);
void stop_renderer();
