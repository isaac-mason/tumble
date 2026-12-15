#pragma once

#include "simulation.h"

struct View {
    tumble::Float3 eye, target;
    bool night, show_hud;
};

void init_renderer();
void render(const Playback &sample, const View &view, float dt);
void stop_renderer();
