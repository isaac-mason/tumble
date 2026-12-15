#pragma once

#include "simulation.h"

struct View {
    Aim aim;
    bool night;
};

int effects(const Frame &frame, Instance *out);
int viewmodel(const Playback &sample, Aim view, tumble::Float3 eye, Instance *out);

void init_renderer();
void render(const Playback &sample, const View &view);
void stop_renderer();
