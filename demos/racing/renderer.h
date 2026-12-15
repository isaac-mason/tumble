#pragma once

#include "editor.h"

struct View {
    Float3 eye, target;
    bool night;
};

View chase(const Playback &sample, float dt);
void effects(const Playback &sample, float dt, std::vector<Instance> &out);
void init_renderer();
void render(const Playback &sample, const Editor &editor, View view, float dt);
void stop_renderer();
