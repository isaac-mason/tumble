#pragma once

#include "tumble/math/types.h"

struct Instance {
    tumble::Float3 position;
    tumble::Float4 rotation;
    tumble::Float3 size;
    uint32_t color;
};

struct Frame {
    Instance instances[8192];
    int count;
    int workers;
    float milliseconds;
};

void start_simulation();
void stop_simulation();
const Frame &latest_frame();
