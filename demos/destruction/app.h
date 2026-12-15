#pragma once

#include "simulation.h"
#include "sokol_app.h"
#include "sokol_gfx.h"
#include "destruction.glsl.h"

struct Draw {
    camera_t view;
    lighting_t light;
    int counts[MESH_COUNT]{};
    int ends[MESH_COUNT]{};
};

extern bool night, show_hud;
void show_ui(bool visible);
void event(const sapp_event *event);
camera_t camera(tumble::Float3 eye, tumble::Float3 target, float zoom);
void prepare(Draw &draw, const Playback &sample, Instance *grouped);
