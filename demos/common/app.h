#pragma once

#include "simulation.h"
#include "sokol_app.h"
#include "sokol_gfx.h"
#include "scene.glsl.h"

struct Draw {
    camera_t view;
    lighting_t light;
    sg_color sky = {.61f, .75f, .94f, 1};
    int counts[MESH_COUNT]{};
    int starts[MESH_COUNT]{};
};

extern bool night, show_hud;
void show_ui(bool visible);
void event(const sapp_event *event);
camera_t camera(tumble::Float3 eye, tumble::Float3 target, tumble::Float4 ripple = {}, float zoom = 1.7f);
void prepare(Draw &draw, const Playback &sample, Instance *grouped);
