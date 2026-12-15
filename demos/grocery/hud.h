#pragma once

#include "sokol_gfx.h"
#include "simulation.h"

constexpr auto TITLE = "Tumble | Grocery";
void toggle_hud();
sg_view create_hud();
void update_hud(const Frame &frame, int width);
