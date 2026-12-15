#pragma once

#include "sokol_gfx.h"
#include "simulation.h"

constexpr auto TITLE = "Tumble | Wizard";
void toggle_hud();
sg_view create_hud();
bool update_hud(const Frame &frame, int width);
