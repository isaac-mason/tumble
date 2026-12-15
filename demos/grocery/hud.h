#pragma once

#include "sokol_gfx.h"
#include "simulation.h"

sg_view create_hud();
void update_hud(const Frame &frame, bool visible, int width);
