#pragma once

#include "sokol_gfx.h"
#include "editor.h"

constexpr auto TITLE = "Tumble | Racing";
void toggle_hud();
sg_view create_hud();
void update_hud(const Playback &sample, const Editor &editor);
