#pragma once

#include "circuit.h"
#include "sokol_app.h"

constexpr int board_x = 164, board_y = 24, cell_pixels = 26;
constexpr int palette_y = 42, palette_height = 21, palette_x = 20;
constexpr int tools_x = 490;
constexpr int rotate_y = 176, drive_y = 278;

struct Editor {
    Session session{layout(0)};
    Circuit circuit{session.track};
    Tile brush{STRAIGHT};
    int number = 0, hover = -1;
    uint32_t before = 0;
    bool active = false;
    std::vector<Track> history;

    void init();
    void select(int index);
    void toggle();
    void apply(Track track, bool undo = false);
    void rotate();
    void mouse(const sapp_event &event);
    void key(sapp_keycode code);
    void share() const;
};
