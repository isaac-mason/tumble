#pragma once

#include "draw_math.h"

#include <array>
#include <cstdint>
#include <string>

using tumble::Float3;
using tumble::Float4;

constexpr int side = 12, cells = side * side;
constexpr float tile = 26, half_tile = tile / 2, field = side * tile;
constexpr float quarter = 1.570796327f;
constexpr Float4 identity = {0, 0, 0, 1};

enum Mesh {
    BLOCK, RACER, WHEEL, ROAD, CURVE, FORK, INCLINE, HUMP, ARROW, STAND, TREE, PYLON,
    FENCE, ARCH, FLAG, RUBBER, DRUM, LAWN, SHADOW, SKID, SMOKE, MESH_COUNT
};

enum Piece : uint8_t {
    EMPTY, STRAIGHT, CORNER, SPLIT, RAMP, BUMP, BOOST, FINISH, GATE, BARRIER, CONES, TYRES, CRATES, BARRELS, PIECE_COUNT
};

struct Tile {
    Piece piece = EMPTY;
    uint8_t rotation = 0;

    Float4 turn() const { return vec::quat_axis_angle({0, 1, 0}, -rotation * quarter); }
    Float3 forward() const { return vec::rotate(turn(), {0, 0, -1}); }
    bool operator==(const Tile &) const = default;
};

struct Part {
    const char *name;
    Mesh mesh;
    float rise;
    uint32_t color;
};

constexpr Part parts[] = {
    {"ERASE", LAWN, 0, 0x729f67},
    {"STRAIGHT", ROAD, 0, 0xfaf0d5},
    {"CORNER", CURVE, 0, 0xfaf0d5},
    {"SPLIT", FORK, 0, 0xfaf0d5},
    {"JUMP", INCLINE, 4, 0xff7547},
    {"BUMP", HUMP, 1, 0xffb645},
    {"BOOST", ARROW, 0, 0x24edd6},
    {"FINISH", ROAD, 0, 0xff5770},
    {"CHECK", ARROW, 0, 0xffda4c},
    {"BARRIER", ROAD, 0, 0xff5462},
    {"SLALOM", ROAD, 0, 0xff883e},
    {"TYRES", ROAD, 0, 0xa7b8cf},
    {"CRATES", ROAD, 0, 0xe6a668},
    {"BARRELS", ROAD, 0, 0x56aaff}
};
static_assert(std::size(parts) == PIECE_COUNT);

Float3 center(int index);
int cell_at(Float3 position);
struct Track {
    std::array<Tile, cells> grid{};
    int start() const;
    bool asphalt(Float3 position) const;
    void place(int at, Tile brush);
    std::string encode() const;
    bool decode(const char *code);
    bool operator==(const Track &) const = default;
};

constexpr const char *names[] = {"SUNRIDGE", "SWITCHBACK", "TWIN PINES", "CUSTOM"};
Track layout(int number);
