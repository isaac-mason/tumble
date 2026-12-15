#include "city.h"

#include <cmath>

using tumble::Float3;

enum Style { OFFICE, BRICK, GLASS, GARAGE };
enum Roof { PLAIN, LETTERS };

struct Tower {
    Style style;
    float x, z;
    int width, depth, floors;
    Roof roof = PLAIN;
};

struct Finish {
    uint32_t frame, band, wall, glass;
    float sill;
};

static constexpr Finish finishes[] = {{.frame = 0xffe6bc, .band = 0xc2563d, .wall = 0xfab571, .glass = 0x30628a, .sill = .78f},
                                      {.frame = 0x914355, .band = 0xf7b878, .wall = 0xcb6250, .glass = 0x41476a, .sill = 1.18f},
                                      {.frame = 0x334862, .band = 0x43b2b9, .wall = 0x227590, .glass = 0x50c3d4, .sill = .35f},
                                      {.frame = 0xbdc3c6, .band = 0x475574, .wall = 0xffac32, .glass = 0, .sill = .65f}};

static constexpr Tower towers[] = {{.style = OFFICE, .x = 0, .z = -16, .width = 8, .depth = 6, .floors = 15, .roof = LETTERS},
                                   {.style = GLASS, .x = -42, .z = -16, .width = 7, .depth = 7, .floors = 22},
                                   {.style = BRICK, .x = 41, .z = -16, .width = 8, .depth = 6, .floors = 11},
                                   {.style = GARAGE, .x = -44, .z = 28, .width = 8, .depth = 7, .floors = 6},
                                   {.style = GLASS, .x = 48, .z = 28, .width = 6, .depth = 8, .floors = 16},
                                   {.style = BRICK, .x = -44, .z = -60, .width = 7, .depth = 8, .floors = 13},
                                   {.style = OFFICE, .x = 0, .z = -60, .width = 6, .depth = 6, .floors = 19},
                                   {.style = GLASS, .x = 44, .z = -60, .width = 7, .depth = 6, .floors = 23},
                                   {.style = BRICK, .x = 0, .z = 72, .width = 8, .depth = 7, .floors = 12},
                                   {.style = OFFICE, .x = -44, .z = 72, .width = 7, .depth = 6, .floors = 14},
                                   {.style = GARAGE, .x = 44, .z = 72, .width = 8, .depth = 7, .floors = 5}};

static constexpr float BAY = 3.5f;
static constexpr float STOREY = 3.35f;
static constexpr float POST = .52f;
static constexpr float SLAB = .32f;
static constexpr float BEAM = .45f;

static void facade(City &city, const Tower &tower, int level, Float3 start, Float3 along, int bays) {
    const Finish &finish = finishes[tower.style];
    float base = level * STOREY;
    auto point = [&](float offset, float y) { return Float3{start.x + along.x * offset, base + y, start.z + along.z * offset}; };
    auto span = [&](float height, float thickness) {
        return along.x ? Float3{BAY - POST, height, thickness} : Float3{thickness, height, BAY - POST};
    };
    for (int i = 0; i < bays; ++i) {
        float mid = (i + .5f) * BAY;
        city.chunk({.center = point(i * BAY, STOREY / 2), .size = {POST, STOREY, POST}, .color = finish.frame});
        uint32_t band = level % 5 == 4 ? finish.frame : finish.band;
        city.chunk({.center = point(mid, STOREY - BEAM / 2), .size = span(BEAM, POST), .color = band});
        if (!level && (tower.style == GARAGE || i == bays / 2 || i == bays / 2 - 1)) continue;
        city.chunk({.center = point(mid, finish.sill / 2),
                    .size = span(finish.sill, .39f),
                    .color = finish.wall,
                    .surface = tower.style == BRICK    ? BRICKS
                               : tower.style == GARAGE ? STRIPE
                                                       : MATTE});
        if (!finish.glass) continue;
        float pane = STOREY - BEAM - finish.sill;
        unsigned pattern = unsigned(city.chunks.size()) * 2654435761u;
        pattern ^= pattern >> 13;
        city.chunk({.center = point(mid, finish.sill + pane / 2),
                    .size = span(pane, .18f),
                    .color = finish.glass,
                    .surface = pattern % 11 < 4 ? LIT_WINDOW : WINDOW});
    }
}

static void tower(City &city, const Tower &t) {
    const int first = int(city.chunks.size());
    const float w = t.width * BAY, d = t.depth * BAY;
    const float x = t.x - w / 2, z = t.z - d / 2;
    const float tile_x = (w - POST) / t.width, tile_z = (d - POST) / t.depth;
    for (int floor = 0; floor < t.floors; ++floor) {
        facade(city, t, floor, {x, 0, z}, {1, 0, 0}, t.width);
        facade(city, t, floor, {x + w, 0, z}, {0, 0, 1}, t.depth);
        facade(city, t, floor, {x + w, 0, z + d}, {-1, 0, 0}, t.width);
        facade(city, t, floor, {x, 0, z + d}, {0, 0, -1}, t.depth);
        for (int row = 0; row < t.depth; ++row) {
            for (int col = 0; col < t.width; ++col) {
                float cx = x + POST / 2 + (col + .5f) * tile_x;
                float cz = z + POST / 2 + (row + .5f) * tile_z;
                float top = (floor + 1) * STOREY;
                city.chunk({.center = {cx, top - SLAB / 2, cz}, .size = {tile_x, SLAB, tile_z}, .color = 0xc4b6af});
                if (row % 2 && col % 2) {
                    city.chunk({.center = {cx, top - (STOREY + SLAB) / 2, cz},
                                .size = {POST, STOREY - SLAB, POST},
                                .color = finishes[t.style].frame});
                }
            }
        }
    }
    if (t.style != GARAGE) {
        const float roof = t.floors * STOREY;
        if (t.roof == LETTERS) {
            constexpr float height = 4.5f;
            for (int i = 0; i < 6; ++i) {
                city.chunk({.center = {t.x + (i - 2.5f) * BAY, roof + height / 2, z + d - .55f},
                            .size = {BAY, height, .65f},
                            .color = 0xd94a39,
                            .surface = Surface(SIGN + i)});
            }
        }
        for (int i = -2; i <= 2; ++i)
            city.chunk({.center = {t.x + 2 * i, roof + 1.2f, t.z}, .size = {2, 2.4f, 4}, .color = finishes[t.style].band});
        city.chunk({.center = {t.x, roof + 5.4f, t.z}, .size = {.33f, 6, .33f}, .color = 0x464861});
        city.chunk({.center = {t.x, roof + 8.7f, t.z}, .size = {.6f, .6f, .6f}, .color = 0xff4637, .surface = GLOW});
    }
    city.connect_building(first);
}

static void water_tower(City &city, float x, float z) {
    int first = int(city.chunks.size());
    constexpr float radius = 4, deck = 13;
    constexpr uint32_t steel = 0x614859;
    for (float dx : {-3.f, 3.f})
        for (float dz : {-3.f, 3.f})
            city.chunk({.center = {x + dx, deck / 2, z + dz}, .size = {.55f, deck, .55f}, .color = steel});
    for (int i = -4; i <= 4; ++i)
        city.chunk({.center = {x + i, deck + .25f, z}, .size = {1, .5f, 9}, .color = steel});
    constexpr uint32_t paint[] = {0x984457, 0xe25037, 0xffdb95, 0xffdb95, 0xe25037, 0x984457, 0x3e4f6a};
    for (int row = 0; row < 7; ++row) {
        for (int i = -4; i < 4; ++i) {
            float dx = i + .5f;
            float length = 2 * std::sqrt(radius * radius - dx * dx);
            city.chunk({.center = {x + dx, deck + 1 + row, z}, .size = {1, 1, length}, .color = paint[row]});
        }
    }
    city.connect_building(first);
}

void City::skyline() {
    for (const Tower &t : towers)
        tower(*this, t);
    water_tower(*this, -45, -36);
    water_tower(*this, -12, 21);
}
