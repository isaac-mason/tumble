#include "circuit.h"

#include <cmath>

constexpr uint32_t red = 0xff3c4e, white = 0xfff5d6, mint = 0x43ffd8, gold = 0xffcc36;
constexpr uint32_t grass = 0x76bb64;

Circuit::Circuit(const Track &track) {
    scenery.push_back({{0, -.09f, 0}, identity, {field + 400, 1, field + 400}, tint(grass, GRASS), LAWN});
    for (int i = 0; i < cells; ++i) {
        Tile piece = track.grid[i];
        if (piece.piece == EMPTY) continue;
        road(piece, center(i));
        obstacles(piece, center(i));
    }
    roadside(track);
}

void Circuit::road(Tile piece, Float3 at) {
    Float4 turn = piece.turn();
    const auto &part = parts[piece.piece];
    auto put = [&](Mesh mesh, Float3 p, Float3 size, uint32_t color, Material mat = PLAIN) {
        scenery.push_back({vec::add(at, vec::rotate(turn, p)), turn, size, tint(color, mat), mesh});
    };
    float height = part.rise + .16f;
    float middle = part.rise / 2;
    put(part.mesh, {0, middle, 0}, {tile, height, tile}, grass, ROAD_EDGE);
    if (piece.piece == RAMP) {
        put(BLOCK, {0, middle - .14f, 0}, {tile - .2f, .2f, tile}, 0x36344d);
        scenery.back().rotation = vec::quat_multiply(turn, vec::quat_axis_angle({1, 0, 0}, atanf(part.rise / tile)));
        put(BLOCK, {0, middle - .13f, -half_tile + .15f}, {tile, part.rise, .3f}, 0x36344d);
    }
    if (piece.piece == BOOST) put(BLOCK, {0, .015f, 0}, {13, .018f, 9}, mint, PAD);
    if (piece.piece == FINISH) {
        put(BLOCK, {0, .014f, 0}, {18, .02f, 2.4f}, white, CHECKERS);
        put(ARCH, {0, 4.7f, 0}, {23, 9.4f, 2}, red);
        put(BLOCK, {0, 8.45f, 0}, {16, 1.8f, 2.1f}, white, CHECKERS);
    }
    if (piece.piece == GATE) put(BLOCK, {0, .01f, 0}, {18, .015f, .36f}, gold, LIT);
    for (float sign : {-1.f, 1.f}) {
        if (piece.piece == FINISH || piece.piece == GATE) {
            put(FLAG, {sign * 10.8f, 3.1f, -2}, {3, 6.2f, .32f}, white, CHECKERS);
            put(BLOCK, {sign * 10, 2.9f, 0}, {.52f, 5.8f, .52f}, piece.piece == GATE ? gold : mint, LIT);
            walls.push_back(scenery.back());
        }
        if (piece.piece == BARRIER || piece.piece == CONES || piece.piece == BUMP || piece.piece == BOOST) {
            for (int i = 0; i < 6; ++i) {
                put(FENCE, {sign * 10.7f, .62f, (i - 2.5f) * tile / 6}, {tile / 6, 1.24f, .85f}, i % 2 ? red : white);
                scenery.back().rotation = vec::quat_multiply(turn, vec::quat_axis_angle({0, 1, 0}, quarter));
            }
            walls.push_back({vec::add(at, vec::rotate(turn, {sign * 10.7f, .62f, 0})), turn, {.85f, 1.24f, tile}, 0, BLOCK});
        }
    }
}

void Circuit::obstacles(Tile piece, Float3 at) {
    auto prop = [&](Mesh mesh, Float3 p, Float3 size, float mass, uint32_t rgb, Material material = PLAIN) {
        Float4 turn = piece.turn();
        p = vec::add(at, vec::rotate(turn, p));
        toys.push_back({{p, turn, size, tint(rgb, material), mesh}, mass});
    };
    switch (piece.piece) {
    case CONES:
        for (int row = 0; row < 5; ++row)
            for (int i = 0; i < 3; ++i)
                prop(PYLON, {(row % 2 ? -1 : 1) * (1.1f + i * 1.25f), .66f, row * 5.f - 10}, {1, 1.32f, 1}, 7, red);
        break;
    case TYRES:
        for (int i = 0; i < 10; ++i)
            for (int j = 0; j < 4; ++j)
                prop(RUBBER, {-8.f + i * 1.3f, .26f + j * .52f, 0}, {1.28f, .52f, 1.28f}, 15,
                     j % 2 ? 0x26233a : i % 2 ? white : red);
        break;
    case CRATES:
        for (int row = 0; row < 2; ++row)
            for (int j = 0; j < 4; ++j)
                for (int i = 0; i < 6 - j; ++i)
                    prop(BLOCK, {(i + .5f * j) * 1.45f - 2, .72f + 1.44f * j, row * 1.46f},
                         {1.44f, 1.44f, 1.44f}, 22, 0xf49a44, WOOD);
        break;
    case BARRELS:
        for (int j = 0; j < 6; ++j)
            for (int i = 0; i < 5; ++i)
                prop(DRUM, {i * 3.25f - 7 + sinf(13 * j + i), .87f, j * 3.8f - 10 + cosf(i * 7 + j)},
                     {1.28f, 1.74f, 1.28f}, 26, (j + i) % 3 ? 0x3980cf : red);
        break;
    default: break;
    }
}

void Circuit::roadside(const Track &track) {
    uint32_t seed = 792;
    auto random = [&] {
        seed = seed * 1664525u + 1013904223u;
        return (seed >> 16) / 65536.f;
    };
    for (int y = -1; y <= side; ++y) {
        for (int x = -1; x <= side; ++x) {
            Float3 at{(x + .5f) * tile - field / 2, 0, (y + .5f) * tile - field / 2};
            int i = cell_at(at);
            if (i >= 0 && track.grid[i].piece != EMPTY) continue;
            if (x >= 0 && x < side - 1 && i >= 0 && track.grid[i + 1].piece == FINISH) {
                for (float z : {-11.f, 0.f, 11.f}) {
                    Instance stand{vec::add(at, {6, 5, z}), vec::quat_axis_angle({0, 1, 0}, quarter),
                                   {11, 10, 9}, tint(red), STAND};
                    scenery.push_back(stand);
                    walls.push_back(stand);
                }
                continue;
            }
            for (int j = 0; j < (i < 0 ? 10 : 3); ++j) {
                float h = 5 + random() * (i < 0 ? 18 : 8);
                Float3 p = vec::add(at, {random() * 20 - 10, h / 2, random() * 20 - 10});
                uint32_t color = j % 3 == 0 ? 0x247e68 : j % 3 == 1 ? 0x35a477 : 0x9bc953;
                scenery.push_back({p, identity, {h * .56f, h, h * .56f}, tint(color), TREE});
                if (i >= 0) walls.push_back({p, identity, {1, h, 1}, 0, BLOCK});
            }
        }
    }
}
