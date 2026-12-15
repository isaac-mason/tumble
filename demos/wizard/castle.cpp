#include "layout.h"

#include <cmath>

using namespace layout;
using tumble::Float3;

struct Tower {
    float x, z;
    int width, height;
    uint32_t roof = 0;
};

static constexpr Tower towers[] = {
    {.x = -7, .z = -10, .width = 5, .height = 11},
    {.x = 7, .z = -10, .width = 5, .height = 11},
    {.x = 0, .z = -21, .width = 9, .height = 16, .roof = slate},
    {.x = -10, .z = -21, .width = 5, .height = 14, .roof = teal},
    {.x = 10, .z = -21, .width = 5, .height = 14, .roof = teal},
    {.x = -21, .z = -10, .width = 5, .height = 9, .roof = slate},
    {.x = 21, .z = -10, .width = 5, .height = 9, .roof = slate},
};

static void masonry(Village &v, Float3 center, int row, int column) {
    const uint32_t color = stone[(row * 7 + column * 3 + row * column) % 5];
    v.chunk({.center = center, .size = {1, 1, 1}, .color = color, .surface = BRICKS});
}

static void flag(Village &v, Float3 base) {
    v.chunk({.center = {base.x, base.y + 1.6f, base.z}, .size = {.26f, 3.2f, .26f}, .color = oak});
    for (int i = 0; i < 4; ++i)
        v.chunk({.center = {base.x + .48f + .7f * i, base.y + 2.5f, base.z},
                 .size = {.7f, 1.3f - i * .27f, .12f}, .color = i == 1 ? gold : scarlet});
}

static void tower(Village &v, const Tower &t) {
    const int first = int(v.chunks.size());
    const int half = t.width / 2;
    for (int row = 0; row <= t.height; ++row) {
        for (int x = -half; x <= half; ++x) {
            for (int z = -half; z <= half; ++z) {
                if (std::max(std::abs(x), std::abs(z)) != half) continue;
                if (row == t.height && (t.roof || (x + z) % 2)) continue;
                Float3 p = {t.x + x, row + .5f, t.z + z};
                const bool slit = (x == 0 || z == 0) && (row % 5 == 3 || row % 5 == 4);
                if (slit) v.chunk({.center = p, .size = {1, 1, 1}, .color = 0x293356, .surface = WINDOW});
                else masonry(v, p, row, x + z + t.width);
            }
        }
    }
    const float top = t.height;
    const float front = t.z + t.width * .5f;
    for (float side : {-1.f, 1.f})
        v.chunk({.center = {t.x + side * (half - .55f), top - 2.1f, front + .06f},
                 .size = {1.12f, 3.8f, .12f}, .color = scarlet, .surface = BANNER});
    if (t.roof) {
        for (int i = 0; i <= t.width; ++i) {
            float span = t.width + 1.2f - i;
            v.chunk({.center = {t.x, top + .65f * (i + .5f), t.z}, .size = {span, .65f, span},
                     .color = i == 0 ? gold : t.roof, .surface = TILES});
        }
        flag(v, {t.x, top + .65f * (t.width + 1), t.z});
    } else {
        flag(v, {t.x - half, top + 1, t.z - half});
    }
    v.connect_building(first);
}

static void curtain(Village &v, float x, int width, int height) {
    int first = int(v.chunks.size());
    for (int row = 0; row <= height; ++row) {
        for (int column = 0; column < width; ++column) {
            if (row == height && column % 2) continue;
            float offset = column - (width - 1) * .5f;
            if (x == 0 && std::abs(offset) < (row < 3 ? 2.5f : row == 3 ? 1.5f : .5f) && row < 5) continue;
            masonry(v, {x + offset, row + .5f, -10}, row, column);
        }
    }
    if (x == 0) v.chunk({.center = {0, 6, -9.4f}, .size = {2.5f, 2, .2f}, .color = teal, .surface = BANNER});
    v.connect_building(first);
}

struct House {
    float x, z;
    int floors;
    uint32_t roof;
};

static constexpr House houses[] = {
    {.x = -10, .z = 12, .floors = 1, .roof = tile},
    {.x = 10, .z = 12, .floors = 1, .roof = teal},
    {.x = -21, .z = 6, .floors = 2, .roof = slate},
    {.x = 21, .z = 6, .floors = 2, .roof = tile},
    {.x = 19, .z = 19, .floors = 1, .roof = scarlet},
    {.x = -18, .z = 19, .floors = 2, .roof = teal},
    {.x = 8, .z = 26, .floors = 2, .roof = tile},
    {.x = -6, .z = 26, .floors = 1, .roof = slate},
};

static void cottage(Village &v, House h) {
    const int first = int(v.chunks.size());
    constexpr float storey = 3.2f;
    for (int floor = 0; floor < h.floors; ++floor) {
        const float base = floor * storey;
        for (int x = -2; x <= 2; ++x) {
            for (int z = -2; z <= 2; ++z) {
                if (std::max(std::abs(x), std::abs(z)) != 2) continue;
                const bool door = !floor && !x && z == 2;
                const bool window = std::abs(x) + std::abs(z) == 3;
                v.chunk({.center = {h.x + x, base + 1.45f, h.z + z}, .size = {1, 2.9f, 1},
                         .color = door ? pine : window ? 0x355074 : canvas, .surface = door ? WOOD : window ? WINDOW : PLASTER});
            }
        }
        v.chunk({.center = {h.x, base + 3.05f, h.z}, .size = {5.3f, .3f, 5.3f}, .color = oak});
    }
    for (int row = 0; row < 6; ++row) {
        const float width = 6 - row;
        float y = h.floors * storey + .48f * (row + .5f);
        v.chunk({.center = {h.x, y, h.z}, .size = {width, .48f, 5.9f}, .color = h.roof, .surface = TILES});
    }
    v.chunk({.center = {h.x, h.floors * storey + 3.5f, h.z - 1.4f}, .size = {.77f, 1.24f, .8f},
             .color = 0xc88462, .surface = BRICKS});
    v.connect_building(first);
}

void Village::castle() {
    curtain(*this, 0, 9, 7);
    for (float side : {-1.f, 1.f}) curtain(*this, side * 14, 9, 6);
    for (auto t : towers) tower(*this, t);
    for (auto h : houses) cottage(*this, h);
}
