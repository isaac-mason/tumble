#include "store.h"
#include "font.h"
#include <cstring>

void Store::interior() {
    const uint32_t navy = 0x203458, cream = 0xfff7d2, red = 0xf43f46, yellow = 0xffca35;
    auto text = [&](float x, float y, float z, float step, const char *word, uint32_t color) {
        float start = x - (std::strlen(word) * 3 - 1) * step;
        for (; *word; word++, start += 6 * step) {
            for (int row = 0; row < 7; row++) {
                int column = 0;
                while (column < 5) {
                    if (!(glyph(*word, column) & (1 << row))) {
                        column++;
                        continue;
                    }
                    int from = column++;
                    while (column < 5 && (glyph(*word, column) & (1 << row)))
                        ++column;
                    decorate({start + (column + from - 1) * step * .5f, y + (3 - row) * step, z},
                             {(column - from + .14f) * step, 1.12f * step, .025f}, color);
                }
            }
        }
    };
    decorate({0, 10.2f, 0}, {50, .4f, 62}, 0x93abc3);
    for (int i = -5; i <= 5; i++) {
        decorate({i * 4.5f, 9.91f, 0}, {.10f, .18f, 62}, 0x667896);
        decorate({0, 9.91f, i * 5.5f}, {50, .18f, .10f}, 0x667896);
        for (int j = -3; j <= 3; j++) {
            decorate({i * 4.5f, 9.72f, j * 8.f}, {.82f, .32f, 5.3f}, 0x61758d);
            decorate({i * 4.5f, 9.52f, j * 8.f}, {.69f, .12f, 5.12f}, 0xfffdeb);
        }
    }
    for (float side : {-1.f, 1.f}) {
        decorate({0, 6, side * 30.45f}, {49, 3.6f, .2f}, navy);
        decorate({side * 24.45f, 6, 0}, {.2f, 3.6f, 61}, navy);
        for (float y : {4.22f, 7.78f}) {
            decorate({0, y, side * 30.29f}, {49, .26f, .18f}, yellow);
            decorate({side * 24.29f, y, 0}, {.18f, .26f, 61}, yellow);
        }
        for (int i = -4; i <= 4; i++) {
            decorate({side * 24.15f, 2, i * 6.5f}, {.4f, 4, 2.4f}, 0x238e97);
            decorate({side * 24.3f, 6, i * 6.5f}, {.24f, 1.48f, 3}, red);
        }
    }
    text(0, 6, -30.27f, .36f, "TUMBLE MART", cream);
    text(-18, 6, -30.27f, .21f, "FROZEN", yellow);
    text(18, 6, -30.27f, .21f, "DAIRY", yellow);
    for (int aisle = 0; aisle < 6; aisle++) {
        float x = (aisle - 2.5f) * 7;
        for (float z : {-10.5f, 16.5f}) {
            for (float side : {-.88f, .88f})
                decorate({x + side, 8, z}, {.045f, 3.8f, .045f}, navy);
            decorate({x, 5.8f, z}, {2.72f, 1.75f, .18f}, navy);
            decorate({x, 5.87f, z + .09f}, {2.65f, 1.58f, .05f}, yellow);
            char number[] = {'0', char('1' + aisle), 0};
            text(x, 5.87f, z + .13f, .164f, number, navy);
        }
        for (int section = 0; section < 4; section++) {
            float z = (section - 1.5f) * 9;
            for (float side : {-1.f, 1.f}) {
                decorate({x, 1.7f, z + side * 2.9f}, {1.21f, 3.4f, .1f}, 0x245384);
                decorate({x, 3.29f, z + side * 2.96f}, {1.24f, .24f, .06f}, yellow);
                for (int level = 0; level < 5; level++) {
                    float y = .21f + .73f * level;
                    decorate({x + side * .607f, y, z}, {.02f, .105f, 5.7f}, navy);
                    for (float dz : {-1.9f, 0.f, 1.9f})
                        decorate({x + side * .62f, y, z + dz}, {.025f, .11f, .48f}, yellow);
                }
            }
            decorate({x, 2.33f, z + 2.98f}, {1.13f, 1.4f, .06f}, red);
            text(x, 2.7f, z + 3.025f, .043f, "SALE", cream);
            text(x, 2.12f, z + 3.025f, .092f, "99", yellow);
            decorate({x, .37f, z + 2.96f}, {1.17f, .64f, .03f}, navy);
        }
    }
    for (float x : {-18.f, -12.f, -6.f, 6.f, 12.f, 18.f}) {
        decorate({x, 1.32f, 23.46f}, {1.7f, .08f, 3.55f}, navy);
        decorate({x, 1.41f, 25.42f}, {2.15f, .17f, 1.2f}, cream);
        decorate({x, 1.9f, 25.28f}, {.84f, .78f, .14f}, navy);
        decorate({x, 1.92f, 25.36f}, {.7f, .52f, .03f}, 0x6cedb1);
        for (float side : {-.94f, .94f}) {
            decorate({x + side, 1.4f, 23.46f}, {.16f, .2f, 3.62f}, cream);
            decorate({x + side, .2f, 24}, {.18f, .3f, 5.05f}, navy);
        }
    }
}
