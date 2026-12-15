#include "store.h"
#include "font.h"
#include <cstring>

using namespace tumble;

static constexpr uint32_t navy = 0x203458, cream = 0xfff7d2, red = 0xf43f46, yellow = 0xffca35;

void Store::text(float x, float y, float z, float step, const char *word, uint32_t color) {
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
}

void Store::rack_details(uint32_t color) {
    decorate({0, 1.7f, 0}, {0.12f, 3.4f, 5.7f}, 0x38556d);
    for (int level = 0; level < 5; level++)
        decorate({0, 0.21f + level * 0.73f, 0}, {1.2f, 0.09f, 5.7f}, 0xfdf2c8);
    for (float side : {-1.f, 1.f}) {
        decorate({0, 1.7f, side * 2.9f}, {1.21f, 3.4f, .1f}, color);
        decorate({0, 3.29f, side * 2.96f}, {1.24f, .24f, .06f}, yellow);
        for (int level = 0; level < 5; level++) {
            float y = .21f + .73f * level;
            decorate({side * .607f, y, 0}, {.02f, .105f, 5.7f}, navy);
            for (float dz : {-1.9f, 0.f, 1.9f})
                decorate({side * .62f, y, dz}, {.025f, .11f, .48f}, yellow);
        }
    }
    decorate({0, 2.33f, 2.98f}, {1.13f, 1.4f, .06f}, red);
    text(0, 2.7f, 3.025f, .043f, "SALE", cream);
    text(0, 2.12f, 3.025f, .092f, "99", yellow);
    decorate({0, .37f, 2.96f}, {1.17f, .64f, .03f}, navy);
}

void Store::rotate_group(size_t first, Float3 center, Quatf rotation) {
    for (size_t i = first; i < objects.size(); i++) {
        auto &item = objects[i].instance;
        vec3f::store(item.position, vec3f::add(vec3f::load(center), vec3f::transform_quat(vec3f::load(item.position), rotation)));
        quatf::store(item.rotation, rotation);
    }
}

void Store::marquee(Float3 center, float width, float yaw, const char *name, uint32_t color) {
    size_t first = objects.size();
    decorate({0, 0, 0}, {width, 3, .22f}, color);
    for (float side : {-1.f, 1.f}) {
        decorate({0, side * 1.48f, .13f}, {width, .13f, .09f}, yellow);
        for (int i = 0; i < 3; i++)
            decorate({side * (width * .5f - .55f - i * .52f), 0, .14f}, {.25f, 1.6f, .08f}, cream);
    }
    text(0, 0, .15f, scalar::min(.29f, (width - 4) / (6 * std::strlen(name))), name, cream);
    rotate_group(first, center, quatf::set_axis_angle(vec3f::axis_y(), yaw));
}

void Store::interior() {
    decorate({0, 10.2f, 0}, {94, .4f, 94}, 0x93abc3);
    for (int i = -8; i <= 8; i++) {
        decorate({i * 5.5f, 9.91f, 0}, {.1f, .18f, 94}, 0x667896);
        decorate({0, 9.91f, i * 5.5f}, {94, .18f, .1f}, 0x667896);
        for (int j = -5; j <= 5; j++) {
            decorate({i * 5.5f, 9.72f, j * 8.f}, {.82f, .32f, 5.3f}, HOUSING | 0x61758d);
            decorate({i * 5.5f, 9.52f, j * 8.f}, {.69f, .12f, 5.12f}, LAMP | 0xfffdeb);
        }
    }
    for (float s : {-1.f, 1.f}) {
        decorate({0, 6.5f, s * 46.97f}, {94, 4, .1f}, navy);
        decorate({s * 46.97f, 6.5f, 0}, {.1f, 4, 94}, navy);
    }
    for (float side : {-1.f, 1.f}) {
        size_t first = objects.size();
        decorate({0, 0, 0}, {4.3f, 1.59f, .22f}, EXIT_LIGHT | 0x0fd67c);
        text(0, 0, .14f, .151f, "EXIT", EXIT_LIGHT | cream);
        rotate_group(first, {side * 24.5f, 5.15f, -44.33f}, quatf::identity());
        first = objects.size();
        decorate({0, 0, 0}, {4.3f, 1.59f, .22f}, EXIT_LIGHT | 0x0fd67c);
        text(0, 0, .14f, .151f, "EXIT", EXIT_LIGHT | cream);
        rotate_group(first, {side * 46.7f, 3.5f, 10}, quatf::set_axis_angle(vec3f::axis_y(), -side * 1.5708f));
    }
    decorate({0, 6.9f, ENTRY - .28f}, {4.4f, 1.65f, .08f}, navy);
    size_t exit = objects.size();
    decorate({0, 0, 0}, {4.3f, 1.59f, .22f}, EXIT_LIGHT | 0x0fd67c);
    text(0, 0, .14f, .151f, "EXIT", EXIT_LIGHT | cream);
    rotate_group(exit, {0, 6.9f, ENTRY - .42f}, quatf::set_axis_angle(vec3f::axis_y(), 3.14159f));
    marquee({-35, 6.6f, -46.7f}, 22, 0, "FROZEN", 0x326baf);
    marquee({-13, 6.6f, -46.7f}, 21, 0, "MILK", 0x1c9aae);
    marquee({11, 6.6f, -46.7f}, 26, 0, "DAIRY", 0x2258a1);
    marquee({-46.7f, 6.6f, 30}, 28, 1.5708f, "PRODUCE", 0x258052);
    marquee({-46.7f, 6.6f, 6}, 19, 1.5708f, "BAKERY", 0xb05225);
    marquee({-46.7f, 6.6f, -14}, 20, 1.5708f, "DELI", 0xc13a42);
    marquee({-46.7f, 6.6f, -35}, 20, 1.5708f, "SEAFOOD", 0x1b7fa7);
    marquee({46.7f, 6.6f, -13}, 37, -1.5708f, "FROZEN FOOD", 0x2258a1);
    marquee({46.7f, 6.6f, 29}, 29, -1.5708f, "SERVICE", 0xa63e6f);
    marquee({19, 6.6f, 46.7f}, 32, 3.14159f, "CHECKOUT", 0x218386);
    marquee({-20, 6.6f, 46.7f}, 36, 3.14159f, "TUMBLE MART", 0xc13a42);
}

void Store::sign_details(int number) {
    static const char *names[] = {"BREAKFAST", "CANS", "PASTA", "SNACKS", "DRINKS", "CLEANING", "PETS", "PARTY"};
    for (float side : {-1.3f, 1.3f})
        decorate({side, 2, 0}, {.055f, 2, .055f}, navy);
    decorate({0, 0, 0}, {3.6f, 2.15f, .18f}, navy);
    char label[] = {'0', char('1' + number), 0};
    for (float yaw : {0.f, 3.14159f}) {
        size_t first = objects.size();
        decorate({0, .33f, .1f}, {3.48f, 1.37f, .05f}, yellow);
        text(0, .33f, .14f, .16f, label, navy);
        text(0, -.72f, .12f, .06f, names[number], cream);
        rotate_group(first, {}, quatf::set_axis_angle(vec3f::axis_y(), yaw));
    }
}

void Store::checkout_details() {
    decorate({0, 0, 0}, {2, 1.5f, 5}, 0x238e97);
    decorate({0, .77f, -.54f}, {1.7f, .08f, 3.55f}, navy);
    decorate({0, .76f, 1.42f}, {2.15f, .17f, 1.2f}, cream);
    for (float side : {-.94f, .94f}) {
        decorate({side, .75f, -.54f}, {.16f, .2f, 3.62f}, cream);
        decorate({side, -.45f, 0}, {.18f, .3f, 5.05f}, navy);
    }
}

void Store::register_details() {
    decorate({0, -.21f, 0}, {1, .46f, .7f}, 0x243559);
    decorate({0, .05f, .28f}, {.84f, .78f, .14f}, navy);
    decorate({0, .07f, .36f}, {.7f, .52f, .03f}, 0x6cedb1);
}
