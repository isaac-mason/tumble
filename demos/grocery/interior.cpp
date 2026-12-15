#include "store.h"
#include "font.h"
#include <cstring>

using namespace tumble;

static constexpr uint32_t navy = 0x203458, cream = 0xfff7d2, red = 0xf43f46, yellow = 0xffca35;

void Store::panel(Float3 p, float width, float height, uint32_t color) { decorate(p, {width, height, 1}, color, PANEL); }

void Store::text(float x, float y, float z, float step, const char *word, uint32_t color) {
    float start = x - (std::strlen(word) * 3 - 1) * step;
    for (; *word; word++, start += 6 * step) {
        int columns[5];
        for (int i = 0; i < 5; ++i)
            columns[i] = glyph(*word, i);
        for (int row = 0; row < 7; row++) {
            for (int from = 0; from < 5; ++from) {
                if (!(columns[from] & (1 << row))) continue;
                int end = from;
                int common = 127;
                while (end < 5 && (columns[end] & (1 << row)))
                    common &= columns[end++];
                int bottom = row + 1;
                while (common & (1 << bottom))
                    ++bottom;
                for (int i = from; i < end; ++i)
                    columns[i] &= ~((1 << bottom) - 1);
                panel({start + (end + from - 1) * step * .5f, y + (7 - row - bottom) * step * .5f, z}, (end - from) * step,
                      (bottom - row) * step, color);
            }
        }
    }
}

void Store::rack_details(uint32_t color) {
    decorate({0, 1.7f, 0}, {.12f, 3.4f, 5.64f}, 0x38556d);
    for (int level = 0; level < 5; level++)
        decorate({0, .21f + level * .73f, 0}, {1.2f, .09f, 5.7f}, 0xfdf2c8);
    for (float side : {-1.f, 1.f}) {
        decorate({0, 1.7f, side * 2.9f}, {1.21f, 3.4f, .1f}, color);
        size_t stripe = objects.size();
        panel({0, 3.25f, .03f}, 1.21f, .24f, yellow);
        rotate_group(stripe, {0, 0, side * 2.95f}, quatf::set_axis_angle(vec3f::axis_y(), side < 0 ? 3.14159265f : 0));
        size_t first = objects.size();
        for (int level = 0; level < 5; level++)
            panel({0, .21f + .73f * level, 0}, 5.7f, .105f, PRICE_RAIL | navy);
        rotate_group(first, {side * .624f, 0, 0}, quatf::set_axis_angle(vec3f::axis_y(), side * 1.57079633f));
    }
    panel({0, 2.33f, 2.98f}, 1.13f, 1.4f, red);
    text(0, 2.7f, 3.025f, .043f, "SALE", cream);
    text(0, 2.12f, 3.025f, .092f, "99", yellow);
    panel({0, .37f, 2.98f}, 1.17f, .64f, navy);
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
        panel({0, side * 1.43f, .15f}, width, .13f, yellow);
        for (int i = 0; i < 3; i++)
            panel({side * (width * .5f - .55f - i * .52f), 0, .15f}, .25f, 1.6f, cream);
    }
    text(0, 0, .15f, scalar::min(.29f, (width - 4) / (6 * std::strlen(name))), name, cream);
    rotate_group(first, center, quatf::set_axis_angle(vec3f::axis_y(), yaw));
}

void Store::interior() {
    decorate({0, 10.2f, 0}, {94, .4f, 94}, 0x93abc3);
    for (int i = -8; i <= 8; i++) {
        decorate({i * 5.5f, 9.91f, 0}, {.1f, .18f, 94}, 0x667896);
        decorate({0, 9.92f, i * 5.5f}, {94, .12f, .1f}, 0x667896);
        for (int j = -5; j <= 5; j++) {
            decorate({i * 5.5f, 9.72f, j * 8.f}, {.82f, .32f, 5.3f}, HOUSING | 0x61758d);
            decorate({i * 5.5f, 9.52f, j * 8.f}, {.69f, .12f, 5.12f}, LAMP | 0xfffdeb);
        }
    }
    for (float s : {-1.f, 1.f}) {
        decorate({0, 6.5f, s * 46.97f}, {93.84f, 4, .1f}, navy);
        decorate({s * 46.97f, 6.5f, 0}, {.1f, 4, 93.84f}, navy);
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
    decorate({0, 6.9f, ENTRY - .36f}, {4.4f, 1.65f, .08f}, navy);
    size_t exit = objects.size();
    decorate({0, 0, 0}, {4.3f, 1.59f, .22f}, EXIT_LIGHT | 0x0fd67c);
    text(0, 0, .14f, .151f, "EXIT", EXIT_LIGHT | cream);
    rotate_group(exit, {0, 6.9f, ENTRY - .51f}, quatf::set_axis_angle(vec3f::axis_y(), 3.14159f));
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
    for (float side : {-1.5f, 1.5f})
        decorate({side, 2, 0}, {.055f, 2, .055f}, navy);
    decorate({0, 0, 0}, {3.6f, 2.15f, .18f}, navy);
    char label[] = {'0', char('1' + number), 0};
    for (float yaw : {0.f, 3.14159f}) {
        size_t first = objects.size();
        panel({0, .33f, .12f}, 3.48f, 1.37f, yellow);
        text(0, .33f, .15f, .16f, label, navy);
        text(0, -.72f, .12f, .06f, names[number], cream);
        rotate_group(first, {}, quatf::set_axis_angle(vec3f::axis_y(), yaw));
    }
}

void Store::checkout_details() {
    decorate({0, 0, 0}, {2, 1.5f, 5}, 0x238e97);
    panel({0, 0, 0}, 1.7f, 3.1f, navy);
    rotate_group(objects.size() - 1, {0, .78f, -.75f}, quatf::set_axis_angle(vec3f::axis_x(), -1.57079633f));
    decorate({0, .76f, 1.42f}, {2.15f, .17f, 1.2f}, cream);
    for (float side : {-.94f, .94f}) {
        decorate({side, .75f, -.75f}, {.16f, .2f, 3.14f}, cream);
        decorate({side, -.45f, 0}, {.18f, .3f, 5.05f}, navy);
    }
}

void Store::register_details() {
    decorate({0, -.21f, -.035f}, {1, .46f, .63f}, 0x243559);
    decorate({0, .05f, .28f}, {.84f, .78f, .14f}, navy);
    panel({0, .07f, .38f}, .7f, .52f, 0x6cedb1);
}
