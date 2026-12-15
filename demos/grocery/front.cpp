#include "store.h"

#include <cmath>

using namespace tumble;
using namespace layout;

void Store::entrance() {
    auto door_shape = block({4, 6, .17f});
    for (int i = 0; i < 2; i++) {
        float side = i ? 1.f : -1.f;
        BodyId body = rigid_body::create(world, {.shape = door_shape,
                                                 .object_layer = moving,
                                                 .motion_type = MotionType::KINEMATIC,
                                                 .position = vec3f::make(side * (2 + opening), 3, ENTRY)});
        doors[i] = body;
        size_t first = objects.size();
        decorate({0, 0, 0}, {3.76f, 5.76f, .16f}, glass);
        for (float s : {-1.f, 1.f}) {
            decorate({s * 1.94f, 0, 0}, {.12f, 6, .22f}, navy);
            decorate({0, s * 2.94f, 0}, {3.76f, .12f, .22f}, navy);
            panel({0, -.63f, s * .11f}, 3.76f, .48f, yellow);
        }
        panel({0, 1, .11f}, 3.76f, 1.25f, navy);
        text(0, 1, .16f, .093f, i ? "MART" : "TUMBLE", cream);
        attach(body, first);
        fixtures.push_back({.body = body, .first = first, .half_size = {2, 3, .09f}});
        partition({side * 6.1f, 3, ENTRY - .3f}, {4.15f, 6, .2f}, 0x387899);
        for (float x : {4.18f, 6.f, 8.1f})
            panel({side * x, 3, ENTRY - .165f}, .15f, 6, navy);
        flowers(side);
    }
    decorate({0, 6.43f, ENTRY}, {16.4f, .86f, .64f}, navy);
    panel({0, 6.36f, ENTRY + .36f}, 16.3f, .13f, yellow);
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 3; j++)
            cart(-10.f - i * 1.13f, 39 + j * 1.63f);
    for (float x : {-9.2f, -16.5f})
        stand({x, .44f, 40.5f}, cart_rail);
    for (float x : {-7.f, 7.f})
        cart(x, -37);
}

void Store::flowers(float side) {
    constexpr uint32_t petals[] = {red, cream, red};
    for (int pot = 0; pot < 3; ++pot) {
        float x = side * (4.8f + pot * 1.27f);
        stand({x, .53f, 34.9f}, flower_pot);
        trim({.center = {0, .9f, 0}, .size = {1.3f, 1.56f, 1.3f}, .color = 0x149046, .mesh = PLANT});
        for (int k = -1; k <= 1; ++k) {
            uint32_t color = pot == 1 ? yellow : petals[k + 1];
            trim({.center = {k * .34f, 1.66f - .23f * std::abs(k), .15f * k},
                  .size = {.53f, .51f, .53f},
                  .color = color,
                  .mesh = EGG});
        }
    }
}

void Store::slide_doors(bool reset) {
    auto by_door = [](Vec3f p) { return std::abs(vec3f::x(p)) < 7 && std::abs(vec3f::z(p) - ENTRY) < 8; };
    bool near = by_door(rigid_body::get_position(world, trolley)) || (!shopper.attached() && by_door(shopper.character->position));
    float target = near ? door_travel : 0;
    if (target == opening) {
        for (auto id : doors)
            if (!rigid_body::is_sleeping(world, id)) rigid_body::sleep(world, id);
        return;
    }
    opening = reset ? target : opening + scalar::clamp(target - opening, -STEP * 4, STEP * 13);
    for (int i = 0; i < 2; i++) {
        Vec3f pos = vec3f::make((i ? 1 : -1) * (2 + opening), 3, ENTRY);
        if (reset) {
            rigid_body::set_position(world, doors[i], pos, false);
            rigid_body::sleep(world, doors[i]);
        } else rigid_body::move_kinematic(world, doors[i], pos, quatf::identity(), STEP);
    }
}

void Store::checkout_lanes() {
    constexpr int checkout_count = 5;
    constexpr float checkout_spacing = 5.9f, first_checkout = 10;
    for (int i = 0; i < checkout_count; i++) {
        float x = first_checkout + i * checkout_spacing;
        size_t first = objects.size();
        BodyId body = spawn(block(checkout_size), {x, .75f, 31}, 125);
        checkout_details();
        decorate({.82f, 1.93f, -1.9f}, {.09f, 2.52f, .09f}, navy);
        decorate({.82f, 3.29f, -1.9f}, {1.1f, 1.18f, .13f}, yellow);
        char lane[] = {char('1' + i), 0};
        text(.82f, 3.29f, -1.80f, .116f, lane, navy);
        size_t back = objects.size();
        text(0, 0, 0, .116f, lane, navy);
        rotate_group(back, {.82f, 3.29f, -2.f}, quatf::set_axis_angle(vec3f::axis_y(), 2 * quarter));
        attach(body, first);
        size_t stock = objects.size();
        BodyId terminal = spawn(block({1, .88f, .7f}), {x, 1.94f, 32}, 8);
        register_details();
        attach(terminal, stock);
        fixtures.push_back(
            {.body = body, .first = first, .half_size = {1, .75f, 2.5f}, .stock_begin = stock, .stock_end = stock + 1});
        stand({x, .89f, 27.6f}, candy_display);
        trim({.center = {0, 0, -.75f}, .size = {1.72f, 1.58f, .06f}, .color = navy});
        for (int j = -2; j <= 2; j++) {
            trim({.center = {j * .34f, .43f, -.8f}, .size = {.29f, .57f, .09f}, .color = j % 2 ? yellow : glass});
        }
        for (int j = -2; j <= 2; j++) {
            for (int k = 0; k < 6; k++)
                put(goods.candy, x + j * .34f, 1.78f, 27.05f + k * .22f, k % 2 ? red : yellow);
        }
        stocked();
    }
}

void Store::self_checkouts() {
    for (float z : {38.f, 42.f})
        for (float x : {14.f, 19.f, 24.f, 29.f}) {
            stand({x, .74f, z}, self_checkout);
            constexpr Part terminal[] = {
                {.center = {0, .78f, 0}, .size = {1.87f, .13f, 1.38f}, .color = cream},
                {.center = {0, 1.25f, -.27f}, .size = {.94f, .89f, .27f}, .color = navy},
                {.center = {0, 1.25f, -.11f}, .size = {.81f, .67f, .06f}, .color = 0x65f7cc},
                {.center = {.66f, 1.77f, -.49f}, .size = {.07f, 2, .07f}, .color = navy},
                {.center = {.66f, 2.85f, -.49f}, .size = {.28f, .34f, .28f}, .color = 0x49fa86},
            };
            for (const Part &part : terminal)
                trim(part);
        }
    marquee({21.5f, 7.6f, 36}, 18, 3.14159f, "SELF CHECKOUT", teal);
    for (float x : {14.f, 29.f})
        decorate({x, 9.5f, 36}, {.11f, 1, .11f}, navy);
}

void Store::service_desk() {
    for (int i = -1; i <= 1; i++) {
        float z = 30 + i * 4.2f;
        stand({42, .94f, z}, service_counter);
        trim({.center = {0, 1, 0}, .size = {2.6f, .16f, 4.16f}, .color = cream});
        trim({.center = {0, 0, 0}, .size = {2.51f, .25f, 4.f}, .color = yellow});
        if (i == 0) {
            trim({.center = {0, 1.55f, 0}, .size = {.39f, 1, 1.45f}, .color = navy});
            trim({.center = {-.21f, 1.55f, 0}, .size = {.05f, .84f, 1.26f}, .color = glass});
        }
    }
    constexpr Float3 basket_size{.8f, .36f, 1.2f};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 7; j++)
            prop(block(basket_size), {36.5f + i * 1.1f, .18f + j * .36f, 37}, basket_size, j % 2 ? red : teal, BASKET, 1);
}

void Store::cart(float x, float z) {
    constexpr Float3 base{.85f, .5f, 1.3f}, basket{.9f, .7f, 1.45f};
    BodyId wheels = prop(block(base), {x, .25f, z}, base, 0x222137, CASTERS, 12);
    BodyId cart = prop(block(basket), {x, .85f, z}, basket, 0xaacde0, BASKET, 8);
    fixed_constraint::create(world, wheels, cart, {.auto_detect_point = true});
    rigid_body::sleep(world, wheels);
}
