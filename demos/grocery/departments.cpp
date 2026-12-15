#include "store.h"

#include <cmath>

using namespace tumble;

static constexpr uint32_t teal = 0x218c92, ice = 0xbfeeff, glass = 0x76c5df, wood = 0xad6235, pine = 0xe9aa60, navy = 0x203458,
                          cream = 0xfff7d2, red = 0xf43f46, yellow = 0xffca35;
static constexpr float quarter = 1.5707963f;

void Store::partition(Float3 p, Float3 size, uint32_t color) {
    auto body = spawn(block(size), p, 0);
    size_t first = objects.size();
    decorate(p, size, color);
    fixtures.push_back({body, first, objects.size(), objects.size(), {size.x * .5f, size.y * .5f, size.z * .5f}, false, true});
}

void Store::entrance() {
    auto door_shape = block({4, 6, .17f});
    for (int i = 0; i < 2; i++) {
        float side = i ? 1.f : -1.f;
        BodyId body = rigid_body::create(world, {.shape = door_shape,
                                                 .object_layer = moving,
                                                 .motion_type = MotionType::KINEMATIC,
                                                 .position = vec3f::make(side * (2 + opening), 3, ENTRY)});
        ++bodies;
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
        fixtures.push_back({body, first, objects.size(), objects.size(), {2, 3, .09f}, false, true});
        partition({side * 6.1f, 3, ENTRY - .3f}, {4.15f, 6, .2f}, 0x387899);
        for (float x : {4.18f, 6.f, 8.1f})
            panel({side * x, 3, ENTRY - .165f}, .15f, 6, navy);
        for (int j = 0; j < 3; j++) {
            float x = side * (4.8f + j * 1.27f);
            stand({x, .53f, 34.9f}, {1.12f, 1.06f, 1.12f}, teal, 13);
            trim({0, .9f, 0}, {1.3f, 1.56f, 1.3f}, 0x149046, PLANT);
            for (int k = -1; k <= 1; k++) {
                trim({k * .34f, 1.66f - .23f * std::abs(k), .15f * k}, {.53f, .51f, .53f},
                     j == 1 ? yellow
                     : k    ? red
                            : cream,
                     EGG);
            }
        }
    }
    decorate({0, 6.43f, ENTRY}, {16.4f, .86f, .64f}, navy);
    panel({0, 6.36f, ENTRY + .36f}, 16.3f, .13f, yellow);
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 3; j++)
            cart(-10.f - i * 1.13f, 39 + j * 1.63f);
    for (float x : {-9.2f, -16.5f})
        stand({x, .44f, 40.5f}, {.19f, .88f, 5.4f}, teal, 23);
    for (float x : {-7.f, 7.f})
        cart(x, -37);
}

void Store::slide_doors(bool reset) {
    Vec3f p = rigid_body::get_position(world, truck);
    bool near = std::abs(vec3f::x(p)) < 7 && std::abs(vec3f::z(p) - ENTRY) < 8;
    float target = near ? 4.05f : 0;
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

void Store::front() {
    for (int i = 0; i < 5; i++) {
        float x = 10.f + i * 5.9f;
        size_t first = objects.size();
        BodyId body = spawn(block({2, 1.5f, 5}), {x, .75f, 31}, 125);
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
        fixtures.push_back({body, first, stock, stock + 1, {1, .75f, 2.5f}});
        stand({x, .89f, 27.6f}, {1.82f, 1.78f, 1.48f}, red, 38);
        trim({0, 0, -.75f}, {1.72f, 1.58f, .06f}, navy);
        for (int j = -2; j <= 2; j++) {
            trim({j * .34f, .43f, -.8f}, {.29f, .57f, .09f}, j % 2 ? yellow : glass);
        }
        for (int j = -2; j <= 2; j++) {
            for (int k = 0; k < 6; k++)
                put(BAR, x + j * .34f, 1.78f, 27.05f + k * .22f, k % 2 ? red : yellow);
        }
        stocked();
    }
    for (float z : {38.f, 42.f})
        for (float x : {14.f, 19.f, 24.f, 29.f}) {
            stand({x, .74f, z}, {1.75f, 1.48f, 1.32f}, teal, 65);
            trim({0, .78f, 0}, {1.87f, .13f, 1.38f}, cream);
            trim({0, 1.25f, -.27f}, {.94f, .89f, .27f}, navy);
            trim({0, 1.25f, -.11f}, {.81f, .67f, .06f}, 0x65f7cc);
            trim({.66f, 1.77f, -.49f}, {.07f, 2, .07f}, navy);
            trim({.66f, 2.85f, -.49f}, {.28f, .34f, .28f}, 0x49fa86);
        }
    marquee({21.5f, 7.6f, 36}, 18, 3.14159f, "SELF CHECKOUT", teal);
    for (float x : {14.f, 29.f})
        decorate({x, 9.5f, 36}, {.11f, 1, .11f}, navy);
    for (int i = -1; i <= 1; i++) {
        float z = 30 + i * 4.2f;
        stand({42, .94f, z}, {2.45f, 1.88f, 4.1f}, 0xad356a, 120);
        trim({0, 1, 0}, {2.6f, .16f, 4.16f}, cream);
        trim({0, 0, 0}, {2.51f, .25f, 4.f}, yellow);
        if (i == 0) {
            trim({0, 1.55f, 0}, {.39f, 1, 1.45f}, navy);
            trim({-.21f, 1.55f, 0}, {.05f, .84f, 1.26f}, glass);
        }
    }
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 7; j++)
            product(block({.8f, .36f, 1.2f}), {36.5f + i * 1.1f, .18f + j * .36f, 37}, {.8f, .36f, 1.2f}, j % 2 ? red : teal,
                    BASKET, 1);
}

void Store::pallet(float x, float y, float z) {
    stand({x, y + .16f, z}, {2.55f, .32f, 2.23f}, wood, 18);
    objects.back().instance.size.y = .26f;
    objects.back().instance.position.y = -.03f;
    for (int i = -3; i <= 3; i++)
        trim({i * .36f, .13f, 0}, {.31f, .06f, 2.18f}, pine);
    for (float s : {-1.f, 1.f})
        for (float j : {-.6f, .6f})
            trim({j, -.015f, 1.125f * s}, {.87f, .14f, .05f}, 0x713e2f);
}

void Store::produce() {
    constexpr Goods foods[] = {POME, CITRUS, BUNCH, MELON, SQUASH, ROOT, GREENS, AVOCADOS};
    constexpr float spacing[] = {.46f, .46f, .58f, .72f, .65f, .33f, .56f, .4f};
    auto tray = block({4, .22f, 3});
    auto rail = block({4, .55f, .12f});
    auto edge = block({.12f, .55f, 2.76f});
    auto base = block({3.67f, 1.1f, 2.65f});
    Quatf tilt = quatf::set_axis_angle(vec3f::axis_x(), .15f);
    CompoundShapeSettings::Child parts[6];
    parts[0] = {vec3f::make(0, .55f, 0), quatf::identity(), base};
    Vec3f center = vec3f::make(0, 1.41f, 0);
    parts[1] = {center, tilt, tray};
    for (int side : {-1, 1}) {
        parts[side < 0 ? 2 : 3] = {vec3f::add(center, vec3f::transform_quat(vec3f::make(0, .24f, side * 1.44f), tilt)), tilt,
                                   rail};
        parts[side < 0 ? 4 : 5] = {vec3f::add(center, vec3f::transform_quat(vec3f::make(side * 1.94f, .24f, 0), tilt)), tilt,
                                   edge};
    }
    auto bin = compound::create({parts, 6});
    for (int i = 0; i < 8; i++) {
        float x = -11.5f - 7.8f * (i % 4), z = i < 4 ? 26.7f : 34;
        auto yaw = quatf::set_axis_angle(vec3f::axis_y(), i % 2 ? .29f : -.29f);
        BodyId body = spawn(bin, {x, 0, z}, 48, MotionQuality::DISCRETE);
        rigid_body::set_quaternion(world, body, yaw, false);
        size_t first = objects.size();
        decorate({0, .58f, 0}, {3.67f, 1.16f, 2.65f}, wood);
        for (int row = 0; row < 3; row++)
            decorate({0, .24f + .36f * row, 0}, {3.72f, .26f, 2.69f}, pine);
        size_t top = objects.size();
        decorate({}, {4, .22f, 3}, wood);
        for (float s : {-1.f, 1.f}) {
            decorate({0, .3125f, s * 1.44f}, {4, .405f, .12f}, pine);
            decorate({s * 1.94f, .3125f, 0}, {.12f, .405f, 2.76f}, pine);
        }
        panel({0, .25f, 1.53f}, 1.4f, .5f, navy);
        text(0, .25f, 1.56f, .054f, "1.99", cream);
        rotate_group(top, {0, 1.41f, 0}, tilt);
        attach(body, first);
        size_t stock = objects.size();
        int nx = int(3.72f / spacing[i]), nz = int(2.72f / spacing[i]);
        for (int a = 0; a < nx; a++)
            for (int b = 0; b < nz; b++) {
                Vec3f offset = vec3f::make((a - (nx - 1) * .5f) * spacing[i], .114f + height(foods[i]) * .5f,
                                           (b - (nz - 1) * .5f) * spacing[i]);
                Float3 pos;
                vec3f::store(pos, vec3f::transform_quat(vec3f::add(center, vec3f::transform_quat(offset, tilt)), yaw));
                put(foods[i], x + pos.x, pos.y - height(foods[i]) * .5f, z + pos.z, i == 0 ? red : i == 7 ? 0x458334 : 0x77be37);
                rigid_body::set_quaternion(world, objects.back().body, quatf::multiply(yaw, tilt), false);
            }
        fixtures.push_back({body, first, stock, objects.size(), {2, .9f, 1.5f}});
    }
    for (int j = 0; j < 4; j++) {
        float z = 21 + j * 5;
        stand({-45, .91f, z}, {2.4f, 1.82f, 4.9f}, 0x288457, 100);
        trim({-1.08f, 2.025f, 0}, {.23f, 2.23f, 4.82f}, teal);
        trim({0, 3.25f, 0}, {2.42f, .22f, 4.9f}, cream);
        for (int k = -2; k <= 2; k++) {
            trim({.5f, 3.08f, k * .95f}, {.21f, .28f, .21f}, glass);
            for (int d = 0; d < 4; d++)
                trim({.5f + d * .08f, 2.82f - d * .28f, k * .95f + d * .044f}, {.065f, .1f, .065f}, ice, EGG);
        }
        for (int a = 0; a < 3; a++)
            for (int b = -4; b <= 4; b++)
                put(j % 2 ? GREENS : POME, -45.5f + a * .58f, 1.82f, z + b * .54f, red);
        stocked();
    }
    stand({-39, .85f, 31}, {1.65f, 1.7f, 1.65f}, wood, 40);
    trim({0, 1, 0}, {1.38f, .34f, 1.38f}, cream);
    trim({0, 1.525f, -.59f}, {.1f, .71f, .12f}, navy);
    trim({0, 2.24f, -.61f}, {1.38f, .72f, .16f}, navy);
    trim({0, 2.24f, -.51f}, {1.21f, .52f, .08f}, 0x5ae3a4);
    size_t digits = objects.size();
    text(0, 2.24f, -.45f, .052f, "0.00", navy);
    attach(fixtures.back().body, digits);
    trim({0, 1.23f, 0}, {1.17f, .16f, 1.17f}, 0x9ca9bd);
}

void Store::shelving(Float3 p, float width, float depth, float bottom, float pitch, int levels, uint32_t color) {
    float height = bottom + (levels - 1) * pitch + .65f;
    auto board = block({width, .16f, depth});
    auto post = block({.14f, height, .14f});
    std::vector<CompoundShapeSettings::Child> parts;
    size_t first = objects.size();
    decorate({0, height * .5f, -depth * .5f + .1f}, {.13f, height, .13f}, color);
    for (float a : {-1.f, 1.f})
        for (float b : {-1.f, 1.f}) {
            Float3 pos{a * (width * .5f - .07f), height * .5f, b * (depth * .5f - .07f)};
            parts.push_back({vec3f::load(pos), quatf::identity(), post});
            decorate(pos, {.2f, height, .2f}, color);
        }
    for (int i = 0; i < levels; i++) {
        Float3 pos{0, bottom + i * pitch, 0};
        parts.push_back({vec3f::load(pos), quatf::identity(), board});
        decorate(pos, {width, .16f, depth}, pine);
    }
    auto frame = compound::create({parts.data(), uint32_t(parts.size())});
    auto body = spawn(frame, p, 135, MotionQuality::DISCRETE);
    attach(body, first);
    fixtures.push_back({body, first, objects.size(), objects.size(), {width * .5f, height * .5f, depth * .5f}});
}

void Store::fresh() {
    for (int i = 0; i < 4; i++) {
        float z = 12 - i * 4.4f;
        if (i < 2) {
            shelving({-44, 0, z}, 2.6f, 4.3f, .63f, .77f, 4, wood);
            trim({0, 4.3f, 0}, {3.45f, 1.05f, 4.27f}, i % 2 ? red : cream, AWNING);
            for (int level = 0; level < 4; level++)
                for (int k = -4; k <= 4; k++)
                    for (int a = -1; a <= 1; a++)
                        put(BREAD, -44 + a * .68f, .71f + level * .77f, z + k * .44f, cream);
            stocked();
            continue;
        }
        stand({-44, .75f, z}, {2.6f, 1.5f, 4.3f}, wood, 85);
        trim({0, 3.55f, 0}, {3.45f, 1.05f, 4.27f}, i % 2 ? red : cream, AWNING);
        trim({-1.15f, 2.35f, 0}, {.21f, 3.2f, 4.2f}, pine);
        if (i == 2) {
            trim({1.25f, 1.72f, 0}, {.1f, .09f, 4.22f}, ice);
            for (float side : {-1.f, 1.f})
                trim({1.25f, 1.2475f, side * 2.06f}, {.1f, .855f, .1f}, glass);
            for (int j = -2; j <= 2; j++)
                for (int k = 0; k < 2; k++)
                    put(GATEAU, -44.4f + k * .85f, 1.5f, z + j * .82f, red);
            stocked();
        } else {
            for (int k = -2; k <= 2; k++) {
                product(block({1.25f, .55f, .76f}), {-43.6f, 1.775f, z + k * .83f}, {1.25f, .55f, .76f}, pine, BASKET, 2);
                for (int j = -1; j <= 1; j++)
                    put(STICK, -43.6f + .34f * j, 2.05f, z + k * .83f, pine);
            }
            stocked();
        }
    }
    for (int i = 0; i < 8; i++) {
        float z = -7 - i * 4.62f;
        bool fish = i >= 4;
        stand({-43, .87f, z}, {3.1f, 1.74f, 4.54f}, fish ? teal : red, 130);
        trim({0, .87f, 0}, {3.16f, .1f, 4.60f}, fish ? ice : cream);
        trim({0, -.58f, 0}, {3.16f, .21f, 4.46f}, navy);
        for (float side : {-1.f, 1.f}) {
            trim({1.51f, 1.5675f, side * 2.19f}, {.09f, .825f, .1f}, glass);
            trim({-.02f, 1.46f, side * 2.19f}, {2.97f, .99f, .06f}, glass);
        }
        if (fish) {
            for (int j = 0; j < 9; j++)
                for (int k = 0; k < 5; k++)
                    trim({-1.25f + .62f * k, .94f, (j - 4) * .47f}, {.59f, .19f, .46f}, (j + k) % 2 ? ice : cream, EGG);
        }
        trim({1.5f, 2.04f, 0}, {.12f, .12f, 4.48f}, ice);
        trim({1.51f, 1.0375f, 0}, {.09f, .235f, 4.48f}, glass);
        for (int a = -1; a <= 1; a++)
            for (int k = -2; k <= 2; k++) {
                if (fish) put(COD, -43 + a * .76f, 1.74f, z + k * .84f, ice);
                else put(CUT, -43 + a * .78f, 1.74f, z + k * .8f, red);
            }
        stocked();
    }
}

void Store::chilled() {
    for (int i = 0; i < 31; i++) {
        float x = -43.5f + i * 2.19f;
        stand({x, 2, -45.64f}, {2.14f, 4, 2.14f}, 0x407799, 145);
        trim({0, 0, 1.11f}, {1.95f, 3.85f, 1}, COLD | ice, PANEL);
        trim({0, 0, 1.15f}, {1.77f, 3.49f, 1}, COLD | glass, PANEL);
        for (int level = 0; level < 4; level++)
            trim({0, -1.66f + level * .82f, 1.19f}, {1.87f, .13f, 1}, COLD | cream, PANEL);
        trim({.8f, -.11f, 1.27f}, {.09f, 1.32f, .24f}, navy);
        if (i < 9) continue;
        stand({x, .59f, -43.86f}, {2.14f, 1.18f, 1.32f}, teal, 58);
        objects.back().instance.size.y = 1.06f;
        objects.back().instance.position.y = -.06f;
        trim({0, .53f, 0}, {2.18f, .12f, 1.25f}, COLD | ice);
        Goods kind = i < 19 ? MILK : i < 25 ? CHEDDAR : EGGS;
        int nx = kind == EGGS ? 8 : kind == MILK ? 5 : 4;
        int nz = kind == EGGS ? 4 : kind == MILK ? 3 : 2;
        for (int a = 0; a < nx; a++)
            for (int b = 0; b < nz; b++)
                put(kind, x + ((a + .5f) / nx - .5f) * 2.05f, 1.18f, -43.86f + ((b + .5f) / nz - .5f) * 1.18f,
                    kind == CHEDDAR ? yellow
                    : kind == MILK  ? 0x378af1
                                    : cream);
        stocked();
    }
    for (int i = 0; i < 14; i++) {
        float z = -29 + i * 2.48f;
        stand({45.6f, 1.94f, z}, {2.36f, 3.88f, 1.94f}, ice, 142, -quarter);
        trim({0, 0, 1}, {2.28f, 3.72f, .14f}, ice, FRIDGE);
        trim({0, .37f, 1.105f}, {1.99f, 2.26f, 1}, COLD | glass, PANEL);
        trim({.87f, .26f, 1.16f}, {.08f, 1.24f, .11f}, navy);
    }
    for (int k = 0; k < 6; k++) {
        float z = -24 + k * 5;
        stand({37, .84f, z}, {2.72f, 1.68f, 4.72f}, 0x358cb9, 93);
        trim({0, .8f, 0}, {2.79f, .19f, 4.8f}, COLD | cream);
        for (float s : {-1.f, 1.f}) {
            trim({0, .93f, s * 1.16f}, {2.54f, .09f, 2.17f}, COLD | glass);
            trim({0, .99f, s * .22f}, {.62f, .08f, .11f}, navy);
        }
    }
}

void Store::receiving() {
    for (float x : {29.5f, 43.5f}) {
        partition({x, 3.5f, -36}, {7, 7, .35f}, 0x77859c);
        panel({x, 1, -35.78f}, 7, .26f, yellow);
    }
    partition({26, 3.5f, -41.5875f}, {.3f, 7, 10.825f}, 0x77859c);
    marquee({36.5f, 6.8f, -35.75f}, 20, 0, "STOCKROOM", navy);
    for (float s : {-1.f, 1.f}) {
        stand({36.5f + s * 1.75f, 2.66f, -36}, {3.46f, 5.23f, .21f}, teal, 29);
        trim({0, .85f, 0}, {2.25f, 1.55f, .26f}, navy);
        trim({0, .85f, 0}, {2.04f, 1.37f, .32f}, glass);
        trim({0, -1.67f, 0}, {3.42f, .64f, .28f}, navy);
        auto door = fixtures.back().body;
        Vec3f pivot = vec3f::make(36.5f + s * 3.5f, 2.66f, -36);
        hinge_constraint::create(world, ceiling, door,
                                 {.point_a = pivot,
                                  .point_b = pivot,
                                  .hinge_axis_a = vec3f::axis_y(),
                                  .hinge_axis_b = vec3f::axis_y(),
                                  .normal_axis_a = vec3f::axis_x(),
                                  .normal_axis_b = vec3f::axis_x(),
                                  .limits_min = -quarter,
                                  .limits_max = quarter});
        rigid_body::sleep(world, door);
    }
    for (int i = 0; i < 4; i++) {
        float x = 29 + i * 4.9f;
        shelving({x, 0, -45.1f}, 4.68f, 2.55f, .22f, 2.46f, 3, 0x285b92);
        for (int level = 0; level < 3; level++)
            for (int k = -1; k <= 1; k++)
                for (float side : {-.5f, .5f})
                    for (int row = 0; row < 2; row++)
                        put(BOX, x + k * 1.29f, .3f + level * 2.46f + row * .87f, -45.1f + side, wood);
        stocked();
    }
    for (float x : {28.3f, 44.5f}) {
        for (int i = 0; i < 3; i++) {
            pallet(x, i * .32f, -40);
            if (i > 0) {
                auto &below = fixtures[fixtures.size() - 2];
                below.end = below.stock + 1;
            }
        }
        for (int k = 0; k < 3; k++)
            for (float a : {-.61f, .61f})
                for (float b : {-.5f, .5f})
                    put(BOX, x + a, .96f + k * .87f, -40 + b, pine);
        stocked();
    }
    stand({31.7f, .26f, -40}, {1.35f, .52f, 2.45f}, yellow, 48);
    objects.back().instance.size = {1.34f, .25f, .36f};
    objects.back().instance.position.z = -.95f;
    for (float s : {-1.f, 1.f}) {
        trim({s * .46f, -.06f, .1f}, {.27f, .21f, 2.57f}, yellow);
        trim({s * .46f, -.18f, 1.17f}, {.2f, .17f, .22f}, navy);
        trim({s * .46f, 0, -.95f}, {.36f, .54f, .51f}, navy);
    }
    trim({0, .4f, -1}, {1.44f, .55f, .53f}, yellow);
    trim({0, 1.13f, -1}, {.12f, 1.33f, .12f}, navy);
    trim({0, 1.82f, -1}, {.84f, .13f, .16f}, navy);
}
