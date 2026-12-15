#include "store.h"

using namespace tumble;
using namespace layout;

void Store::produce() {
    struct Bin {
        Product &product;
        float spacing;
        uint32_t color;
    };
    constexpr uint32_t leaf = 0x77be37;
    const Bin bins[] = {
        {.product = goods.apples, .spacing = .46f, .color = red},
        {.product = goods.oranges, .spacing = .46f, .color = leaf},
        {.product = goods.bananas, .spacing = .58f, .color = leaf},
        {.product = goods.melons, .spacing = .72f, .color = leaf},
        {.product = goods.pumpkins, .spacing = .65f, .color = leaf},
        {.product = goods.carrots, .spacing = .33f, .color = leaf},
        {.product = goods.lettuce, .spacing = .56f, .color = leaf},
        {.product = goods.avocados, .spacing = .4f, .color = 0x458334},
    };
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
    for (int i = 0; i < int(std::size(bins)); ++i) {
        const auto &contents = bins[i];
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
        int nx = int(3.72f / contents.spacing), nz = int(2.72f / contents.spacing);
        for (int a = 0; a < nx; a++)
            for (int b = 0; b < nz; b++) {
                Vec3f offset = vec3f::make((a - (nx - 1) * .5f) * contents.spacing, .114f + contents.product.size.y * .5f,
                                           (b - (nz - 1) * .5f) * contents.spacing);
                Float3 pos;
                vec3f::store(pos, vec3f::transform_quat(vec3f::add(center, vec3f::transform_quat(offset, tilt)), yaw));
                BodyId fruit = put(contents.product, x + pos.x, pos.y - contents.product.size.y * .5f, z + pos.z, contents.color);
                rigid_body::set_quaternion(world, fruit, quatf::multiply(yaw, tilt), false);
            }
        fixtures.push_back(
            {.body = body, .first = first, .half_size = {2, .9f, 1.5f}, .stock_begin = stock, .stock_end = objects.size()});
    }
    for (int j = 0; j < 4; j++) {
        float z = 21 + j * 5;
        stand({-45, .91f, z}, misting_rack);
        trim({-1.08f, 2.025f, 0}, {.23f, 2.23f, 4.82f}, teal);
        trim({0, 3.25f, 0}, {2.42f, .22f, 4.9f}, cream);
        for (int k = -2; k <= 2; k++) {
            trim({.5f, 3.08f, k * .95f}, {.21f, .28f, .21f}, glass);
            for (int d = 0; d < 4; d++)
                trim({.5f + d * .08f, 2.82f - d * .28f, k * .95f + d * .044f}, {.065f, .1f, .065f}, ice, EGG);
        }
        for (int a = 0; a < 3; a++)
            for (int b = -4; b <= 4; b++)
                put(j % 2 ? goods.lettuce : goods.apples, -45.5f + a * .58f, 1.82f, z + b * .54f, red);
        stocked();
    }
    stand({-39, .85f, 31}, weighing_scale);
    trim({0, 1, 0}, {1.38f, .34f, 1.38f}, cream);
    trim({0, 1.525f, -.59f}, {.1f, .71f, .12f}, navy);
    trim({0, 2.24f, -.61f}, {1.38f, .72f, .16f}, navy);
    trim({0, 2.24f, -.51f}, {1.21f, .52f, .08f}, 0x5ae3a4);
    size_t digits = objects.size();
    text(0, 2.24f, -.45f, .052f, "0.00", navy);
    attach(fixtures.back().body, digits);
    trim({0, 1.23f, 0}, {1.17f, .16f, 1.17f}, 0x9ca9bd);
}

void Store::fresh() {
    struct Bakery {
        Product &item;
        uint32_t canopy;
    };
    const Bakery bakery[] = {
        {.item = goods.bread, .canopy = cream},
        {.item = goods.bread, .canopy = red},
        {.item = goods.cakes, .canopy = cream},
        {.item = goods.baguettes, .canopy = red},
    };
    constexpr Float3 awning_size{3.45f, 1.05f, 4.27f};
    for (int i = 0; i < int(std::size(bakery)); ++i) {
        const auto &bay = bakery[i];
        float z = 12 - i * 4.4f;
        if (bay.item.mesh == LOAF) {
            shelving({-44, 0, z}, bread_rack);
            trim({0, 4.3f, 0}, awning_size, bay.canopy, AWNING);
            for (int level = 0; level < bread_rack.levels; level++)
                for (int k = -4; k <= 4; k++)
                    for (int a = -1; a <= 1; a++)
                        put(bay.item, -44 + a * .68f, .71f + level * bread_rack.pitch, z + k * .44f, cream);
            stocked();
            continue;
        }
        stand({-44, .75f, z}, bread_counter);
        trim({0, 3.55f, 0}, awning_size, bay.canopy, AWNING);
        trim({-1.15f, 2.35f, 0}, {.21f, 3.2f, 4.2f}, pine);
        if (bay.item.mesh == CAKE) {
            trim({1.25f, 1.72f, 0}, {.1f, .09f, 4.22f}, ice);
            for (float side : {-1.f, 1.f})
                trim({1.25f, 1.2475f, side * 2.06f}, {.1f, .855f, .1f}, glass);
            for (int j = -2; j <= 2; j++)
                for (int k = 0; k < 2; k++)
                    put(bay.item, -44.4f + k * .85f, 1.5f, z + j * .82f, red);
            stocked();
        } else {
            constexpr Float3 basket_size{1.25f, .55f, .76f};
            for (int k = -2; k <= 2; k++) {
                prop(block(basket_size), {-43.6f, 1.775f, z + k * .83f}, basket_size, pine, BASKET, 2);
                for (int j = -1; j <= 1; j++)
                    put(bay.item, -43.6f + .34f * j, 2.05f, z + k * .83f, pine);
            }
            stocked();
        }
    }
    struct Counter {
        Product &product;
        Stand stand;
        uint32_t color;
        float dx, dz;
    };
    const Counter counters[] = {
        {.product = goods.steaks, .stand = butcher_counter, .color = red, .dx = .78f, .dz = .8f},
        {.product = goods.fish, .stand = fish_counter, .color = ice, .dx = .76f, .dz = .84f},
    };
    int index = 0;
    for (const auto &counter : counters) {
        for (int bay = 0; bay < 4; ++bay) {
            float z = -7 - index++ * 4.62f;
            bool fish = counter.product.mesh == FISH;
            stand({-43, .87f, z}, counter.stand);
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
                    put(counter.product, -43 + a * counter.dx, 1.74f, z + k * counter.dz, counter.color);
                }
            stocked();
        }
    }
}

void Store::chilled() {
    struct Dairy {
        Product &item;
        int cases, columns, rows;
        uint32_t color;
    };
    const Dairy dairy[] = {
        {.item = goods.milk, .cases = 10, .columns = 5, .rows = 3, .color = 0x378af1},
        {.item = goods.cheese, .cases = 6, .columns = 4, .rows = 2, .color = yellow},
        {.item = goods.eggs, .cases = 6, .columns = 8, .rows = 4, .color = cream},
    };
    auto fridge = [&](int i) {
        float x = -43.5f + i * 2.19f;
        stand({x, 2, -45.64f}, fridge_case);
        trim({0, 0, 1.11f}, {1.95f, 3.85f, 1}, COLD | ice, PANEL);
        trim({0, 0, 1.15f}, {1.77f, 3.49f, 1}, COLD | glass, PANEL);
        for (int level = 0; level < 4; level++)
            trim({0, -1.66f + level * .82f, 1.19f}, {1.87f, .13f, 1}, COLD | cream, PANEL);
        trim({.8f, -.11f, 1.27f}, {.09f, 1.32f, .24f}, navy);
        return x;
    };
    constexpr int frozen_cases = 9;
    int index = 0;
    while (index < frozen_cases)
        fridge(index++);
    for (const auto &section : dairy) {
        for (int i = 0; i < section.cases; ++i) {
            float x = fridge(index++);
            stand({x, .59f, -43.86f}, dairy_table);
            objects.back().instance.size.y = 1.06f;
            objects.back().instance.position.y = -.06f;
            trim({0, .53f, 0}, {2.18f, .12f, 1.25f}, COLD | ice);
            for (int a = 0; a < section.columns; ++a)
                for (int b = 0; b < section.rows; ++b)
                    put(section.item, x + ((a + .5f) / section.columns - .5f) * 2.05f, 1.18f,
                        -43.86f + ((b + .5f) / section.rows - .5f) * 1.18f, section.color);
            stocked();
        }
    }
    for (int i = 0; i < 14; i++) {
        float z = -29 + i * 2.48f;
        stand({45.6f, 1.94f, z}, upright_freezer);
        trim({0, 0, 1}, {2.28f, 3.72f, .14f}, ice, FRIDGE);
        trim({0, .37f, 1.105f}, {1.99f, 2.26f, 1}, COLD | glass, PANEL);
        trim({.87f, .26f, 1.16f}, {.08f, 1.24f, .11f}, navy);
    }
    for (int k = 0; k < 6; k++) {
        float z = -24 + k * 5;
        stand({37, .84f, z}, chest_freezer);
        trim({0, .8f, 0}, {2.79f, .19f, 4.8f}, COLD | cream);
        for (float s : {-1.f, 1.f}) {
            trim({0, .93f, s * 1.16f}, {2.54f, .09f, 2.17f}, COLD | glass);
            trim({0, .99f, s * .22f}, {.62f, .08f, .11f}, navy);
        }
    }
}
