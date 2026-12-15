#include "store.h"

using namespace tumble;
using namespace layout;

static constexpr uint32_t colors[] = {0xf44b48, 0xffbc35, 0x45bf9e, 0x4694ef, 0xfd7643};

struct Aisle {
    const char *name;
    float x;
    uint32_t color;
    Product &first;
    Product &second = first;
    Product &endcap = first;
};

static Ref<Shape> rack_shape() {
    auto board = Store::block(board_size);
    auto back = Store::block({.12f, 3.4f, board_size.z});
    auto end = Store::block({1.21f, 3.4f, .1f});
    CompoundShapeSettings::Child parts[shelf_levels + 3];
    parts[0] = {vec3f::make(0, 1.7f, 0), quatf::identity(), back};
    for (int level = 0; level < shelf_levels; ++level)
        parts[level + 1] = {vec3f::make(0, bottom_shelf + shelf_pitch * level, 0), quatf::identity(), board};
    parts[shelf_levels + 1] = {vec3f::make(0, 1.7f, -2.9f), quatf::identity(), end};
    parts[shelf_levels + 2] = {vec3f::make(0, 1.7f, 2.9f), quatf::identity(), end};
    return compound::create({parts, shelf_levels + 3});
}

void Store::hang_sign(BodyId body, float x) {
    Vec3f pivot = vec3f::make(x, ceiling_height, SIGN_ROW);
    hinge_constraint::create(world, ceiling, body,
                             {.point_a = pivot,
                              .point_b = pivot,
                              .hinge_axis_a = vec3f::axis_x(),
                              .hinge_axis_b = vec3f::axis_x(),
                              .normal_axis_a = vec3f::axis_y(),
                              .normal_axis_b = vec3f::axis_y(),
                              .limits_min = -1.1f,
                              .limits_max = 1.1f});
}

static void fill_rack(Store &store, const Aisle &aisle, int section, float z) {
    constexpr float shelf_length = 5.55f, display_length = 5.56f, gap = .034f, first_level = .256f;
    for (int level = 0; level < shelf_levels; level++) {
        Product &item = (section + level) % 2 ? aisle.second : aisle.first;
        int count = int(shelf_length / (item.size.z + gap));
        for (float side : {-1.f, 1.f}) {
            for (int i = 0; i < count; i++) {
                auto color = level % 2 ? aisle.color : colors[(section + level + i / 4) % std::size(colors)];
                if (item.mesh == TOY) color = colors[(level + i) % std::size(colors)];
                const float offset = ((i + .5f) / count - .5f) * display_length;
                store.put(item, aisle.x + side * .37f, first_level + shelf_pitch * level, z + offset, color);
            }
        }
    }
}

static void endcap(Store &store, const Aisle &aisle, int index, float end) {
    store.stand({aisle.x, .19f, end}, {.size = {2.44f, .38f, 1.85f}, .color = aisle.color, .kg = 36});
    Product &item = aisle.endcap;
    const float spacing = item.size.x + .024f;
    int width = int(2.35f / spacing);
    for (int row = 0; row < 5; row++) {
        int count = width - (item.mesh == CAN ? row : row / 3);
        for (int i = 0; i < count; i++)
            for (int j : {-1, 1})
                store.put(item, aisle.x + (i - (count - 1) * .5f) * spacing, .38f + row * item.size.y, end + j * .39f,
                          row % 2 ? aisle.color : colors[(i / 3 + index) % std::size(colors)]);
    }
    store.stocked();
}

void Store::aisles() {
    const Aisle rows[] = {
        {.name = "BREAKFAST", .x = -24.5f, .color = 0xf5ac29, .first = goods.flakes, .second = goods.juice},
        {.name = "CANS", .x = -17.5f, .color = 0xe54742, .first = goods.cans},
        {.name = "PASTA", .x = -10.5f, .color = 0x358a51, .first = goods.pasta, .second = goods.ketchup},
        {.name = "SNACKS", .x = -3.5f, .color = 0xed6735, .first = goods.chips},
        {.name = "DRINKS", .x = 3.5f, .color = 0x3094c6, .first = goods.soda, .second = goods.cans, .endcap = goods.water},
        {.name = "CLEANING", .x = 10.5f, .color = 0x339991, .first = goods.cleaner},
        {.name = "PETS", .x = 17.5f, .color = 0xb56e46, .first = goods.kibble},
        {.name = "PARTY", .x = 24.5f, .color = 0xb54885, .first = goods.balls},
    };
    const auto sign = block(sign_size);
    int number = 0;
    for (const Aisle &aisle : rows) {
        float x = aisle.x;
        BodyId body = spawn(sign, {x, 7, SIGN_ROW}, 9);
        hang_sign(body, x);
        size_t first = objects.size();
        sign_details(number++, aisle.name);
        attach(body, first);
    }

    const auto rack = rack_shape();
    constexpr float sections[] = {-21, -14, -7, 6, 13};
    for (int index = 0; index < int(std::size(rows)); ++index) {
        const auto &aisle = rows[index];
        float x = aisle.x;
        for (int section = 0; section < int(std::size(sections)); ++section) {
            float z = sections[section];
            BodyId shelf = spawn(rack, {x, 0, z}, 185, MotionQuality::DISCRETE);
            size_t details = objects.size();
            rack_details(aisle.color);
            attach(shelf, details);
            size_t stock = objects.size();
            fill_rack(*this, aisle, section, z);
            fixtures.push_back({.body = shelf,
                                .first = details,
                                .half_size = {.61f, 1.7f, 2.95f},
                                .stock_begin = stock,
                                .stock_end = objects.size(),
                                .tip_on_impact = true});
        }
        for (float end : {-25.f, 17.f})
            endcap(*this, aisle, index, end);
    }
}

void Store::promotions() {
    struct Stack {
        Product &product;
        float z;
        int rows, width, depth, taper;
        float spacing_x, spacing_z;
        uint32_t even, odd;
    };
    const Stack stacks[] = {
        {.product = goods.cans,
         .z = 27,
         .rows = 10,
         .width = 18,
         .depth = 3,
         .taper = 1,
         .spacing_x = .355f,
         .spacing_z = .36f,
         .even = colors[0],
         .odd = colors[1]},
        {.product = goods.water,
         .z = 0,
         .rows = 7,
         .width = 6,
         .depth = 2,
         .taper = 0,
         .spacing_x = .85f,
         .spacing_z = .64f,
         .even = 0x2b5aaf,
         .odd = 0x32aeeb},
    };
    static_assert(std::size(stacks) == display_count);
    for (size_t index = 0; index < std::size(stacks); ++index) {
        const Stack &stack = stacks[index];
        for (int row = 0; row < stack.rows; ++row) {
            int width = stack.width - row * stack.taper;
            for (int i = 0; i < width; ++i)
                for (int j = 0; j < stack.depth; ++j) {
                    float x = (i - (width - 1) * .5f) * stack.spacing_x;
                    float z = stack.z + (j - (stack.depth - 1) * .5f) * stack.spacing_z;
                    BodyId body = put(stack.product, x, stack.product.size.y * row, z, row % 2 ? stack.odd : stack.even);
                    displays[index].push_back(body);
                }
        }
    }
    for (float side : {-1.f, 1.f}) {
        shelving({side * 16.f, 0, -38}, soda_rack);
        for (int level = 0; level < soda_rack.levels; ++level)
            for (int i = 0; i < 6; i++)
                for (int j = -2; j <= 2; j++)
                    put(goods.soda, side * 16 + (i - 2.5f) * .37f, .33f + level * soda_rack.pitch, -38 + j * .37f,
                        colors[level]);
        stocked();
        float x = side * 4.55f;
        pallet(x, 0, 27);
        for (int layer = 0; layer < 3; layer++)
            for (int i = 0; i < 3 - layer; i++)
                for (int j = 0; j < 3 - layer; j++)
                    put(goods.melons, x + (i - 1 + layer * .5f) * .7f, pallet_height + layer * .481f,
                        27 + (j - 1 + layer * .5f) * .7f, 0x61b740);
        stocked();
    }
}
