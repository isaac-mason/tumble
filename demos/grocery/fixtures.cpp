#include "store.h"

using namespace tumble;
using namespace layout;

void Store::partition(Float3 p, Float3 size, uint32_t color) {
    auto body = fixed_box(p, size);
    size_t first = objects.size();
    decorate(p, size, color);
    fixtures.push_back({.body = body, .first = first, .half_size = {size.x * .5f, size.y * .5f, size.z * .5f}});
}

void Store::pallet(float x, float y, float z) {
    stand({x, y + .16f, z}, pallet_base);
    objects.back().instance.size.y = .26f;
    objects.back().instance.position.y = -.03f;
    for (int i = -3; i <= 3; i++)
        trim({.center = {i * .36f, .13f, 0}, .size = {.31f, .06f, 2.18f}, .color = pine});
    for (float s : {-1.f, 1.f})
        for (float j : {-.6f, .6f})
            trim({.center = {j, -.015f, 1.125f * s}, .size = {.87f, .14f, .05f}, .color = 0x713e2f});
}

void Store::shelving(Float3 p, const Shelving &shelf) {
    const auto &[width, depth, bottom, pitch, levels, color] = shelf;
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
    fixtures.push_back(
        {.body = body, .first = first, .half_size = {width * .5f, height * .5f, depth * .5f}, .stock_begin = objects.size()});
}

void Store::stockroom_doors() {
    constexpr uint32_t partition_color = 0x77859c;
    for (float x : {29.5f, 43.5f}) {
        partition({x, 3.5f, -36}, {7, 7, .35f}, partition_color);
        panel({x, 1, -35.78f}, 7, .26f, yellow);
    }
    partition({26, 3.5f, -41.5875f}, {.3f, 7, 10.825f}, partition_color);
    marquee({36.5f, 6.8f, -35.75f}, 20, 0, "STOCKROOM", navy);
    for (float s : {-1.f, 1.f}) {
        stand({36.5f + s * 1.75f, 2.66f, -36}, stockroom_door);
        constexpr Part door_panels[] = {
            {.center = {0, .85f, 0}, .size = {2.25f, 1.55f, .26f}, .color = navy},
            {.center = {0, .85f, 0}, .size = {2.04f, 1.37f, .32f}, .color = glass},
            {.center = {0, -1.67f, 0}, .size = {3.42f, .64f, .28f}, .color = navy},
        };
        for (const Part &part : door_panels)
            trim(part);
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
}

void Store::stockroom() {
    for (int i = 0; i < 4; i++) {
        float x = 29 + i * 4.9f;
        shelving({x, 0, -45.1f}, warehouse_rack);
        for (int level = 0; level < warehouse_rack.levels; ++level)
            for (int k = -1; k <= 1; k++)
                for (float side : {-.5f, .5f})
                    for (int row = 0; row < 2; row++)
                        put(goods.boxes, x + k * 1.29f, .3f + level * warehouse_rack.pitch + row * goods.boxes.size.y,
                            -45.1f + side, wood);
        stocked();
    }
    for (float x : {28.3f, 44.5f}) {
        for (int i = 0; i < 3; i++) {
            pallet(x, i * pallet_height, -40);
            if (i > 0) {
                auto &below = fixtures[fixtures.size() - 2];
                below.stock_end = below.stock_begin + 1;
            }
        }
        for (int k = 0; k < 3; k++)
            for (float a : {-.61f, .61f})
                for (float b : {-.5f, .5f})
                    put(goods.boxes, x + a, .96f + k * goods.boxes.size.y, -40 + b, pine);
        stocked();
    }
}

void Store::pallet_truck() {
    stand({31.7f, .26f, -40}, pallet_jack);
    objects.back().instance.size = {1.34f, .25f, .36f};
    objects.back().instance.position.z = -.95f;
    for (float s : {-1.f, 1.f}) {
        trim({.center = {s * .46f, -.06f, .1f}, .size = {.27f, .21f, 2.57f}, .color = yellow});
        trim({.center = {s * .46f, -.18f, 1.17f}, .size = {.2f, .17f, .22f}, .color = navy});
        trim({.center = {s * .46f, 0, -.95f}, .size = {.36f, .54f, .51f}, .color = navy});
    }
    constexpr Part handle[] = {
        {.center = {0, .4f, -1}, .size = {1.44f, .55f, .53f}, .color = yellow},
        {.center = {0, 1.13f, -1}, .size = {.12f, 1.33f, .12f}, .color = navy},
        {.center = {0, 1.82f, -1}, .size = {.84f, .13f, .16f}, .color = navy},
    };
    for (const Part &part : handle)
        trim(part);
}
