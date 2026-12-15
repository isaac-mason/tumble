#include "layout.h"
#include "draw_math.h"

using namespace tumble;
using namespace layout;

Ref<Shape> box_shape(Float3 size) {
    return box::create({.half_extents = vec3f::scale(vec3f::load(size), .5f)});
}

BodyId Village::place(Float3 center, const Object &object) {
    BodyId body = rigid_body::create(world, {.shape = object.shape, .object_layer = moving, .motion_type = MotionType::DYNAMIC,
        .position = vec3f::load(center), .friction = .64f, .mass = object.mass});
    const int first = int(instances.size());
    for (Part part : object.parts) instances.push_back(model(part));
    props.push_back({.body = body, .first = first, .end = int(instances.size())});
    return body;
}

struct Stall {
    float x, z;
    uint32_t cloth, fruit;
};

static constexpr Stall stalls[] = {
    {.x = -5.2f, .z = 6, .cloth = scarlet, .fruit = 0x96d536},
    {.x = 5.3f, .z = 6, .cloth = 0x1b9c9c, .fruit = 0xff5f24},
    {.x = 6, .z = -2, .cloth = 0x8f4697, .fruit = gold},
    {.x = -6, .z = -2, .cloth = 0xd9771c, .fruit = scarlet},
};

static void stall(Village &v, Stall s) {
    std::vector<Part> parts;
    for (float x : {-1.6f, 1.6f})
        for (float z : {-.7f, .7f})
            parts.push_back({.center = {x, 0, z}, .size = {.14f, 2.8f, .14f}, .color = oak});
    parts.push_back({.center = {0, -.88f, 0}, .size = {3.52f, 1.04f, 1.46f}, .color = pine, .surface = WOOD});
    parts.push_back({.center = {0, -.3f, 0}, .size = {3.75f, .16f, 1.8f}, .color = canvas});
    for (int i = -3; i <= 3; ++i) {
        const uint32_t stripe = i % 2 ? s.cloth : canvas;
        parts.push_back({.center = {i * .56f, 1.38f, 0}, .size = {.56f, .16f, 2.6f},
                         .color = stripe, .rotation = vec::quat_axis_angle({1, 0, 0}, .16f)});
        parts.push_back({.center = {i * .56f, 1, 1.26f}, .size = {.56f, .4f, .12f}, .color = stripe});
        for (int row = -1; row <= 1; ++row)
            parts.push_back({.center = {i * .44f, -.02f, row * .41f}, .size = {.4f, .4f, .4f},
                             .color = row ? s.fruit : gold, .mesh = BALL});
    }
    v.place({s.x, 1.4f, s.z}, {.shape = box_shape({3.6f, 2.8f, 1.6f}), .mass = 104, .parts = parts});
}

static void cart(Village &v, Float3 center) {
    const Float4 axle = vec::quat_axis_angle({1, 0, 0}, quarter_turn);
    std::vector<Part> parts = {
        {.center = {0, -.1f, 0}, .size = {2.8f, .24f, 1.5f}, .color = oak},
        {.center = {0, .35f, 0}, .size = {2.7f, .68f, 1.4f}, .color = pine, .surface = WOOD},
    };
    for (float side : {-1.f, 1.f}) {
        parts.push_back({.center = {0, -.24f, .8f * side}, .size = {1.3f, .2f, 1.3f},
                         .color = oak, .mesh = DRUM, .rotation = axle});
        parts.push_back({.center = {0, -.24f, .94f * side}, .size = {.4f, .14f, .4f},
                         .color = gold, .mesh = DRUM, .rotation = axle});
        parts.push_back({.center = {2, 0, .6f * side}, .size = {2, .16f, .16f}, .color = oak});
    }
    v.place(center, {.shape = box_shape({2.8f, 1.78f, 1.9f}), .mass = 80, .parts = parts});
}

static void landscape(Village &v) {
    const Float3 size = {cliff * 2, 28, cliff * 2};
    auto hill = box_shape(size);
    rigid_body::create(v.world, {.shape = hill, .object_layer = v.fixed, .motion_type = MotionType::STATIC,
                                 .position = vec3f::make(0, -14, 0), .friction = .74f});
    auto valley = box_shape({660, 2, 660});
    rigid_body::create(v.world, {.shape = valley, .object_layer = v.fixed, .motion_type = MotionType::STATIC,
                                 .position = vec3f::make(0, -32, 0)});
    v.instances.push_back(model({.center = {}, .size = {size.x, 1, size.z}, .color = 0, .mesh = FLOOR}));
    v.instances.push_back(model({.center = {0, -14.01f, 0}, .size = size, .color = 0x775365, .surface = BRICKS}));
    v.instances.push_back(model({.center = {}, .size = {450, 450, 450}, .color = 0, .surface = SKY}));
    constexpr Part tree[] = {
        {.center = {0, -.6f, 0}, .size = {.58f, 3.8f, .58f}, .color = oak},
        {.center = {0, .72f, 0}, .size = {3.7f, 2.2f, 3.7f}, .color = 0x24705b, .surface = CANOPY, .mesh = DRUM},
        {.center = {0, 2, 0}, .size = {2.8f, 1.8f, 2.8f}, .color = 0x58a245, .surface = CANOPY, .mesh = DRUM},
        {.center = {0, 3, 0}, .size = {1.65f, 1.25f, 1.65f}, .color = 0x97c649, .mesh = DRUM},
    };
    for (float side : {-1.f, 1.f})
        for (int i = 0; i < 15; ++i)
            v.place({side * (26 + sinf(i * 9.f)), 2.5f, 3.7f * (i - 7)},
                    {.shape = box_shape({1, 5, 1}), .mass = 160, .parts = tree});
}

void Village::market() {
    landscape(*this);
    for (auto s : stalls) stall(*this, s);
    cart(*this, {-4.6f, .89f, 11});
    cart(*this, {5.7f, .89f, 12});
    constexpr Part crate[] = {{.center = {}, .size = {.94f, .94f, .94f}, .color = 0xd38243, .surface = WOOD}};
    constexpr Part barrel[] = {{.center = {}, .size = {.84f, 1.2f, .84f}, .color = pine, .surface = BARREL, .mesh = DRUM}};
    constexpr Part hay[] = {{.center = {}, .size = {1.55f, .75f, 1}, .color = 0xf4b739, .surface = STRAW}};
    constexpr Part lamp[] = {
        {.center = {0, -.3f, 0}, .size = {.19f, 2.6f, .19f}, .color = oak},
        {.center = {0, .86f, 0}, .size = {.63f, .14f, .63f}, .color = slate},
        {.center = {0, 1.2f, 0}, .size = {.43f, .62f, .43f}, .color = 0xffdb62, .surface = LANTERN},
        {.center = {0, 1.56f, 0}, .size = {.68f, .12f, .68f}, .color = slate},
        {.center = {0, 1.7f, 0}, .size = {.33f, .22f, .33f}, .color = gold},
    };
    const Object keg = {.shape = cylinder::create({.half_height = .6f, .radius = .42f, .sides = 12}), .mass = 32, .parts = barrel};
    const Object box = {.shape = box_shape(crate[0].size), .mass = 19, .parts = crate};
    const Object bale = {.shape = box_shape(hay[0].size), .mass = 12, .parts = hay};
    for (float side : {-1.f, 1.f}) {
        for (float z : {-6.f, 3.f, 14.f})
            place({side * 3.4f, 1.6f, z}, {.shape = box_shape({.28f, 3.2f, .28f}), .mass = 47, .parts = lamp});
        for (float z : {-5.f, 1.f, 9.f, 16.f}) {
            for (int i = 0; i < 3; ++i) {
                place({side * (4.6f + i), .6f, z}, keg);
                for (int row = 0; row <= i; ++row)
                    place({side * (4.6f + i), .47f + row * .95f, z - 1}, box);
                for (int row = 0; row < 3 - i; ++row)
                    place({side * ((z == 9 ? 14.f : 16.5f) + i * 1.6f), .375f + row * .76f, z - 2}, bale);
            }
        }
    }
}
