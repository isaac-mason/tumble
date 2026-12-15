#include "city.h"

#include "draw_math.h"

#include <span>

using namespace tumble;

struct ParkingSpace {
    float x, z;
    uint32_t paint;
};

static constexpr ParkingSpace cars[] = {
    {.x = -10, .z = 2, .paint = 0xff4d36},  {.x = 3, .z = 2, .paint = 0xffbd28},     {.x = 11, .z = 2, .paint = 0x2999ad},
    {.x = -17, .z = 10, .paint = 0xe4e0b9}, {.x = 16, .z = 10, .paint = 0xc6495b},   {.x = -7, .z = 46, .paint = 0x35adc1},
    {.x = 16, .z = 46, .paint = 0xf85142},  {.x = 30, .z = 46, .paint = 0x593753},   {.x = -30, .z = 2, .paint = 0xf65045},
    {.x = 36, .z = 2, .paint = 0x5ba8bb},   {.x = -12, .z = -34, .paint = 0xfccc52}, {.x = 8, .z = -34, .paint = 0xffffff}};

static constexpr Part tree[] = {
    {.center = {0, -.8f, 0}, .size = {.42f, 3.4f, .42f}, .color = 0x835452},
    {.center = {0, 1.15f, 0}, .size = {3.65f, 2.1f, 3.65f}, .color = 0x258068, .surface = CANOPY, .mesh = DRUM},
    {.center = {.3f, 2.77f, .16f}, .size = {2.68f, 1.14f, 2.68f}, .color = 0x81bd53, .surface = CANOPY, .mesh = DRUM},
};

static constexpr Part streetlight[] = {
    {.center = {}, .size = {.19f, 6, .19f}, .color = 0x3d4c69},
    {.center = {0, 3.12f, .85f}, .size = {.38f, .24f, 2.1f}, .color = 0x43526e},
    {.center = {0, 2.89f, 1.33f}, .size = {.46f, .22f, 1.06f}, .color = 0xffedaa, .surface = GLOW},
};

static constexpr Float3 barrel_size{.82f, 1.22f, .82f}, crate_size{1.5f, 1.5f, 1.5f};
static constexpr Part barrel[] = {
    {.center = {}, .size = barrel_size, .color = 0xe9513e, .surface = BARREL, .mesh = DRUM},
};

static constexpr Part crate[] = {
    {.center = {}, .size = crate_size, .color = 0xd48a48, .surface = WOOD},
};

static Ref<Shape> box_shape(Float3 size) { return box::create({.half_extents = vec3f::scale(vec3f::load(size), .5f)}); }

static Ref<Shape> tree_shape() {
    Ref<Shape> trunk = box_shape({.42f, 2.6f, .42f});
    Ref<Shape> leaves = cylinder::create({.half_height = 1.6f, .radius = 1.74f, .sides = 12});
    const CompoundShapeSettings::Child parts[] = {
        {.position = vec3f::make(0, -1.2f, 0), .quaternion = quatf::identity(), .shape = trunk},
        {.position = vec3f::make(0, 1.7f, 0), .quaternion = quatf::identity(), .shape = leaves}};
    return compound::create({.children = parts, .num_children = std::size(parts)});
}

struct StreetProp {
    Ref<Shape> shape;
    float mass;
    std::span<const Part> parts;
};

static void place(City &city, Float3 center, const StreetProp &prop) {
    BodyId body = rigid_body::create(city.world, {.shape = prop.shape,
                                                  .object_layer = city.moving,
                                                  .motion_type = MotionType::DYNAMIC,
                                                  .position = vec3f::load(center),
                                                  .angular_damping = .58f,
                                                  .friction = .65f,
                                                  .mass = prop.mass});
    rigid_body::sleep(city.world, body);

    const int first = int(city.instances.size());
    for (const Part &part : prop.parts)
        city.instances.push_back(model(part));
    city.props.push_back({.body = body, .first = first, .end = int(city.instances.size())});
}

static void park(City &city, const ParkingSpace &space) {
    constexpr Float3 size{4.4f, 1.6f, 1.98f};
    auto headlight = [](float z) {
        return Part{.center = {2.23f, -.09f, z}, .size = {.06f, .22f, .44f}, .color = 0xffeb9a, .surface = GLOW};
    };
    auto wheel = [](float x, float z) {
        return Part{.center = {x, -.43f, z},
                    .size = {.74f, .32f, .74f},
                    .color = 0x27243b,
                    .mesh = DRUM,
                    .rotation = vec::quat_axis_angle({1, 0, 0}, 1.570796f)};
    };
    const Part car[] = {
        {.center = {0, -.15f, 0}, .size = {size.x, .64f, 1.9f}, .color = space.paint},
        {.center = {-.2f, .47f, 0}, .size = {2.45f, .6f, 1.65f}, .color = 0x284266, .surface = WINDOW},
        {.center = {-.2f, .84f, 0}, .size = {2.55f, .14f, 1.75f}, .color = space.paint},
        headlight(-.64f),
        wheel(-1.38f, -.91f),
        wheel(1.38f, -.91f),
        headlight(.64f),
        wheel(-1.38f, .91f),
        wheel(1.38f, .91f),
    };
    place(city, {space.x, size.y / 2, space.z}, {.shape = box_shape(size), .mass = 760, .parts = car});
}

void City::streets() {
    Ref<Shape> ground = box::create({.half_extents = vec3f::make(180, 1, 180)});
    rigid_body::create(world, {.shape = ground,
                               .object_layer = fixed,
                               .motion_type = MotionType::STATIC,
                               .position = vec3f::make(0, -1, 0),
                               .friction = .7f});
    instances.push_back(model({.center = {}, .size = {360, 1, 360}, .color = 0, .surface = ROAD, .mesh = FLOOR}));
    instances.push_back(model({.center = {}, .size = {500, 500, 500}, .color = 0, .surface = SKY}));

    const StreetProp trees{.shape = tree_shape(), .mass = 110, .parts = tree};
    const StreetProp barrels{
        .shape = cylinder::create({.half_height = barrel_size.y / 2, .radius = barrel_size.x / 2, .sides = 12}),
        .mass = 38,
        .parts = barrel};
    const StreetProp lights{.shape = box_shape({.25f, 6, .25f}), .mass = 52, .parts = streetlight};
    const StreetProp crates{.shape = box_shape(crate_size), .mass = 19, .parts = crate};
    for (const auto &space : cars)
        park(*this, space);
    for (float z : {-44.f, 0.f, 44.f}) {
        for (float x : {-37.f, -15.f, 15.f, 37.f})
            place(*this, {x, 3, z}, lights);
        for (float x : {-32.f, -8.f, 10.f, 32.f})
            place(*this, {x, 2.5f, z - 2}, trees);
    }
    for (float z : {13.f, 39.f}) {
        for (float x : {-6.f, 8.f}) {
            for (int i = 0; i < 3; ++i)
                place(*this, {x + i, barrel_size.y / 2, z}, barrels);
            place(*this, {x - crate_size.x, crate_size.y / 2, z}, crates);
        }
    }
}
