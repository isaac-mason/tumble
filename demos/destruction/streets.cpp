#include "city.h"

#include "samples/app/vec.h"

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

static void car(City &city, uint32_t paint) {
    auto &items = city.instances;
    items.push_back(model({.center = {0, -.15f, 0}, .size = {4.4f, .64f, 1.9f}, .color = paint}));
    items.push_back(model({.center = {-.2f, .47f, 0}, .size = {2.45f, .6f, 1.65f}, .color = 0x284266, .surface = WINDOW}));
    items.push_back(model({.center = {-.2f, .84f, 0}, .size = {2.55f, .14f, 1.75f}, .color = paint}));
    for (float side : {-1.f, 1.f}) {
        items.push_back(
            model({.center = {2.23f, -.09f, side * .64f}, .size = {.06f, .22f, .44f}, .color = 0xffeb9a, .surface = GLOW}));
        for (float x : {-1.38f, 1.38f}) {
            Instance wheel =
                model({.center = {x, -.43f, side * .91f}, .size = {.74f, .32f, .74f}, .color = 0x27243b, .mesh = DRUM});
            wheel.rotation = vec::quat_axis_angle({1, 0, 0}, 1.570796f);
            items.push_back(wheel);
        }
    }
}

static void tree(City &city) {
    auto &items = city.instances;
    items.push_back(model({.center = {0, -.8f, 0}, .size = {.42f, 3.4f, .42f}, .color = 0x835452}));
    items.push_back(
        model({.center = {0, 1.15f, 0}, .size = {3.65f, 2.1f, 3.65f}, .color = 0x258068, .surface = CANOPY, .mesh = DRUM}));
    items.push_back(
        model({.center = {.3f, 2.77f, .16f}, .size = {2.68f, 1.14f, 2.68f}, .color = 0x81bd53, .surface = CANOPY, .mesh = DRUM}));
}

static void streetlight(City &city) {
    auto &items = city.instances;
    items.push_back(model({.center = {}, .size = {.19f, 6, .19f}, .color = 0x3d4c69}));
    items.push_back(model({.center = {0, 3.12f, .85f}, .size = {.38f, .24f, 2.1f}, .color = 0x43526e}));
    items.push_back(model({.center = {0, 2.89f, 1.33f}, .size = {.46f, .22f, 1.06f}, .color = 0xffedaa, .surface = GLOW}));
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

    int beginning = int(instances.size());
    auto park = [&](Float3 center, Ref<Shape> shape, float mass) {
        BodyId id = rigid_body::create(world, {.shape = shape,
                                               .object_layer = moving,
                                               .motion_type = MotionType::DYNAMIC,
                                               .position = vec3f::load(center),
                                               .angular_damping = .58f,
                                               .friction = .65f,
                                               .mass = mass});
        rigid_body::sleep(world, id);
        props.push_back({.body = id, .first = beginning, .end = int(instances.size())});
        beginning = int(instances.size());
    };
    auto box_shape = [](Float3 size) -> Ref<Shape> {
        return box::create({.half_extents = vec3f::scale(vec3f::load(size), .5f)});
    };
    Ref<Shape> trunk = box_shape({.42f, 2.6f, .42f});
    Ref<Shape> leaves = cylinder::create({.half_height = 1.6f, .radius = 1.74f, .sides = 12});
    const CompoundShapeSettings::Child parts[] = {
        {.position = vec3f::make(0, -1.2f, 0), .quaternion = quatf::identity(), .shape = trunk},
        {.position = vec3f::make(0, 1.7f, 0), .quaternion = quatf::identity(), .shape = leaves}};
    Ref<Shape> tree_shape = compound::create({.children = parts, .num_children = 2});
    Ref<Shape> barrel = cylinder::create({.half_height = .61f, .radius = .41f, .sides = 12});
    for (const auto &space : cars) {
        car(*this, space.paint);
        park({space.x, .8f, space.z}, box_shape({4.4f, 1.6f, 1.98f}), 760);
    }
    for (float z : {-44.f, 0.f, 44.f}) {
        for (float x : {-37.f, -15.f, 15.f, 37.f}) {
            streetlight(*this);
            park({x, 3, z}, box_shape({.25f, 6, .25f}), 52);
        }
        for (float x : {-32.f, -8.f, 10.f, 32.f}) {
            tree(*this);
            park({x, 2.5f, z - 2}, tree_shape, 110);
        }
    }
    for (float z : {13.f, 39.f}) {
        for (float x : {-6.f, 8.f}) {
            for (int i = 0; i < 3; ++i) {
                instances.push_back(
                    model({.center = {}, .size = {.82f, 1.22f, .82f}, .color = 0xe9513e, .surface = BARREL, .mesh = DRUM}));
                park({x + i, .61f, z}, barrel, 38);
            }
            instances.push_back(model({.center = {}, .size = {1.5f, 1.5f, 1.5f}, .color = 0xd48a48, .surface = WOOD}));
            park({x - 1.5f, .75f, z}, box_shape({1.5f, 1.5f, 1.5f}), 19);
        }
    }
}
