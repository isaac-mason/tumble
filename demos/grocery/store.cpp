#include "store.h"

using namespace tumble;
using namespace layout;

Store::Store(World &world, uint32_t moving, uint32_t fixed)
    : world(world), moving(moving), fixed(fixed), road(filter::create(world.settings.layers)),
      ray(cast_ray::create_collector(CollectorKind::CLOSEST)) {
    objects.reserve(20000);
    interior();
    build_shell();
    entrance();
    checkout_lanes();
    self_checkouts();
    service_desk();
    produce();
    misting_station();
    bakery();
    fresh_counters();
    chilled();
    freezers();
    stockroom_doors();
    stockroom();
    pallet_truck();
    aisles();
    promotions();
    create_truck();

    views.resize(world.bodies.pool.length);
    for (auto it = objects.rbegin(); it != objects.rend(); ++it) {
        if (it->body != body_id::INVALID_BODY_ID) views[body_id::index(it->body)].mesh = it->instance.mesh;
    }
}

void Store::build_shell() {
    auto wall = [&](Float3 p, Float3 size, uint32_t color, Mesh mesh = CUBE) {
        fixed_box(p, size);
        decorate(p, size, color, mesh);
    };
    wall({0, -.5f, 0}, {span + 2, 1, span + 2}, 0xffebce, FLOOR);
    for (float side : {-1.f, 1.f}) {
        wall({side * (WALL + .5f), 5, 0}, {1, ceiling_height, span + 2}, 0x8ad6cc);
        wall({0, 5, side * (WALL + .5f)}, {span, ceiling_height, 1}, 0x8ad6cc);
    }
    ceiling = fixed_box({0, 10.2f, 0}, {span, .4f, span});
}

static uint32_t rgba(uint32_t rgb) { return (rgb & 0xff00ff00) | (rgb & 255) << 16 | ((rgb >> 16) & 255); }

void Store::decorate(Float3 p, Float3 size, uint32_t color, Mesh mesh) {
    objects.push_back({body_id::INVALID_BODY_ID, {p, {0, 0, 0, 1}, size, rgba(color), mesh}});
}

BodyId Store::fixed_box(Float3 position, Float3 size) {
    return rigid_body::create(world, {.shape = block(size),
                                      .object_layer = fixed,
                                      .motion_type = MotionType::STATIC,
                                      .position = vec3f::load(position),
                                      .angular_damping = .6f,
                                      .friction = .42f});
}

BodyId Store::spawn(Shape *shape, Float3 position, float mass, MotionQuality quality) {
    return rigid_body::create(world, {.shape = shape,
                                      .object_layer = moving,
                                      .motion_type = MotionType::DYNAMIC,
                                      .position = vec3f::load(position),
                                      .motion_quality = quality,
                                      .angular_damping = .6f,
                                      .friction = .42f,
                                      .restitution = .28f,
                                      .observes_contacts = true,
                                      .mass = mass});
}

void Store::attach(BodyId body, size_t begin) {
    for (size_t i = begin; i < objects.size(); ++i)
        objects[i].body = body;
    rigid_body::sleep(world, body);
}

BodyId Store::prop(Shape *shape, Float3 p, Float3 size, uint32_t color, Mesh mesh, float mass) {
    BodyId body = spawn(shape, p, mass);
    decorate({}, size, color, mesh);
    objects.back().body = body;
    rigid_body::sleep(world, body);
    return body;
}

Ref<Shape> Store::block(Float3 size) { return box::create({.half_extents = vec3f::scale(vec3f::load(size), 0.5f)}); }

void Store::stand(Float3 p, const Stand &stand) {
    const auto &[size, color, mass, yaw] = stand;
    size_t first = objects.size();
    BodyId body = prop(block(size), p, size, color, CUBE, mass);
    if (yaw) rigid_body::set_quaternion(world, body, quatf::set_axis_angle(vec3f::axis_y(), yaw), false);
    fixtures.push_back({.body = body,
                        .first = first,
                        .half_size = {size.x * .5f, size.y * .5f, size.z * .5f},
                        .stock_begin = objects.size()});
}

void Store::trim(Part part) {
    decorate(part.center, part.size, part.color, part.mesh);
    objects.back().body = fixtures.back().body;
    fixtures.back().stock_begin = objects.size();
}

void Store::stocked() { fixtures.back().stock_end = objects.size(); }

BodyId Store::put(Product &item, float x, float bottom, float z, uint32_t color) {
    Float3 size = item.size;
    auto &shape = item.shape;
    if (!shape) {
        switch (item.collider) {
        case Product::BOX: shape = block(size); break;
        case Product::SPHERE: shape = sphere::create({.radius = size.y * .5f}); break;
        case Product::CAPSULE:
            shape = capsule::create({.half_height_of_cylinder = (size.y - size.x) * .5f, .radius = size.x * .5f});
            break;
        case Product::CYLINDER:
            shape = cylinder::create({.half_height = size.y * .5f, .radius = size.x * .5f, .sides = 8});
            break;
        }
    }
    BodyId body = prop(shape, {x, bottom + size.y * .5f, z}, size, color, item.mesh, item.kg);
    if (item.mesh == TOY) rigid_body::set_restitution(world, body, .91f);
    return body;
}

void Store::snapshot(Frame &frame) const {
    frame.impacts = impacts;
    frame.sliding = sliding;
    frame.bodies = int(views.size());
    frame.awake = world::get_num_active_bodies(world);
    frame.count = 0;
    snapshot_truck(frame);
    frame.fixture_count = 0;
    for (const Fixture &fixture : fixtures)
        frame.fixtures[frame.fixture_count++] = {frame.count + int(fixture.first), fixture.half_size};

    frame.caster_count = 1;
    frame.casters[0] = Frame::truck;
    BodyId previous = body_id::INVALID_BODY_ID;
    Vec3f position = vec3f::zero();
    Quatf orientation = quatf::identity();
    for (const Object &object : objects) {
        Instance &item = frame.instances[frame.count++];
        item = object.instance;
        if (object.body == body_id::INVALID_BODY_ID) continue;
        if (object.body != previous) {
            position = rigid_body::get_position(world, object.body);
            orientation = rigid_body::get_quaternion(world, object.body);
            previous = object.body;
            frame.casters[frame.caster_count++] = frame.count - 1;
        }
        Vec3f local = vec3f::load(item.position);
        vec3f::store(item.position, vec3f::add(position, vec3f::transform_quat(local, orientation)));
        quatf::store(item.rotation, quatf::multiply(orientation, quatf::load(item.rotation)));
    }
}
