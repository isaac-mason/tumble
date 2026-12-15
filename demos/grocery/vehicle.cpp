#include "store.h"

#include <cmath>

using namespace tumble;

static const Vec3f spawn_position = vec3f::make(0, 1.15f, 37.8f);
static constexpr float MASS = 2200;

Store::Store(World &world, uint32_t moving, uint32_t fixed)
    : world(world), moving(moving), fixed(fixed), road(filter::create(world.settings.layers)),
      ray(cast_ray::create_collector(CollectorKind::CLOSEST)) {
    build();
    filter::disable_object_layer(road, world.settings.layers, moving);
    Ref<Shape> chassis = box::create({.half_extents = vec3f::make(1.37f, 0.85f, 2.68f)});
    truck = rigid_body::create(world, {.shape = chassis,
                                       .object_layer = moving,
                                       .motion_type = MotionType::DYNAMIC,
                                       .position = spawn_position,
                                       .motion_quality = MotionQuality::LINEAR_CAST,
                                       .allowed_degrees_of_freedom = dof::DOF_TRANSLATION_ONLY | dof::ROTATION_Y,
                                       .linear_damping = 0.12f,
                                       .angular_damping = 1.3f,
                                       .friction = 0.16f,
                                       .observes_contacts = true,
                                       .mass = MASS});
    ++bodies;
    rigid_body::sleep(world, truck);
    views.resize(world.bodies.pool.length);
    for (size_t i = 0; i < objects.size(); i++) {
        const auto id = objects[i].body;
        if (id == body_id::INVALID_BODY_ID) continue;
        auto &view = views[body_id::index(id)];
        if (!view.first) view.first = 5 + i;
        view.end = 6 + i;
    }
}

static Vec3f mount(int i) { return vec3f::make(i % 2 ? 1.04f : -1.04f, 0, i < 2 ? -1.64f : 1.44f); }

void Store::drive(unsigned keys) {
    if (keys & RESET) {
        rigid_body::set_transform(world, truck, spawn_position, quatf::identity(), true);
        rigid_body::set_linear_velocity(world, truck, vec3f::zero());
        rigid_body::set_angular_velocity(world, truck, vec3f::zero());
        steer = spin = 0;
    }
    slide_doors(keys & RESET);
    sliding = false;
    approach_speed = 0;
    approach = vec3f::zero();
    if (!keys && rigid_body::is_sleeping(world, truck)) return;
    const Vec3f center = rigid_body::get_position(world, truck);
    const Quatf rotation = rigid_body::get_quaternion(world, truck);
    const Vec3f forward = vec3f::transform_quat(vec3f::negate(vec3f::axis_z()), rotation);
    approach = rigid_body::get_linear_velocity(world, truck);
    const float speed = vec3f::dot(approach, forward);
    approach_speed = std::abs(speed);
    const int turn = !!(keys & LEFT) - !!(keys & RIGHT);
    const int gas = !!(keys & GAS) - !!(keys & REVERSE);
    steer += (turn * 0.63f / (1 + 0.04f * std::abs(speed)) - steer) * 0.2f;
    spin -= speed * STEP / 0.58f;
    for (int i = 0; i < 4; ++i) {
        const Vec3f origin = vec3f::add(center, vec3f::transform_quat(mount(i), rotation));
        const Vec3f down = vec3f::negate(vec3f::axis_y());
        cast_ray::reset(ray);
        query::cast_ray(world, ray, cast_ray::default_settings(), {origin, down, 1.42f}, road);
        const CastRayHit *hit = cast_ray::hit(ray);
        if (!hit) {
            travel[i] = 1.42f;
            continue;
        }
        travel[i] = 1.42f * hit->fraction;
        const Vec3f velocity = rigid_body::get_velocity_at_point(world, truck, origin);
        const float spring = scalar::clamp((1.25f - travel[i]) * 98.1f - vec3f::y(velocity) * 17, 0, 45);
        const Quatf wheel = quatf::multiply(rotation, quatf::set_axis_angle(vec3f::axis_y(), i < 2 ? steer : 0));
        const Vec3f axle = vec3f::transform_quat(vec3f::axis_x(), wheel);
        const Vec3f direction = vec3f::cross(vec3f::axis_y(), axle);
        const bool brake = keys & BRAKE;
        if (i >= 2 && ((brake && std::abs(speed) > 1.5f) || std::abs(vec3f::dot(velocity, axle)) > 1.2f)) sliding = true;
        const float grip = brake && i >= 2 ? 3 : 26;
        const float lateral = scalar::clamp(-vec3f::dot(velocity, axle) * 14, -grip, grip);
        const float drive = brake ? scalar::clamp(-speed * 6, -23, 23) : gas * 16 - speed * (gas ? 0.56f : 0.85f);
        Vec3f force = vec3f::scale_and_add(vec3f::scale(axle, lateral), direction, drive);
        force = vec3f::with_y(force, spring);
        rigid_body::add_impulse_at_position(world, truck, vec3f::scale(force, MASS * STEP / 4), origin);
    }
}

void Store::snapshot(Frame &frame) const {
    frame.impacts = impacts;
    frame.sliding = sliding;
    frame.bodies = bodies;
    frame.awake = world::get_num_active_bodies(world);
    frame.count = 0;
    const Vec3f center = rigid_body::get_position(world, truck);
    const Quatf rotation = rigid_body::get_quaternion(world, truck);
    Instance &car = frame.instances[frame.count++];
    vec3f::store(car.position, center);
    quatf::store(car.rotation, rotation);
    car.position.y += 0.28f;
    car.size = {2.85f, 2.09f, 5.42f};
    car.color = 0xff2856ff;
    car.mesh = TRUCK;
    for (int i = 0; i < 4; ++i) {
        Instance &wheel = frame.instances[frame.count++];
        Vec3f local = vec3f::with_y(mount(i), 0.58f - (travel[i] ? travel[i] : 1.15f));
        vec3f::store(wheel.position, vec3f::add(center, vec3f::transform_quat(local, rotation)));
        Quatf yaw = quatf::set_axis_angle(vec3f::axis_y(), i < 2 ? steer : 0);
        quatf::store(wheel.rotation,
                     quatf::multiply(rotation, quatf::multiply(yaw, quatf::set_axis_angle(vec3f::axis_x(), spin))));
        wheel.size = {i % 2 ? 0.5f : -0.5f, 1.16f, 1.16f};
        wheel.color = 0xff39271e;
        wheel.mesh = WHEEL;
    }
    frame.fixture_count = 0;
    for (const Fixture &fixture : fixtures)
        frame.fixtures[frame.fixture_count++] = {frame.count + int(fixture.details), fixture.half_size};

    frame.caster_count = 1;
    frame.casters[0] = 0;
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
