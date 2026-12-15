#include "store.h"

#include <cmath>

using namespace tumble;

static const Vec3f spawn_position = vec3f::make(0, 1.15f, 37.8f);
static constexpr float truck_mass = 2200;
static constexpr float wheel_radius = .58f;
static constexpr float suspension_length = 1.42f;
static constexpr float spring_rest = 1.25f;
static constexpr float spring_rate = 98.1f;
static constexpr float damping = 17;
static constexpr int wheel_count = 4;
static constexpr float wheelbase_front = -1.64f, wheelbase_rear = 1.44f, half_track = 1.04f;

void Store::create_truck() {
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
                                       .mass = truck_mass});
    rigid_body::sleep(world, truck);
}

static Vec3f mount(int i) {
    return vec3f::make(i % 2 ? half_track : -half_track, 0, i < 2 ? wheelbase_front : wheelbase_rear);
}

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

    const int turn = bool(keys & LEFT) - bool(keys & RIGHT);
    const int gas = bool(keys & GAS) - bool(keys & REVERSE);
    steer += (turn * 0.63f / (1 + 0.04f * std::abs(speed)) - steer) * 0.2f;
    spin -= speed * STEP / wheel_radius;
    const bool brake = keys & BRAKE;
    constexpr float acceleration = 16, max_braking = 23;
    const float drag = gas ? .56f : .85f;
    const float drive = brake ? scalar::clamp(-speed * 6, -max_braking, max_braking) : gas * acceleration - speed * drag;

    for (int i = 0; i < wheel_count; ++i) {
        const Vec3f origin = vec3f::add(center, vec3f::transform_quat(mount(i), rotation));
        apply_wheel_forces(i, origin, rotation, drive, brake);
    }
}

void Store::apply_wheel_forces(int i, Vec3f origin, Quatf rotation, float drive, bool brake) {
    const bool rear = i >= 2;
    const Vec3f down = vec3f::negate(vec3f::axis_y());
    cast_ray::reset(ray);
    query::cast_ray(world, ray, cast_ray::default_settings(), {origin, down, suspension_length}, road);
    const CastRayHit *hit = cast_ray::hit(ray);
    if (!hit) {
        travel[i] = suspension_length;
        return;
    }
    travel[i] = suspension_length * hit->fraction;
    const Vec3f velocity = rigid_body::get_velocity_at_point(world, truck, origin);
    const float compression = spring_rest - travel[i];
    const float spring = scalar::clamp(compression * spring_rate - vec3f::y(velocity) * damping, 0, 45);

    const Quatf wheel = quatf::multiply(rotation, quatf::set_axis_angle(vec3f::axis_y(), rear ? 0 : steer));
    const Vec3f axle = vec3f::transform_quat(vec3f::axis_x(), wheel);
    const Vec3f direction = vec3f::cross(vec3f::axis_y(), axle);
    const float sideways = vec3f::dot(velocity, axle);
    if (rear && ((brake && approach_speed > 1.5f) || std::abs(sideways) > 1.2f)) sliding = true;
    const float grip = brake && rear ? 3 : 26;
    const float lateral = scalar::clamp(-sideways * 14, -grip, grip);

    Vec3f force = vec3f::scale_and_add(vec3f::scale(axle, lateral), direction, drive);
    force = vec3f::with_y(force, spring);
    rigid_body::add_impulse_at_position(world, truck, vec3f::scale(force, truck_mass * STEP / wheel_count), origin);
}

void Store::snapshot_truck(Frame &frame) const {
    const Vec3f center = rigid_body::get_position(world, truck);
    const Quatf rotation = rigid_body::get_quaternion(world, truck);
    Instance &car = frame.instances[frame.count++];
    vec3f::store(car.position, center);
    quatf::store(car.rotation, rotation);
    car.position.y += 0.28f;
    car.size = {2.85f, 2.09f, 5.42f};
    car.color = 0xff2856ff;
    car.mesh = TRUCK;
    for (int i = 0; i < wheel_count; ++i) {
        Instance &wheel = frame.instances[frame.count++];
        Vec3f local = vec3f::with_y(mount(i), wheel_radius - (travel[i] ? travel[i] : 1.15f));
        vec3f::store(wheel.position, vec3f::add(center, vec3f::transform_quat(local, rotation)));
        Quatf yaw = quatf::set_axis_angle(vec3f::axis_y(), i < 2 ? steer : 0);
        quatf::store(wheel.rotation,
                     quatf::multiply(rotation, quatf::multiply(yaw, quatf::set_axis_angle(vec3f::axis_x(), spin))));
        wheel.size = {i % 2 ? 0.5f : -0.5f, 2 * wheel_radius, 2 * wheel_radius};
        wheel.color = 0xff39271e;
        wheel.mesh = WHEEL;
    }
}
