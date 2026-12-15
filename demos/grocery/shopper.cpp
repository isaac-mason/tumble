#include "store.h"

#include <cmath>

using namespace tumble;

struct Pace {
    float walk = 9, sprint = 28, reverse = 7;
    float acceleration = 19, braking = 26, rolling_drag = .29f;
    float steering = 2.75f, grip = 14, drift = 6;
};

static constexpr Pace pace;

Shopper::Shopper(World &world, uint32_t moving) : path(filter::create(world.settings.layers)) {
    filter::disable_object_layer(path, world.settings.layers, moving);
    auto shape = capsule::create({.half_height_of_cylinder = .64f, .radius = .36f});
    character = kcc::create({.shape = shape, .shape_offset = vec3f::axis_y()}, vec3f::zero(), quatf::identity());
    reset(world);
}

void Shopper::reset(World &world) {
    const Vec3f start = vec3f::add(vec3f::load(Trolley::start), vec3f::make(0, .02f, stance));
    kcc::set_position(world, *character, start);
    kcc::set_quaternion(world, *character, quatf::identity());
    character->linear_velocity = vec3f::zero();
    phase = stride = ride = turn = spin = 0;
}

Vec3f Shopper::follow(World &world, Vec3f target, Quatf heading) {
    kcc::set_quaternion(world, *character, heading);
    character->linear_velocity = vec3f::scale(vec3f::subtract(target, character->position), 1 / STEP);
    kcc::move(world, *character, STEP, world.settings.gravity, nullptr, path);
    return vec3f::with_y(vec3f::subtract(character->position, target), 0);
}

static float push_speed(unsigned keys, float speed) {
    if ((keys & RIDE) && !(keys & BACK)) {
        if ((keys & PUSH) && speed < pace.walk) return scalar::min(pace.walk, speed + pace.acceleration * STEP);
        return speed * (1 - pace.rolling_drag * STEP);
    }
    const float forward = keys & (SPRINT | RIGHT_SPRINT) ? pace.sprint : pace.walk;
    const float goal = keys & BACK ? -pace.reverse : keys & PUSH ? forward : 0;
    const float rate = goal * speed < 0 || std::abs(goal) < std::abs(speed) ? pace.braking : pace.acceleration;
    return speed + scalar::clamp(goal - speed, -rate * STEP, rate * STEP);
}

void Store::push(unsigned keys) {
    if (keys & RESET) reset_trolley();
    approach = rigid_body::get_linear_velocity(world, trolley);
    approach_speed = vec3f::length(approach);
    sliding = false;
    if (!keys && !shopper.ride && !shopper.stride && rigid_body::is_sleeping(world, trolley)) return;

    const Vec3f origin = rigid_body::get_position(world, trolley);
    const Quatf heading = rigid_body::get_quaternion(world, trolley);
    const Vec3f right = vec3f::transform_quat(vec3f::axis_x(), heading);
    const Vec3f forward = vec3f::cross(vec3f::axis_y(), right);
    const float speed = vec3f::dot(approach, forward);
    const float sideways = vec3f::dot(approach, right);
    const float steer = (bool(keys & LEFT) - bool(keys & RIGHT)) * pace.steering / (1 + .04f * approach_speed);
    shopper.turn += (steer - shopper.turn) * .22f;
    if (std::abs(shopper.turn) < .005f) shopper.turn = 0;
    shopper.spin -= speed * STEP / Trolley::axle;
    shopper.ride = scalar::clamp(shopper.ride + (keys & RIDE ? 5 : -5) * STEP, 0, 1);
    shopper.phase += scalar::clamp(speed * 2.3f + shopper.turn, -19, 19) * STEP;
    shopper.stride = scalar::min(1, (std::abs(speed) + std::abs(shopper.turn)) * .28f);
    if (shopper.stride < .02f) shopper.stride = 0;
    sliding = std::abs(sideways) > 1.4f;

    const float grip = keys & RIDE ? pace.drift : pace.grip;
    const float lateral = sideways * (1 - grip * STEP);
    Vec3f velocity = vec3f::scale_and_add(vec3f::scale(right, lateral), forward, push_speed(keys, speed));
    const Quatf next = quatf::multiply(heading, quatf::set_axis_angle(vec3f::axis_y(), shopper.turn * STEP));
    const Vec3f back = vec3f::transform_quat(vec3f::axis_z(), next);
    Vec3f feet = vec3f::scale_and_add(origin, back, Shopper::stance - .48f * shopper.ride);
    feet = vec3f::with_y(feet, .02f + shopper.ride * .26f + .22f * sinf(shopper.ride * scalar::PI));
    const Vec3f blocked = shopper.follow(world, vec3f::scale_and_add(feet, velocity, STEP), next);
    velocity = vec3f::scale_and_add(velocity, blocked, 1 / STEP);
    const Vec3f change = vec3f::subtract(velocity, approach);
    if (vec3f::squared_length(change) > .000001f)
        rigid_body::add_impulse(world, trolley, vec3f::scale(change, Trolley::mass));
    if (shopper.turn || std::abs(vec3f::y(rigid_body::get_angular_velocity(world, trolley))) > .001f)
        rigid_body::set_angular_velocity(world, trolley, vec3f::make(0, shopper.turn, 0));
}
