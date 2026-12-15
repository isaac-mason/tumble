#include "store.h"

#include <cmath>

using namespace tumble;

struct Pace {
    float walk = 9, sprint = 28, reverse = 7;
    float acceleration = 19, braking = 26;
    float steering = 2.75f, grip = 14;
};

static constexpr Pace pace;

Shopper::Shopper(World &world, uint32_t moving)
    : path(filter::create(world.settings.layers)), walkable(filter::create(world.settings.layers)) {
    filter::disable_object_layer(path, world.settings.layers, moving);
    walkable.body_filter = [](BodyId id, void *context) {
        return rigid_body::get_inverse_mass(*static_cast<World *>(context), id) < .05f;
    };
    walkable.body_filter_context = &world;
    auto shape = capsule::create({.half_height_of_cylinder = .64f, .radius = .36f});
    character = kcc::create({.shape = shape, .shape_offset = vec3f::axis_y(), .max_strength = 2200}, vec3f::zero(), quatf::identity());
    reset(world);
}

void Shopper::reset(World &world) {
    activity = Activity::PUSHING;
    elapsed = lean = tumble_angle = phase = stride = ride = turn = spin = 0;
    const Vec3f start = vec3f::add(vec3f::load(Trolley::start), vec3f::load(feet()));
    kcc::set_position(world, *character, start);
    kcc::set_quaternion(world, *character, quatf::identity());
    character->linear_velocity = vec3f::zero();
}

Float3 Shopper::feet() const {
    return {0, .02f + step_height * ride + .22f * sinf(ride * scalar::PI), stance - step_depth * ride};
}

static float push_speed(unsigned keys, float speed) {
    const float forward = keys & (SPRINT | RIGHT_SPRINT) ? pace.sprint : pace.walk;
    const float goal = keys & BACK ? -pace.reverse : keys & PUSH ? forward : 0;
    const float rate = goal * speed < 0 || std::abs(goal) < std::abs(speed) ? pace.braking : pace.acceleration;
    return speed + scalar::clamp(goal - speed, -rate * STEP, rate * STEP);
}

void Store::move(unsigned keys) {
    if (keys & RESET) reset_trolley();
    approach = rigid_body::get_linear_velocity(world, trolley);
    approach_speed = vec3f::length(approach);
    sliding = false;
    if (shopper.activity == Activity::PUSHING && !shopper.ride && (keys & RIDE)) {
        set_rolling(true);
        shopper.activity = Activity::RIDING;
    } else if (shopper.activity == Activity::RIDING && !(keys & RIDE) && shopper.ride == 1) {
        set_rolling(false);
        shopper.activity = Activity::PUSHING;
    }
    if (shopper.activity == Activity::PUSHING) push(keys);
    else {
        coast(keys);
        if (shopper.activity == Activity::WALKING) walk_back(keys);
        else if (!shopper.attached()) shopper.recover(world);
    }
}

void Store::push(unsigned keys) {
    if (!keys && !shopper.ride && !shopper.stride && rigid_body::is_sleeping(world, trolley)) return;
    const Quatf heading = rigid_body::get_quaternion(world, trolley);
    const Vec3f right = vec3f::transform_quat(vec3f::axis_x(), heading);
    const Vec3f forward = vec3f::cross(vec3f::axis_y(), right);
    const float speed = vec3f::dot(approach, forward);
    const float sideways = vec3f::dot(approach, right);
    const float steer = (bool(keys & LEFT) - bool(keys & RIGHT)) * pace.steering / (1 + .04f * approach_speed);
    shopper.turn += (steer - shopper.turn) * .22f;
    if (std::abs(shopper.turn) < .005f) shopper.turn = 0;
    shopper.spin -= speed * STEP / Trolley::axle;
    shopper.ride = scalar::max(0, shopper.ride - Shopper::hop_rate * STEP);
    shopper.lean *= .8f;
    shopper.phase += scalar::clamp(speed * 2.3f + shopper.turn, -19, 19) * STEP;
    shopper.stride = scalar::min(1, (std::abs(speed) + std::abs(shopper.turn)) * .28f);
    if (shopper.stride < .02f) shopper.stride = 0;
    sliding = std::abs(sideways) > 1.4f;

    const float lateral = sideways * (1 - pace.grip * STEP);
    const Vec3f velocity = vec3f::scale_and_add(vec3f::scale(right, lateral), forward, push_speed(keys, speed));
    const Vec3f change = vec3f::subtract(velocity, approach);
    if (vec3f::squared_length(change) > .000001f)
        rigid_body::add_impulse(world, trolley, vec3f::scale(change, Trolley::mass));
    if (shopper.turn || std::abs(vec3f::y(rigid_body::get_angular_velocity(world, trolley))) > .001f)
        rigid_body::set_angular_velocity(world, trolley, vec3f::make(0, shopper.turn, 0));
}
