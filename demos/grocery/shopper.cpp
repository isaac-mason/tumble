#include "store.h"

#include <cmath>

using namespace tumble;

struct Pace {
    float walk = 9, sprint = 28, reverse = 7;
    float acceleration = 19, braking = 26;
    float steering = 2.75f, grip = 14;
};

struct Ride {
    float rolling_drag = .14f, side_grip = 3.2f;
    float lean_rate = 6, carve = .92f, carve_speed = 14, turn_response = 6;
};

static constexpr Pace pace;
static constexpr Ride ride;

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
    const bool riding = keys & RIDE;
    if (riding != shopper.riding && (riding ? shopper.ride == 0 : shopper.ride == 1)) {
        MassProperties mass = pushed_mass;
        if (riding) mass_properties::scale_to_mass(mass, Trolley::rolling_mass);
        rigid_body::set_mass_properties(world, trolley, mass);
        shopper.riding = riding;
        shopper.turn = 0;
    }
    shopper.ride = scalar::clamp(shopper.ride + (shopper.riding ? 1 : -1) * Shopper::hop_rate * STEP, 0, 1);
    const float steer = bool(keys & LEFT) - bool(keys & RIGHT);
    if (shopper.riding) shopper.lean += (steer - shopper.lean) * ride.lean_rate * STEP;
    else shopper.lean *= .8f;
    sliding = false;
    if (rigid_body::is_sleeping(world, trolley) && (shopper.riding || (!keys && !shopper.stride))) return;

    const Quatf heading = rigid_body::get_quaternion(world, trolley);
    const Vec3f right = vec3f::transform_quat(vec3f::axis_x(), heading);
    const Vec3f forward = vec3f::cross(vec3f::axis_y(), right);
    const float speed = vec3f::dot(approach, forward);
    const float sideways = vec3f::dot(approach, right);
    const float yaw = vec3f::y(rigid_body::get_angular_velocity(world, trolley));
    shopper.spin -= speed * STEP / Trolley::axle;
    sliding = std::abs(sideways) > 1.4f;

    if (shopper.riding) {
        const auto resistance = vec3f::scale_and_add(vec3f::scale(approach, -ride.rolling_drag), right, -sideways * ride.side_grip);
        rigid_body::add_force(world, trolley, vec3f::scale(resistance, Trolley::rolling_mass), false);
        const float carve = shopper.lean * ride.carve * scalar::clamp(speed / ride.carve_speed, -1, 1);
        const float torque = (carve - yaw) * ride.turn_response * Trolley::rolling_mass;
        rigid_body::add_torque(world, trolley, vec3f::make(0, torque, 0), false);
        shopper.turn = yaw;
        return;
    }

    const float turn = steer * pace.steering / (1 + .04f * approach_speed);
    shopper.turn += (turn - shopper.turn) * .22f;
    if (std::abs(shopper.turn) < .005f) shopper.turn = 0;
    shopper.phase += scalar::clamp(speed * 2.3f + shopper.turn, -19, 19) * STEP;
    shopper.stride = scalar::min(1, (std::abs(speed) + std::abs(shopper.turn)) * .28f);
    if (shopper.stride < .02f) shopper.stride = 0;

    const float lateral = sideways * (1 - pace.grip * STEP);
    const Vec3f velocity = vec3f::scale_and_add(vec3f::scale(right, lateral), forward, push_speed(keys, speed));
    const Vec3f change = vec3f::subtract(velocity, approach);
    if (vec3f::squared_length(change) > .000001f)
        rigid_body::add_impulse(world, trolley, vec3f::scale(change, Trolley::mass));
    if (shopper.turn || std::abs(yaw) > .001f)
        rigid_body::set_angular_velocity(world, trolley, vec3f::make(0, shopper.turn, 0));
}
