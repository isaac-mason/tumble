#include "store.h"

#include <cmath>

using namespace tumble;

struct Recovery {
    float lift = 10, gravity = 22, sit_time = .42f, stand_time = 1.05f;
    float walk = 6, sprint = 10, reach = .68f;
    float clearance = 1.3f, sidestep = 1.45f;
};

static constexpr Recovery recovery;

float Shopper::seated() const {
    return activity == Activity::DOWN ? scalar::min(1, (recovery.stand_time - elapsed) / .45f) : 0;
}

void Shopper::bail(Vec3f velocity) {
    activity = Activity::FLYING;
    elapsed = ride = lean = stride = 0;
    character->linear_velocity = vec3f::with_y(velocity, recovery.lift);
}

void Shopper::recover(World &world) {
    elapsed += STEP;
    if (activity == Activity::FLYING) {
        const Vec3f gravity = vec3f::make(0, -recovery.gravity, 0);
        character->linear_velocity = vec3f::scale_and_add(character->linear_velocity, gravity, STEP);
        kcc::move(world, *character, STEP, gravity, nullptr, path);
        const float flight = 2 * recovery.lift / recovery.gravity;
        tumble_angle = -1.5f * scalar::PI * scalar::min(elapsed / flight, 1);
        if (character->ground.state != KCC::GroundState::ON_GROUND || vec3f::y(character->linear_velocity) > 0) return;
        activity = Activity::DOWN;
        character->linear_velocity = vec3f::zero();
        elapsed = 0;
    }
    tumble_angle = layout::quarter * scalar::max(0, 1 - elapsed / recovery.sit_time);
    if (elapsed >= recovery.stand_time) activity = Activity::WALKING;
}

void Store::walk_back(unsigned keys) {
    const auto origin = rigid_body::get_position(world, trolley);
    const auto heading = rigid_body::get_quaternion(world, trolley);
    const auto back = vec3f::transform_quat(vec3f::axis_z(), heading);
    const auto handle = vec3f::scale_and_add(origin, back, Shopper::stance);
    auto &man = *shopper.character;
    const auto delta = vec3f::with_y(vec3f::subtract(handle, man.position), 0);
    if (vec3f::length(delta) < recovery.reach && vec3f::y(man.position) < 1) {
        set_rolling(false);
        shopper.activity = Activity::PUSHING;
        man.linear_velocity = vec3f::zero();
        return;
    }
    const auto local = vec3f::transform_quat(vec3f::subtract(man.position, origin), quatf::conjugate(heading));
    auto target = delta;
    if (vec3f::z(local) < Trolley::handle) {
        const float side = std::copysign(recovery.sidestep, vec3f::x(local));
        const bool in_front = vec3f::z(local) < -recovery.clearance && std::abs(vec3f::x(local)) < recovery.clearance;
        const float z = in_front ? -recovery.clearance : Shopper::stance;
        target = vec3f::transform_quat(vec3f::make(side - vec3f::x(local), 0, z - vec3f::z(local)), heading);
    }
    const auto forward = vec3f::normalize(target);
    const auto right = vec3f::cross(forward, vec3f::axis_y());
    const auto move = vec3f::scale_and_add(vec3f::scale(forward, bool(keys & PUSH) - bool(keys & BACK)),
                                           right, bool(keys & RIGHT) - bool(keys & LEFT));
    const float speed = keys & (SPRINT | RIGHT_SPRINT) ? recovery.sprint : recovery.walk;
    const auto walk = vec3f::scale(vec3f::normalize(move), speed);
    const float fall = scalar::min(0, vec3f::y(man.linear_velocity)) - recovery.gravity * STEP;
    man.linear_velocity = vec3f::with_y(walk, fall);
    const auto before = man.position;
    kcc::set_quaternion(world, man, quatf::set_axis_angle(vec3f::axis_y(), atan2f(-vec3f::x(delta), -vec3f::z(delta))));
    kcc::update(world, man, STEP, world.settings.gravity, {}, nullptr, shopper.walkable);
    const float distance = vec3f::length(vec3f::with_y(vec3f::subtract(man.position, before), 0));
    shopper.stride = scalar::min(1, distance / (4 * STEP));
    shopper.phase += distance * 2.3f;
}
