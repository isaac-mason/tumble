#include "store.h"

#include <cmath>

using namespace tumble;

struct Ride {
    float rolling_drag = .14f, side_grip = 3.2f, loose_drag = .85f;
    float lean_rate = 6, carve = .92f, carve_speed = 14, turn_response = 6;
    float impact_speed = 11, speed_loss = 2.6f, break_speed = .7f;
    float spill_time = .12f, spray_lift = 7, spray_spread = 3;
};

static constexpr Ride ride;

void Store::set_rolling(bool rolling) {
    if (!shopper.attached()) rigid_body::set_shape(world, trolley, attached_shape, true);
    MassProperties mass = pushed_mass;
    if (rolling) mass_properties::scale_to_mass(mass, Trolley::rolling_mass);
    rigid_body::set_mass_properties(world, trolley, mass);
    shopper.turn = 0;
}

void Store::coast(unsigned keys) {
    const bool riding = shopper.activity == Activity::RIDING;
    if (riding) {
        shopper.ride = scalar::min(1, shopper.ride + Shopper::hop_rate * STEP);
        const float steer = bool(keys & LEFT) - bool(keys & RIGHT);
        shopper.lean += (steer - shopper.lean) * ride.lean_rate * STEP;
    }
    if (rigid_body::is_sleeping(world, trolley)) return;
    const auto heading = rigid_body::get_quaternion(world, trolley);
    const auto right = vec3f::transform_quat(vec3f::axis_x(), heading);
    const float speed = vec3f::dot(approach, vec3f::cross(vec3f::axis_y(), right));
    const float slip = vec3f::dot(approach, right);
    const float drag = riding ? ride.rolling_drag : ride.loose_drag;
    const auto resistance = vec3f::scale_and_add(vec3f::scale(approach, -drag), right, -slip * ride.side_grip);
    rigid_body::add_force(world, trolley, vec3f::scale(resistance, Trolley::rolling_mass), false);
    const float yaw = vec3f::y(rigid_body::get_angular_velocity(world, trolley));
    const float carve = riding ? shopper.lean * ride.carve * scalar::clamp(speed / ride.carve_speed, -1, 1) : 0;
    const float torque = (carve - yaw) * ride.turn_response * Trolley::rolling_mass;
    rigid_body::add_torque(world, trolley, vec3f::make(0, torque, 0), false);
    shopper.turn = yaw;
    shopper.spin -= speed * STEP / Trolley::axle;
    sliding = std::abs(slip) > 1.4f;
}

void Store::finish_move(float impact) {
    if (shopper.attached()) {
        const auto heading = rigid_body::get_quaternion(world, trolley);
        const auto origin = rigid_body::get_position(world, trolley);
        const auto step = vec3f::load(shopper.feet());
        kcc::set_position(world, *shopper.character, vec3f::add(origin, vec3f::transform_quat(step, heading)));
        kcc::set_quaternion(world, *shopper.character, heading);
    }
    if (shopper.activity == Activity::RIDING) {
        const auto after = rigid_body::get_linear_velocity(world, trolley);
        if (impact >= ride.impact_speed && approach_speed - vec3f::length(after) >= ride.speed_loss) {
            shopper.bail(approach);
            rigid_body::set_shape(world, trolley, empty_shape, true);
        }
    }
    if (shopper.activity == Activity::FLYING && shopper.elapsed < ride.spill_time) spill_groceries();
}

void Store::spill_groceries() {
    for (size_t i = cargo.size(); i-- > 0;) {
        auto [body, joint] = cargo[i];
        const auto impulse = fixed_constraint::get_linear_impulse(*fixed_constraint::get(world, joint));
        const float shock = vec3f::length(impulse) * rigid_body::get_inverse_mass(world, body);
        if (shock < ride.break_speed) continue;
        constraints::remove(world, joint);
        cargo.erase(cargo.begin() + i);
        views[body_id::index(body)].stock = BodyView::LOOSE;
        const uint32_t seed = body * 2654435761u;
        const float angle = (seed >> 16) * (2 * scalar::PI / 65536);
        const float rise = ride.spray_lift + (seed & 255) * .018f;
        const float spread = scalar::clamp(shock, ride.spray_spread, 2 * ride.spray_spread);
        const Vec3f spray = vec3f::make(cosf(angle) * spread, rise, sinf(angle) * spread);
        rigid_body::add_linear_velocity(world, body, spray);
        rigid_body::add_angular_velocity(world, body, vec3f::scale(spray, 1.5f));
    }
}
