#include "city.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include "samples/app/vec.h"

using namespace tumble;

static std::atomic<Aim> look;
static std::atomic<Weapon> selected;
static constexpr Float3 SPAWN = {21, .05f, 39};
static constexpr float WALK_SPEED = 5, RUN_SPEED = 6.5f;

void aim(Aim value) { look.store(value); }
void select_weapon(Weapon value) { selected.store(value); }

Float3 Aim::direction() const { return {sinf(yaw) * cosf(pitch), sinf(pitch), -cosf(yaw) * cosf(pitch)}; }

void Stride::update(float speed, bool on_ground, bool sprint) {
    constexpr float stride_length = 2.5f, amplitude_rate = 15, offset_rate = 15;
    if (on_ground && !grounded) phase = 1.5f * scalar::PI;
    grounded = on_ground;
    amount += (std::min(speed / WALK_SPEED, 1.f) - amount) * (1 - expf(-10 * STEP));
    bob += ((grounded ? amount : 0) - bob) * 8 * STEP;
    if (speed < .02f) {
        phase = lateral = vertical = 0;
        x -= x * offset_rate * STEP;
        y -= y * offset_rate * STEP;
        sway -= sway * offset_rate * STEP;
        return;
    }
    float rate = speed * 2 * scalar::PI / stride_length;
    if (sprint && grounded) rate *= 1.1f;
    phase += std::min(rate, 22.f) * STEP;
    lateral += ((grounded && sprint ? .05f : 0) - lateral) * amplitude_rate * STEP;
    vertical += ((grounded ? .05f : 0) - vertical) * amplitude_rate * STEP;
    x = sinf(phase * .5f) * lateral;
    y = sinf(phase) * vertical;
    sway = sinf(phase * .5f) * .03f * bob;
}

void City::create_player() {
    constexpr float radius = .38f;
    constexpr float half_height = .56f;
    Ref<Shape> capsule = capsule::create({.half_height_of_cylinder = half_height, .radius = radius});
    Ref<Shape> standing = transformed::create(
        {.shape = capsule, .position = vec3f::make(0, half_height + radius, 0), .quaternion = quatf::identity()});
    KCCSettings settings{};
    settings.shape = standing;
    settings.has_supporting_volume_plane = true;
    settings.supporting_volume_plane = plane3f::make(vec3f::axis_y(), -radius);
    player = kcc::create(settings, vec3f::load(SPAWN), quatf::identity());
    kcc::add(world, *player);
}

Float3 City::eye() const {
    Float3 feet;
    vec3f::store(feet, player->position);
    return vec::add(feet, {stride.x * cosf(view.yaw), 1.68f + stride.y, stride.x * sinf(view.yaw)});
}

void City::knockback(Float3 center, float radius) {
    Float3 body;
    vec3f::store(body, player->position);
    body.y += .94f;
    Float3 delta = vec::subtract(body, center);
    float falloff = std::max(0.f, 1 - vec::length(delta) / radius);
    if (!falloff) return;
    delta.y += stride.grounded ? 1.55f : .35f;
    Float3 kick = vec::scale(vec::normalize(delta), 24 * falloff);
    boost.x += kick.x;
    boost.z += kick.z;
    player->linear_velocity = vec3f::scale_and_add(player->linear_velocity, vec3f::axis_y(), kick.y);
}

void City::walk(unsigned keys) {
    Float3 forward = {sinf(view.yaw), 0, -cosf(view.yaw)};
    Float3 right = {-forward.z, 0, forward.x};
    Float3 direction = vec::add(vec::scale(forward, bool(keys & FORWARD) - bool(keys & BACK)),
                                vec::scale(right, bool(keys & RIGHT) - bool(keys & LEFT)));
    Float3 velocity = vec::scale(vec::normalize(direction), keys & SPRINT ? RUN_SPEED : WALK_SPEED);
    float vertical = vec3f::y(player->linear_velocity);
    const bool planted = stride.grounded && vertical <= 0;
    if (planted) vertical = keys & JUMP ? 6.5f : 0;
    velocity = vec::add(velocity, boost);
    velocity.y = vertical;
    player->linear_velocity = vec3f::scale_and_add(vec3f::load(velocity), world.settings.gravity, STEP);
    boost = vec::scale(boost, expf(-(planted ? 9.f : .18f) * STEP));

    const Vec3f before = player->position;
    KCCUpdateSettings update{};
    if (vertical > 0) update.stick_to_floor_step_down = vec3f::zero();
    kcc::update(world, *player, STEP, world.settings.gravity, update, nullptr, filter);
    const Vec3f travel = vec3f::subtract(player->position, before);
    float speed = vec3f::length(vec3f::with_y(travel, 0)) / STEP;
    stride.update(speed, player->ground.state == KCC::GroundState::ON_GROUND, keys & SPRINT);
    if (vec3f::y(player->position) < -10) {
        kcc::set_position(world, *player, vec3f::load(SPAWN));
        player->linear_velocity = vec3f::zero();
        boost = {};
    }
}

void City::step(unsigned keys) {
    ++tick;
    view = look.load();
    weapon = selected.load();
    walk(keys);
    if (keys & DEMOLISH) countdown = 0;
    if (countdown >= 0) demolition();
    projectiles(keys);
    world::step(world, STEP);
    contacts();
}
