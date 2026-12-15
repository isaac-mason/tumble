#include "village.h"

#include <algorithm>

using namespace tumble;

void Village::launch(Spell type, Float3 origin, Float3 velocity) {
    Shot &shot = shots[launched++ % MAX_SHOTS];
    if (shot.body != NONE) rigid_body::remove(world, shot.body);
    const bool rock = type == METEORS;
    Ref<Shape> shape = sphere::create({.radius = rock ? .52f : orb_radius});
    RigidBodySettings settings{};
    settings.shape = shape;
    settings.object_layer = moving;
    settings.motion_type = MotionType::DYNAMIC;
    settings.motion_quality = MotionQuality::LINEAR_CAST;
    settings.position = vec3f::load(origin);
    settings.mass = rock ? 230 : 4;
    settings.collision_groups = projectile_group;
    settings.gravity_factor = rock ? 1 : type == FIREBALL ? .28f : .48f;
    settings.observes_contacts = true;
    shot = {.body = rigid_body::create(world, settings), .start = tick, .spell = type};
    rigid_body::set_linear_velocity(world, shot.body, vec3f::load(velocity));
}

void Village::explode(Float3 center, float radius) {
    knockback(center, radius);
    Zone &blast = lights.blasts[blasts++ % MAX_BLASTS];
    blast = {.center = center, .radius = radius, .tick = tick};
    const auto bodies = nearby(blast);
    const Vec3f origin = vec3f::load(center);
    auto falloff = [&](BodyId body) {
        const Vec3f delta = vec3f::subtract(rigid_body::get_position(world, body), origin);
        return std::max(0.f, 1 - vec3f::length(delta) / radius);
    };
    for (BodyId body : bodies)
        damage(body, 2.6f * falloff(body));
    release_unsupported();
    for (BodyId body : bodies) {
        if (rigid_body::get_motion_type(world, body) != MotionType::DYNAMIC) continue;
        Vec3f p = rigid_body::get_position(world, body);
        Vec3f away = vec3f::normalize_or_zero(vec3f::scale_and_add(vec3f::subtract(p, origin), vec3f::axis_y(), 1.6f));
        float impulse = rigid_body::get_mass(world, body) * 23 * falloff(body);
        rigid_body::add_impulse_at_position(world, body, vec3f::scale(away, impulse), vec3f::scale_and_add(p, vec3f::axis_y(), .18f));
    }
}
