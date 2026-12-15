#include "village.h"

using namespace tumble;

void Village::black_hole() {
    Zone &hole = lights.hole;
    if (!hole.tick) return;
    const uint32_t age = tick - hole.tick;
    const auto bodies = nearby(hole);
    if (age == 1) {
        for (BodyId body : bodies) {
            Vec3f offset = vec3f::subtract(vec3f::load(hole.center), rigid_body::get_position(world, body));
            damage(body, 1.6f - .1f * vec3f::length(offset));
        }
        release_unsupported();
    }
    for (BodyId body : bodies) {
        if (rigid_body::get_motion_type(world, body) != MotionType::DYNAMIC) continue;
        Vec3f delta = vec3f::subtract(vec3f::load(hole.center), rigid_body::get_position(world, body));
        const float distance = vec3f::length(delta);
        if (distance < .01f || distance >= hole.radius) continue;
        const Vec3f inward = vec3f::scale(delta, 1 / distance);
        const float mass = rigid_body::get_mass(world, body);
        const float pull = 1 - distance / hole.radius;
        if (age >= 210) {
            rigid_body::add_impulse(world, body, vec3f::scale(inward, -mass * 34 * pull));
            continue;
        }
        Vec3f orbit = vec3f::cross(vec3f::axis_y(), inward);
        Vec3f force = vec3f::scale_and_add(vec3f::scale(inward, 86), orbit, 16);
        force = vec3f::scale_and_add(force, rigid_body::get_linear_velocity(world, body), -3.5f);
        rigid_body::add_force(world, body, vec3f::scale(force, mass * pull), true);
    }
    if (age >= 210) hole = {};
}
