#include "village.h"
#include <cmath>

using namespace tumble;

void Village::levitate(bool cast) {
    Zone &lift = lights.lift;
    if (lift.tick && (cast || tick - lift.tick >= 300)) {
        for (auto weight : floating)
            if (rigid_body::is_valid(world, weight.body))
                rigid_body::set_gravity_factor(world, weight.body, weight.gravity);
        floating.clear();
        lift = {};
    }
    if (!cast) return;
    lift = {.center = target().point, .radius = 9, .tick = tick};
    const auto bodies = nearby(lift);
    for (BodyId body : bodies)
        damage(body, .65f);
    release_unsupported();
    for (BodyId body : bodies) {
        if (rigid_body::get_motion_type(world, body) != MotionType::DYNAMIC) continue;
        floating.push_back({.body = body, .gravity = rigid_body::get_gravity_factor(world, body)});
        rigid_body::set_gravity_factor(world, body, -.065f);
        const float angle = floating.size() * 2.4f;
        const Vec3f drift = vec3f::make(.63f * cosf(angle), 1.4f + .55f * sinf(3 * angle), .63f * sinf(angle));
        rigid_body::add_impulse(world, body, vec3f::scale(drift, rigid_body::get_mass(world, body)));
    }
}
