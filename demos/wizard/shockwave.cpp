#include "village.h"

#include <algorithm>

using namespace tumble;

void Village::shockwave(bool cast) {
    Zone &wave = lights.wave;
    if (cast) {
        player->linear_velocity = vec3f::with_y(player->linear_velocity, 20);
        pushed.clear();
        wave = {.center = {eye().x, .1f, eye().z}, .tick = tick};
    }
    if (!wave.tick) return;
    wave.radius += 27 * STEP;
    const auto bodies = nearby(wave);
    const auto first = pushed.size();
    for (BodyId body : bodies) {
        Vec3f p = rigid_body::get_position(world, body);
        if (vec3f::y(p) > 2.4f || std::find(pushed.begin(), pushed.end(), body) != pushed.end()) continue;
        Vec3f delta = vec3f::subtract(p, vec3f::load(wave.center));
        const float strength = 1 - vec3f::length(delta) / 23;
        pushed.push_back(body);
        damage(body, 2 * strength);
    }
    release_unsupported();
    for (size_t i = first; i < pushed.size(); ++i) {
        BodyId body = pushed[i];
        if (rigid_body::get_motion_type(world, body) != MotionType::DYNAMIC) continue;
        Vec3f delta = vec3f::subtract(rigid_body::get_position(world, body), vec3f::load(wave.center));
        float speed = 26 * (1 - vec3f::length(delta) / 23);
        Vec3f out = vec3f::with_y(vec3f::normalize(vec3f::with_y(delta, 0)), .4f);
        rigid_body::add_impulse(world, body, vec3f::scale(out, speed * rigid_body::get_mass(world, body)));
    }
    if (wave.radius >= 18) wave = {};
}
