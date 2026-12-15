#include "village.h"
#include "draw_math.h"

#include <algorithm>

using namespace tumble;

void Village::telekinesis(unsigned keys) {
    if (grab.body != NONE && !rigid_body::is_valid(world, grab.body)) grab.body = NONE;
    if (spell == TELEKINESIS && (keys & TRIGGER) && grab.body == NONE) {
        const auto hit = target();
        if (hit.body == NONE) return;
        damage(hit.body, 2);
        release_unsupported();
        if (rigid_body::get_motion_type(world, hit.body) != MotionType::DYNAMIC) return;
        const Vec3f point = vec3f::load(hit.point);
        rigid_body::set_position(world, grab.anchor, point, false);
        const SpringSettings spring{.mode = SpringMode::STIFFNESS_AND_DAMPING, .frequency_or_stiffness = 4800, .damping = 680};
        grab.spring = distance_constraint::create(world, grab.anchor, hit.body,
            {.point_a = point, .point_b = point, .min_distance = 0, .max_distance = .1f, .spring_settings = spring});
        grab.body = hit.body;
        grab.distance = vec::length(vec::subtract(hit.point, eye()));
        grab.aim = hit.point;
        grab.velocity = {};
        rigid_body::wake(world, grab.body);
    }
    if (grab.body == NONE) return;
    const Float3 point = vec::scale_and_add(eye(), view.direction(), grab.distance);
    const Float3 motion = vec::scale(vec::subtract(point, grab.aim), 1 / STEP);
    grab.velocity = vec::lerp(grab.velocity, motion, .36f);
    grab.aim = point;
    if (spell == TELEKINESIS && (keys & FIRE)) {
        grab.distance = std::clamp(5.f, grab.distance - .24f, grab.distance + .24f);
        rigid_body::set_position(world, grab.anchor, vec3f::load(point), false);
        rigid_body::wake(world, grab.body);
        return;
    }
    constraints::remove(world, grab.spring);
    const float mass = std::min(65.f, rigid_body::get_mass(world, grab.body));
    const float flick = std::min(1.f, 26 / std::max(1.f, vec::length(grab.velocity)));
    rigid_body::add_impulse(world, grab.body, vec3f::scale(vec3f::load(grab.velocity), mass * flick));
    grab.body = NONE;
}
