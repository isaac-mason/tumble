#include "village.h"
#include "draw_math.h"

#include <algorithm>

using namespace tumble;

Target Village::target(float reach) const {
    auto ray = cast_ray::create_collector(CollectorKind::CLOSEST);
    const Float3 origin = eye(), direction = view.direction();
    auto aim = filter::create(world.settings.layers);
    aim.collision_mask = ~projectile_group;
    query::cast_ray(world, ray, cast_ray::default_settings(), {vec3f::load(origin), vec3f::load(direction), reach}, aim);
    const auto *hit = cast_ray::hit(ray);
    if (!hit) return {.point = vec::scale_and_add(origin, direction, 14)};
    return {.point = vec::scale_and_add(origin, direction, reach * hit->fraction), .body = hit->body_id_b};
}

std::vector<BodyId> Village::nearby(Zone area) const {
    Ref<Shape> volume = sphere::create({.radius = area.radius});
    const auto pose = transform::make(vec3f::load(area.center), quatf::identity());
    auto overlap = collide_shape::create_collector(CollectorKind::ALL);
    query::collide_shape(world, overlap, collide_shape::default_settings(), volume, pose, filter);
    std::vector<BodyId> bodies;
    bodies.reserve(overlap.hits.length);
    for (uint32_t i = 0; i < overlap.hits.length; ++i)
        bodies.push_back(overlap.hits[i].body_id_b);
    std::sort(bodies.begin(), bodies.end());
    bodies.erase(std::unique(bodies.begin(), bodies.end()), bodies.end());
    return bodies;
}

void Village::magic(unsigned keys) {
    const bool repeat = spell == FIREBALL && (keys & FIRE) && tick - fired >= COOLDOWN;
    const bool cast = (keys & TRIGGER) || repeat;
    telekinesis(keys);
    if (cast && (spell == FIREBALL || spell == BLACK_HOLE)) {
        Float3 origin = staff_tip();
        const auto shape = sphere::create({.radius = orb_radius});
        const auto eye_position = vec3f::load(eye());
        const auto offset = vec3f::subtract(vec3f::load(origin), eye_position);
        auto sweep = cast_shape::create_collector(CollectorKind::CLOSEST);
        const auto pose = transform::make(eye_position, quatf::identity());
        query::cast_shape(world, sweep, cast_shape::default_settings(), shape, pose, offset, filter);
        if (const auto *hit = cast_shape::hit(sweep)) {
            const auto contact = vec3f::scale_and_add(eye_position, offset, hit->fraction);
            vec3f::store(origin, vec3f::scale_and_add(contact, hit->normal, hit->penetration_depth + .01f));
        }
        const float speed = spell == FIREBALL ? 43 : 32;
        constexpr float reach = 250;
        const Target hit = target(reach);
        const Float3 point = hit.body == NONE ? vec::scale_and_add(eye(), view.direction(), reach) : hit.point;
        launch(spell, origin, vec::scale(vec::normalize(vec::subtract(point, origin)), speed));
    }
    if (cast) fired = tick;
    freeze(cast && spell == FREEZE);
    levitate(cast && spell == LEVITATE);
    black_hole();
    meteors(cast && spell == METEORS);
    shockwave(cast && spell == SHOCKWAVE);
    earth_wall(cast && spell == EARTH_WALL);
}

void Village::contacts() {
    const auto events = world::contact_begin_events(world);
    for (uint32_t i = 0; i < events.length; ++i) {
        const auto &hit = events[i];
        for (Shot &shot : shots)
            if (shot.body == hit.body_id_a || shot.body == hit.body_id_b) shot.hit = true;
    }
    for (Shot &shot : shots) {
        if (shot.body == NONE || rigid_body::get_motion_type(world, shot.body) == MotionType::KINEMATIC) continue;
        const uint32_t lifetime = shot.spell == BLACK_HOLE ? 64 : 180;
        if (!shot.hit && tick - shot.start < lifetime) continue;
        Float3 p;
        vec3f::store(p, rigid_body::get_position(world, shot.body));
        rigid_body::remove(world, shot.body);
        if (shot.spell == BLACK_HOLE) {
            p.y = std::max(p.y, 3.5f);
            lights.hole = {.center = p, .radius = 12, .tick = tick};
        } else if (shot.hit) {
            explode(p, shot.spell == FIREBALL ? 5.6f : 3.3f);
        }
        shot = {};
    }
    release_unsupported();
}
