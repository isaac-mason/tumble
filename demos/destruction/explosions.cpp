#include "city.h"

#include <algorithm>
#include "draw_math.h"

using namespace tumble;

void City::explode(Float3 center, float radius, Effect effect) {
    knockback(center, radius);
    blasts[explosions++ % MAX_BLASTS] = {.center = center, .radius = radius, .tick = tick, .effect = effect};
    Ref<Shape> volume = sphere::create({.radius = radius});
    auto overlap = collide_shape::create_collector(CollectorKind::ALL);
    const auto pose = transform::make(vec3f::load(center), quatf::identity());
    query::collide_shape(world, overlap, collide_shape::default_settings(), volume, pose, filter);

    for (uint32_t i = 0; i < overlap.hits.length; ++i) {
        const auto &hit = overlap.hits[i];
        damage(hit.body_id_b, 3 * hit.penetration / radius);
    }
    release_unsupported();
    BodyId previous = body_id::INVALID_BODY_ID;
    for (uint32_t i = 0; i < overlap.hits.length; ++i) {
        BodyId id = overlap.hits[i].body_id_b;
        if (id == previous) continue;
        previous = id;
        if (rigid_body::get_motion_type(world, id) != MotionType::DYNAMIC) continue;
        Vec3f p = rigid_body::get_position(world, id);
        Vec3f delta = vec3f::subtract(p, vec3f::load(center));
        float strength = std::max(0.f, 1 - vec3f::length(delta) / radius);
        Vec3f away = vec3f::normalize_or_zero(vec3f::scale_and_add(delta, vec3f::axis_y(), 2));
        float impulse = rigid_body::get_mass(world, id) * 27 * strength;
        rigid_body::add_impulse_at_position(world, id, vec3f::scale(away, impulse),
                                            vec3f::scale_and_add(p, vec3f::axis_y(), .23f));
    }
}

void City::demolition() {
    struct Charge {
        int delay;
        Float3 center;
        float radius;
    };
    static constexpr Charge sequence[] = {
        {.delay = 0, .center = {-11, 2, -7}, .radius = 11},   {.delay = 14, .center = {0, 3, -7}, .radius = 12},
        {.delay = 28, .center = {11, 2, -7}, .radius = 11},   {.delay = 42, .center = {10, 3, -23}, .radius = 14},
        {.delay = 56, .center = {-10, 3, -23}, .radius = 14}, {.delay = 70, .center = {0, 5, -16}, .radius = 18},
        {.delay = 115, .center = {-6, 12, -6}, .radius = 14}, {.delay = 141, .center = {9, 15, -9}, .radius = 15}};
    for (const auto &charge : sequence)
        if (countdown == charge.delay) explode(charge.center, charge.radius, SHOCKWAVE);
    countdown = countdown == sequence[std::size(sequence) - 1].delay ? -1 : countdown + 1;
}
