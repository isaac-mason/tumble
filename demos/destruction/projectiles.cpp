#include "city.h"

#include <algorithm>
#include "draw_math.h"

using namespace tumble;

static constexpr BodyId NONE = body_id::INVALID_BODY_ID;
static constexpr int STAGGER = 9;

struct Projectile {
    float radius, mass, speed, gravity, bounce;
};

static constexpr Projectile types[] = {{.radius = .14f, .mass = 1, .speed = 90, .gravity = .25f, .bounce = 0},
                                       {.radius = .42f, .mass = 340, .speed = 55, .gravity = 1, .bounce = .48f},
                                       {.radius = .22f, .mass = 2, .speed = 27, .gravity = 1, .bounce = 0}};

void City::shoot() {
    if (weapon == REMOTE && placed == MAX_CHARGES) return;
    Shot *shot = nullptr;
    const Projectile &type = types[weapon];
    Ref<Shape> shape = sphere::create({.radius = type.radius});
    const Float3 origin = eye();
    const Float3 offset = vec::subtract(muzzle(), origin);
    auto sweep = cast_shape::create_collector(CollectorKind::CLOSEST);
    const auto pose = transform::make(vec3f::load(origin), quatf::identity());
    query::cast_shape(world, sweep, cast_shape::default_settings(), shape, pose, vec3f::load(offset), filter);
    Float3 start = vec::add(origin, offset);
    if (const auto *hit = cast_shape::hit(sweep)) {
        const auto contact = vec3f::scale_and_add(vec3f::load(origin), vec3f::load(offset), hit->fraction);
        vec3f::store(start, vec3f::scale_and_add(contact, hit->normal, hit->penetration_depth + .01f));
    }

    auto ray = cast_ray::create_collector(CollectorKind::CLOSEST);
    const Float3 forward = view.direction();
    constexpr float reach = 250;
    query::cast_ray(world, ray, cast_ray::default_settings(), {vec3f::load(origin), vec3f::load(forward), reach}, filter);
    const auto *hit = cast_ray::hit(ray);
    const Float3 target = vec::scale_and_add(origin, forward, hit ? reach * hit->fraction : reach);
    const Float3 direction = vec::normalize(vec::subtract(target, start));
    if (weapon == ROCKET) {
        const int slot = num_rockets++ % MAX_ROCKETS;
        shot = &rockets[slot];
        trails[slot] = {.start = start, .end = start, .tick = tick, .last = tick};
    } else if (weapon == CANNON) {
        shot = &balls[num_balls++ % MAX_BALLS];
        if (shot->body != NONE) rigid_body::remove(world, shot->body);
    } else {
        shot = &charges[placed++];
    }

    RigidBodySettings settings{};
    settings.shape = shape;
    settings.position = vec3f::load(start);
    settings.motion_type = MotionType::DYNAMIC;
    settings.motion_quality = MotionQuality::LINEAR_CAST;
    settings.object_layer = moving;
    settings.collision_groups = projectile_group;
    settings.observes_contacts = true;
    settings.gravity_factor = type.gravity;
    settings.mass = type.mass;
    settings.restitution = type.bounce;
    *shot = {};
    shot->body = rigid_body::create(world, settings);
    shot->fired = fired = tick;
    float speed = type.speed;
    if (weapon == ROCKET) speed -= vec::dot(vec::subtract(start, origin), direction) / STEP;
    rigid_body::set_linear_velocity(world, shot->body, vec3f::scale(vec3f::load(direction), speed));
}

void City::projectiles(unsigned keys) {
    if ((keys & (FIRE | TRIGGER)) && (!fired || tick - fired >= COOLDOWN)) shoot();
    for (Shot &ball : balls)
        if (ball.body != NONE) ball.velocity = rigid_body::get_linear_velocity(world, ball.body);

    if (keys & DETONATE)
        for (int i = 0; i < placed; ++i)
            if (!charges[i].detonate) charges[i].detonate = tick + i * STAGGER;
    if (!placed || !charges[0].detonate || charges[0].detonate > tick) return;
    Float3 p;
    vec3f::store(p, rigid_body::get_position(world, charges[0].body));
    rigid_body::remove(world, charges[0].body);
    std::move(charges + 1, charges + placed, charges);
    charges[--placed] = {};
    explode(p, 12, SHOCKWAVE);
}

void City::punch(Shot &ball) {
    const BodyId target = ball.hit;
    ball.hit = NONE;
    if (!rigid_body::get_user_data(world, target) || rigid_body::get_motion_type(world, target) != MotionType::STATIC) return;
    const auto change = vec3f::subtract(ball.velocity, rigid_body::get_linear_velocity(world, ball.body));
    float impulse = types[CANNON].mass * vec3f::length(change);
    if (impulse < 700) return;
    damage(target, impulse / 1800);
    release_unsupported();
    if (rigid_body::get_motion_type(world, target) == MotionType::DYNAMIC) {
        float fraction = types[CANNON].mass / (types[CANNON].mass + rigid_body::get_mass(world, target));
        auto shared = vec3f::scale(ball.velocity, fraction);
        rigid_body::set_linear_velocity(world, ball.body, shared);
        rigid_body::set_linear_velocity(world, target, shared);
    }
    Float3 p;
    vec3f::store(p, rigid_body::get_position(world, ball.body));
    blasts[explosions++ % MAX_BLASTS] = {.center = p, .radius = 1, .tick = tick, .effect = IMPACT};
}

static void crush(City &city, const ContactBeginEvent &hit) {
    World &world = city.world;
    const float a = rigid_body::get_inverse_mass(world, hit.body_id_a);
    const float b = rigid_body::get_inverse_mass(world, hit.body_id_b);
    if ((a && b) || hit.contact_index < 0) return;
    const BodyId target = a ? hit.body_id_b : hit.body_id_a;
    if (!rigid_body::get_user_data(world, target)) return;
    auto &pair = world.contacts.contacts[hit.contact_index];
    auto *manifold = contacts::find_manifold(world.contacts, pair, hit.sub_shape_id_a, hit.sub_shape_id_b);
    if (!manifold) return;
    float impulse = 0;
    for (uint32_t j = 0; j < manifold->point_count; ++j)
        impulse += manifold->points[j].normal_impulse;
    if (impulse > 300) city.damage(target, impulse / 850);
}

void City::contacts() {
    const auto events = world::contact_begin_events(world);
    for (uint32_t i = 0; i < events.length; ++i) {
        const auto &hit = events[i];
        auto record = [&](auto &shots) {
            for (Shot &s : shots) {
                if (s.attached || s.hit != NONE) continue;
                if (hit.body_id_a == s.body) s.hit = hit.body_id_b;
                if (hit.body_id_b == s.body) s.hit = hit.body_id_a;
            }
        };
        if (num_rockets) record(rockets);
        if (num_balls) record(balls);
        if (placed) record(charges);
        crush(*this, hit);
    }
    for (Shot &ball : balls)
        if (ball.hit != NONE) punch(ball);
    for (Shot &charge : charges) {
        if (charge.hit == NONE || charge.attached) continue;
        fixed_constraint::create(world, charge.body, charge.hit, {.auto_detect_point = true});
        charge.attached = true;
    }
    for (int i = 0; i < MAX_ROCKETS; ++i) {
        Shot &rocket = rockets[i];
        if (rocket.body == NONE) continue;
        Trail &trail = trails[i];
        trail.last = tick;
        vec3f::store(trail.end, rigid_body::get_position(world, rocket.body));
        if (rocket.hit == NONE && tick == rocket.fired) {
            const auto velocity = rigid_body::get_linear_velocity(world, rocket.body);
            rigid_body::set_linear_velocity(world, rocket.body, vec3f::scale(vec3f::normalize_or_zero(velocity), types[ROCKET].speed));
        }
        if (rocket.hit == NONE && tick - rocket.fired < 150) continue;
        rigid_body::remove(world, rocket.body);
        if (rocket.hit != NONE) explode(trail.end, 7);
        rocket = {};
    }
    release_unsupported();
}
