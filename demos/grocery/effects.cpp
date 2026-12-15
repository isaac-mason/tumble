#include "effects.h"
#include "draw_math.h"

#include <algorithm>
#include <cmath>

using tumble::Float3;

float Effects::random() {
    seed = seed * 1664525u + 1013904223u;
    return (seed >> 8) * (1.f / 16777216.f);
}

void Effects::mark(Float3 p, float x, float z, float angle, uint32_t color, int kind) {
    p.y = 0;
    marks[written++ % MARK_LIMIT] = {
        p, {std::cos(angle), std::sin(angle), float(kind), random()}, {x, 1, z}, swap_red_blue(color), DECAL};
}

enum Debris { FLOUR, DROP, CRUMB };
enum Stain { RUBBER, SPILL, YOLK, POWDER };

struct Spray {
    Mesh mesh;
    Debris kind;
    int count;
    float size;
    uint32_t color;
};

static const Spray *spray_for(Mesh mesh) {
    static constexpr Spray sprays[] = {
        {.mesh = SACK, .kind = FLOUR, .count = 2, .size = 1.94f, .color = 0xffefcd},
        {.mesh = BAG, .kind = CRUMB, .count = 4, .size = .18f, .color = 0xffb82c},
        {.mesh = EGG, .kind = DROP, .count = 3, .size = .18f, .color = 0xffca2c},
        {.mesh = CAN, .kind = DROP, .count = 2, .size = .19f, .color = 0xfa8530},
        {.mesh = CARTON, .kind = DROP, .count = 5, .size = .19f, .color = 0xfff4cd},
        {.mesh = SAUCE, .kind = DROP, .count = 5, .size = .19f, .color = 0xe43830},
        {.mesh = BOTTLE, .kind = DROP, .count = 5, .size = .19f, .color = 0xf94a42},
    };
    for (const Spray &spray : sprays)
        if (spray.mesh == mesh) return &spray;
    return nullptr;
}

void Effects::burst(const Impact &hit) {
    const Spray *spray = spray_for(hit.mesh);
    if (!spray) return;
    const float strength = std::min(1.f, hit.speed * .072f);
    for (int i = 0; i < spray->count; i++) {
        float angle = random() * 6.283f;
        float speed = (1 + random() * 5) * strength;
        float rise = (1 + random() * 5) * strength;
        float life = .38f + random() * .48f;
        if (spray->kind == FLOUR) {
            speed *= .29f;
            rise *= .38f;
            life = .32f;
        }
        Float3 velocity = {std::cos(angle) * speed, rise, std::sin(angle) * speed};
        particles[emitted++ % PARTICLE_LIMIT] = {
            .position = vec::scale_and_add(hit.point, velocity, .048f),
            .velocity = velocity,
            .age = 0,
            .life = life,
            .size = spray->size * (.85f + .3f * random()) * strength,
            .color = swap_red_blue(spray->color),
            .kind = spray->kind,
        };
    }
    if (hit.mesh == SACK) {
        mark(hit.point, 1.6f, 1.35f, random() * 6, 0xe3c395, POWDER);
    } else if (hit.mesh == EGG) {
        mark(hit.point, .93f, .81f, random() * 6, 0xfff8d1, YOLK);
    } else if (spray->kind == DROP) {
        float size = (hit.mesh == CAN ? .72f : 1.4f) * (.68f + random() * .54f);
        mark(hit.point, size, size * .72f, random() * 6, spray->color, SPILL);
    }
}

void Effects::update(const Playback &sample, float dt) {
    const auto &frame = sample.to;
    if (store != frame.store) {
        seed = 1;
        store = frame.store;
        written = emitted = seen = 0;
        for (auto &p : particles)
            p.life = 0;
    }
    if (generation != frame.generation) {
        generation = frame.generation;
        tracking = false;
        ripple = {};
        next_debris = 0;
    }
    next_debris -= dt;
    ripple.z += dt;
    for (auto &p : particles) {
        if (p.age >= p.life) continue;
        p.age += dt;
        p.position = vec::scale_and_add(p.position, p.velocity, dt);
        p.velocity.y -= (p.kind == FLOUR ? 1.3f : 16.f) * dt;
        if (p.position.y < .04f) {
            if (p.kind == DROP && random() < .38f) mark(p.position, .23f, .19f, random() * 6, swap_red_blue(p.color), SPILL);
            p.life = 0;
        }
    }
    react_to_impacts(frame.impacts, sample.pose(Frame::basket).position);
    scuff_marks(sample);
}

void Effects::react_to_impacts(const Impacts &log, Float3 basket) {
    if (log.total - seen > HIT_LIMIT) seen = log.total - HIT_LIMIT;
    const Impact *debris = nullptr;
    while (seen != log.total) {
        const Impact &hit = log.data[seen++ % HIT_LIMIT];
        Float3 delta = vec::subtract(hit.point, basket);
        if (vec::dot(delta, delta) > 24 * 24) continue;
        if (hit.fixture && (ripple.w == 0 || ripple.z > .32f))
            ripple = {hit.point.x, hit.point.z, 0, std::min(1.f, hit.speed * .1f)};
        if (!spray_for(hit.mesh)) continue;
        if (!debris || hit.speed > debris->speed) debris = &hit;
    }
    if (debris && next_debris <= 0) {
        burst(*debris);
        next_debris = debris->mesh == SACK ? .16f : .055f;
    }
}

void Effects::scuff_marks(const Playback &sample) {
    const Frame &frame = sample.to;
    for (int i = 0; i < 2; i++) {
        Float3 at = sample.pose(Frame::rear_wheels + i).position;
        float dx = at.x - wheels[i].x, dz = at.z - wheels[i].z;
        float length = std::sqrt(dx * dx + dz * dz);
        if (tracking && frame.sliding && length < .13f) continue;
        if (tracking && frame.sliding && length < 2.4f)
            mark(vec::lerp(at, wheels[i], .5f), length + .035f, .11f, std::atan2(dz, dx), 0x504757, RUBBER);
        wheels[i] = at;
    }
    tracking = frame.sliding;
}

int Effects::draw_marks(Instance *out) const {
    int count = std::min(written, uint32_t(MARK_LIMIT));
    uint32_t start = written - count;
    for (int i = 0; i < count; i++)
        out[i] = marks[(start + i) % MARK_LIMIT];
    return count;
}

int Effects::draw_particles(Instance *out) const {
    int count = 0;
    for (const auto &p : particles) {
        if (p.age >= p.life) continue;
        float age = p.age / p.life;
        float r = p.size * (p.kind == FLOUR ? .78f + age * .54f : 1);
        out[count++] = {p.position, {float(p.kind), age, 0, 0}, {r, r * (p.kind == DROP ? 1.44f : 1), r}, p.color, MOTES};
    }
    return count;
}
