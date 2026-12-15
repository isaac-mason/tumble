#include "effects.h"
#include "samples/app/vec.h"

#include <algorithm>
#include <cmath>
#include <cstring>

using tumble::Float3;

float Effects::random() {
    seed = seed * 1664525u + 1013904223u;
    return (seed >> 8) * (1.f / 16777216.f);
}

static uint32_t pigment(uint32_t rgb) { return (rgb & 255) << 16 | (rgb & 0xff00) | (rgb >> 16); }

void Effects::mark(Float3 p, float x, float z, float angle, uint32_t color, int kind) {
    p.y = 0;
    marks[written++ % MARK_LIMIT] = {
        p, {std::cos(angle), std::sin(angle), float(kind), random()}, {x, 1, z}, pigment(color), DECAL};
}

enum Debris { DUST, DROP, CRUMB };
enum Stain { RUBBER, SPILL, YOLK, POWDER };

void Effects::burst(const Impact &hit, Mesh mesh) {
    const float strength = std::min(1.f, hit.speed * .072f);
    auto spray = [&](int kind, int count, float size, uint32_t color) {
        for (int i = 0; i < count; i++) {
            float angle = random() * 6.283f;
            float speed = (1 + random() * 5) * strength;
            float rise = (1 + random() * 5) * strength;
            float life = .38f + random() * .48f;
            if (kind == DUST) {
                speed *= .29f;
                rise *= .38f;
                life = mesh == SACK ? .32f : .22f;
            }
            Float3 v = {std::cos(angle) * speed, rise, std::sin(angle) * speed};
            Float3 p = vec::scale_and_add(hit.point, v, .048f);
            particles[emitted++ % PARTICLE_LIMIT] = {p,   v, 0, life, size * (.85f + .3f * random()) * strength, pigment(color),
                                                     kind};
        }
    };
    if (mesh == CUBE) {
        spray(DUST, hit.fixture ? 2 : 1, hit.fixture ? 1.65f : 1.24f, 0xffe4be);
    } else if (mesh == SACK) {
        spray(DUST, 2, 1.94f, 0xffefcd);
        mark(hit.point, 1.6f, 1.35f, random() * 6, 0xe3c395, POWDER);
    } else if (mesh == BAG) {
        spray(CRUMB, 4, .18f, 0xffb82c);
    } else if (mesh == EGG) {
        spray(DROP, 3, .18f, 0xffca2c);
        mark(hit.point, .93f, .81f, random() * 6, 0xfff8d1, YOLK);
    } else if (mesh == BOTTLE || mesh == CAN || mesh == CARTON || mesh == SAUCE) {
        uint32_t color = mesh == CARTON ? 0xfff4cd : mesh == SAUCE ? 0xe43830 : mesh == CAN ? 0xfa8530 : 0xf94a42;
        spray(DROP, mesh == CAN ? 2 : 5, .19f, color);
        float size = (mesh == CAN ? .72f : 1.4f) * (.68f + random() * .54f);
        mark(hit.point, size, size * .72f, random() * 6, color, SPILL);
    }
}

Float3 Effects::shake_offset() const {
    float t = elapsed * 50;
    return vec::scale(direction, amplitude * t * std::exp(1 - t));
}

void Effects::update(const Playback &sample, float dt) {
    const auto &frame = sample.to;
    std::memset(flash, 0, sizeof(flash));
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
        amplitude = next_puff = next_debris = 0;
    }
    elapsed += dt;
    if (!shake || elapsed > .16f) amplitude = 0;
    next_puff -= dt;
    next_debris -= dt;
    ripple.z += dt;
    for (auto &p : particles) {
        if (p.age >= p.life) continue;
        p.age += dt;
        p.p = vec::scale_and_add(p.p, p.v, dt);
        p.v.y -= (p.kind == DUST ? 1.3f : 16.f) * dt;
        if (p.p.y < .04f) {
            if (p.kind == DROP && random() < .38f) mark(p.p, .23f, .19f, random() * 6, pigment(p.color), SPILL);
            p.life = 0;
        }
    }
    const Float3 car = sample.pose(0).position;
    auto &log = frame.impacts;
    if (log.total - seen > HIT_LIMIT) seen = log.total - HIT_LIMIT;
    const Impact *puff = nullptr, *debris = nullptr;
    Mesh product = CUBE;
    while (seen != log.total) {
        const Impact &hit = log.data[seen++ % HIT_LIMIT];
        Float3 delta = vec::subtract(hit.point, car);
        if (vec::dot(delta, delta) > 24 * 24) continue;
        Mesh mesh = hit.first ? frame.instances[hit.first].mesh : CUBE;
        for (int j = hit.first; j < hit.end; j++)
            flash[j] = 1;
        if (hit.crash) {
            flash[0] = 1;
            float strength = std::min(.034f, hit.speed * .0017f);
            if (shake && strength > amplitude) {
                direction = hit.normal;
                amplitude = strength;
                elapsed = 0;
            }
        }
        if ((hit.fixture || hit.crash) && (ripple.w == 0 || ripple.z > .32f))
            ripple = {hit.point.x, hit.point.z, 0, std::min(1.f, hit.speed * .1f)};
        if ((hit.direct || hit.fixture) && (!puff || hit.speed > puff->speed)) puff = &hit;
        if (mesh != SACK && mesh != BAG && mesh != EGG && mesh != BOTTLE && mesh != CAN && mesh != CARTON && mesh != SAUCE)
            continue;
        if (!debris || hit.speed > debris->speed) {
            debris = &hit;
            product = mesh;
        }
    }
    if (debris && next_debris <= 0 && (product != SACK || next_puff <= 0)) {
        burst(*debris, product);
        next_debris = .055f;
        if (product == SACK) next_puff = .16f;
    }
    if (puff && next_puff <= 0) {
        burst(*puff, CUBE);
        next_puff = .16f;
    }
    for (int i = 0; i < 2; i++) {
        Float3 at = sample.pose(3 + i).position;
        float dx = at.x - tires[i].x, dz = at.z - tires[i].z;
        float length = std::sqrt(dx * dx + dz * dz);
        if (tracking && frame.sliding && length < .13f) continue;
        if (tracking && frame.sliding && length < 2.4f)
            mark(vec::lerp(at, tires[i], .5f), length + .045f, .32f, std::atan2(dz, dx), 0x504757, RUBBER);
        tires[i] = at;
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
        float r = p.size * (p.kind == DUST ? .78f + age * .54f : 1);
        out[count++] = {p.p, {float(p.kind), age, 0, 0}, {r, r * (p.kind == DROP ? 1.44f : 1), r}, p.color, MOTES};
    }
    return count;
}
