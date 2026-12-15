#include "village.h"
#include "draw_math.h"

#include <algorithm>

using tumble::Float3;

struct Sprites {
    Instance *out;
    int count = 0;

    void add(Float3 p, float size, uint32_t color, Surface surface, float alpha = 1) {
        if (count >= MAX_MOTES || alpha <= 0) return;
        out[count++] = model({.center = p, .size = {size, size, alpha}, .color = color, .surface = surface, .mesh = MOTES});
    }

    void streak(Float3 p, Float3 length, float width, uint32_t color) {
        if (count >= MAX_MOTES) return;
        add(p, width, color, SPARK);
        out[count - 1].rotation = {length.x, length.y, length.z, 1};
    }
};

static void burst(Sprites &fx, Zone blast, float age) {
    if (age > .83f) return;
    uint32_t seed = blast.tick;
    auto random = [&]() {
        seed = 1664525 * seed + 1013904223;
        return float(seed >> 8) / 16777216;
    };
    const float radius = blast.radius;
    if (age < 2 * STEP) fx.add(blast.center, radius * 1.15f, 0xffffce, FLAME);
    for (int i = 0; i < 32; ++i) {
        Float3 direction = vec::normalize({random() * 2 - 1, random() * 1.7f - .61f, random() * 2 - 1});
        if (i < 12) {
            float t = age / (.32f + .17f * random());
            if (t >= 1 || age < 2 * STEP) continue;
            float spread = t * (2 - t);
            Float3 p = vec::scale_and_add(blast.center, direction, radius * spread * .58f);
            p.y += radius * t * .25f;
            constexpr uint32_t ramp[] = {0xfff8af, 0xffd131, 0xff8024, 0xf44728, 0xbc3139};
            fx.add(p, radius * (.49f + .51f * spread), ramp[int(t * 5)], FLAME, std::min(1.f, (1 - t) * 4));
        } else {
            Float3 velocity = vec::scale(direction, radius * (1.4f + random() * 1.5f));
            Float3 p = vec::scale_and_add(blast.center, velocity, age);
            p.y -= age * age * 7;
            velocity.y -= age * 14;
            fx.streak(p, vec::scale(velocity, .06f), .115f * (1 - age), 0xffe56b);
        }
    }
}

static Float3 orbit(Float3 center, float radius, float angle, float y) {
    return {center.x + radius * cosf(angle), center.y + y, center.z + radius * sinf(angle)};
}

static void vortex(Sprites &fx, Zone hole, Float3 eye, float time) {
    Float3 toward = vec::subtract(eye, hole.center);
    Float3 core = vec::scale_and_add(hole.center, vec::normalize(toward), std::min(3.8f, vec::length(toward) * .2f));
    fx.add(core, 5.1f, colors[BLACK_HOLE], VORTEX);
    for (int i = 0; i < 240; ++i) {
        const float t = i / 240.f;
        float angle = 4 * time + 14 * t + (i % 3) * 2.0944f;
        float r = 2 + 5 * t;
        auto p = orbit(hole.center, r, angle, .42f * r * sinf(angle) + .24f * sinf(i * 2.4f));
        fx.add(p, .42f * (1 - t) + .09f, i % 3 ? 0xcd60ff : 0xffd0ef, STAR, 1 - t * .55f);
    }
}

static void field(Sprites &fx, Zone zone, Spell spell, float time) {
    const bool ice = spell == FREEZE;
    const float radius = zone.radius;
    if (ice) fx.add(zone.center, radius * 2, colors[spell], HOURGLASS);
    else fx.add({zone.center.x, .12f, zone.center.z}, radius * 2.3f, colors[spell], RING);
    for (int i = 0; i < 180; ++i) {
        float t = i / 180.f;
        float y = ice ? 2 * t - 1 : 2 * fmodf(t + .18f * time, 1.f) - 1;
        float span = radius * sqrtf(1 - y * y);
        Float3 p = orbit(zone.center, span, i * 2.4f + (ice ? 0 : .37f * time), radius * y);
        if (ice) fx.add(p, .17f + .23f * t, i % 2 ? 0xd7ffff : colors[spell], STAR);
        else fx.streak(p, {0, .64f, 0}, .08f, i % 2 ? colors[spell] : 0xfff9af);
    }
}

static void ground(Sprites &fx, Zone area, Spell spell, float age) {
    const bool wave = spell == SHOCKWAVE;
    if (wave) fx.add(area.center, area.radius * 2.3f, colors[spell], RING);
    for (int i = 0; i < 110; ++i) {
        const float y = wave ? .2f : age * 4;
        Float3 p = orbit(area.center, area.radius * (1 + .05f * sinf(i)), i * 2.4f, y);
        fx.streak(p, {0, .45f + .3f * sinf(13 * age + i), 0}, .1f, colors[spell]);
    }
}

int effects(const Frame &frame, Instance *out) {
    Sprites fx{.out = out};
    const Lights &lights = frame.lights;
    const float time = frame.tick * STEP;
    auto age = [&](Zone event) { return (frame.tick - event.tick) * STEP; };
    if (lights.hole.tick) vortex(fx, lights.hole, frame.eye, time);
    if (lights.lift.tick) field(fx, lights.lift, LEVITATE, time);
    if (lights.ice.tick) field(fx, lights.ice, FREEZE, time);
    if (lights.wave.tick) ground(fx, lights.wave, SHOCKWAVE, age(lights.wave));
    if (lights.wall.tick && age(lights.wall) < .8f) ground(fx, lights.wall, EARTH_WALL, age(lights.wall));
    if (lights.holding) {
        for (int i = 0; i < 54; ++i) {
            float angle = i * .1164f + 4 * time;
            fx.add(orbit(lights.tether, 1, angle, .7f * sinf(angle * 2)), .13f, colors[TELEKINESIS], STAR);
        }
    }
    for (const Zone &blast : lights.blasts)
        if (blast.tick) burst(fx, blast, age(blast));
    for (int i = 0; i < frame.flights; ++i) {
        const Flight &flight = frame.flight[i];
        const bool dark = flight.spell == BLACK_HOLE;
        float size = flight.spell == METEORS ? 1.45f : .91f;
        fx.add(flight.position, size, colors[flight.spell], dark ? VORTEX : FLAME);
        for (int j = 1; j < 18; ++j) {
            float t = j / 18.f;
            const float travel = flight.age - .22f * t;
            if (travel <= 0) break;
            const float width = std::min(1.f, travel / .1f);
            Float3 p = vec::scale_and_add(flight.position, flight.velocity, -.22f * t);
            p.x += width * .19f * sinf(j + 12 * time);
            fx.add(p, width * size * (1 - t), dark ? colors[BLACK_HOLE] : j < 6 ? 0xffec65 : 0xff5526, dark ? STAR : FLAME, 1 - t);
        }
    }
    return fx.count;
}
