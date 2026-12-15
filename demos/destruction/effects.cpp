#include "city.h"
#include "renderer.h"

#include <algorithm>
#include <cmath>
#include "draw_math.h"

using tumble::Float3;

int effects(const Frame &frame, Instance *out) {
    constexpr int lobes = 10, puffs = 8, sparks = 16, trail_length = 35;
    static_assert(MAX_BLASTS * (lobes + puffs + sparks + 2) + MAX_ROCKETS * trail_length < 4096);
    int count = 0;
    auto sprite = [&](Float3 p, float size, float opacity, uint32_t color, Surface surface = MATTE) {
        out[count++] = model({.center = p, .size = {size, size, opacity}, .color = color, .surface = surface, .mesh = MOTES});
    };
    for (const auto &trail : frame.trails) {
        if (!trail.tick || frame.tick - trail.last > trail_length) continue;
        float age = float(frame.tick - trail.last);
        if (age == 0) sprite(trail.end, .84f, 1, 0xffde69, FLAME);
        int steps = int(trail.last - trail.tick + 1);
        Float3 travel = vec::normalize(vec::subtract(trail.end, trail.start));
        Float3 side = vec::normalize(vec::cross(travel, {0, 1, 0}));
        Float3 start = vec::scale_and_add(trail.start, side, .5f);
        start.y -= .38f;
        for (int i = 1; i < std::min(steps - 1, trail_length); ++i) {
            Float3 p = vec::lerp(trail.end, start, float(i) / steps);
            float t = (age + i) / trail_length;
            p.y += .16f * t * t;
            sprite(p, .19f + .36f * t, .85f - t, 0xecd9c6);
        }
    }

    for (const auto &blast : frame.blasts) {
        if (!blast.tick) continue;
        float age = (frame.tick - blast.tick) * STEP;
        if (age > 3) continue;
        uint32_t seed = blast.tick;
        auto random = [&]() {
            seed = 1664525 * seed + 1013904223;
            return float(seed >> 8) / 16777216;
        };
        auto direction = [&]() { return vec::normalize({random() * 2 - 1, random() * 1.6f - .48f, random() * 2 - 1}); };
        const float radius = blast.radius;
        if (blast.effect == IMPACT) {
            if (age < .26f) sprite(blast.center, .45f + age * 4, .75f - age * 3, 0xbda698);
            continue;
        }
        if (age < 2 * STEP) sprite(blast.center, radius * .94f, 1, 0xffffcd, FLAME);
        if (blast.effect == SHOCKWAVE && age < .42f) {
            float t = age / .42f;
            sprite({blast.center.x, .035f, blast.center.z}, radius * 3 * t * (2 - t), 1 - t, 0xffe599, RING);
        }
        for (int i = 0; i < lobes; ++i) {
            Float3 ray = direction();
            float t = age / (.29f + .12f * random());
            float span = radius * (.64f + .44f * random());
            if (t >= 1 || age < 2 * STEP) continue;
            float spread = t * (2 - t);
            Float3 p = vec::scale_and_add(blast.center, ray, radius * spread * .59f);
            p.y += radius * t * .23f;
            const uint32_t ramp[] = {0xfff8af, 0xffd131, 0xff8024, 0xf44728, 0xbc3139};
            sprite(p, span * (.42f + .83f * spread), std::min(1.f, (1 - t) * 4), ramp[int(t * 5)], FLAME);
        }
        for (int i = 0; i < puffs; ++i) {
            Float3 drift = direction();
            float t = (age - .16f) / (1.9f + .9f * random());
            if (t <= 0 || t >= 1) continue;
            Float3 p = vec::scale_and_add(blast.center, drift, radius * (.42f + .4f * t));
            p.y += radius * t * 1.55f;
            p.x += radius * t * t * .4f;
            uint32_t color = i % 2 ? 0x544d60 : 0x786978;
            sprite(p, radius * (.64f + 1.15f * t), std::min(t * 7, .90f * (1 - t)), color, SMOKE);
        }
        for (int i = 0; i < sparks; ++i) {
            Float3 ray = direction();
            Float3 velocity = vec::scale(ray, radius * (1.4f + random() * 2));
            float t = age / (.38f + .37f * random());
            if (t >= 1) continue;
            Float3 p = vec::scale_and_add(blast.center, velocity, age);
            p.y -= age * age * 7;
            velocity.y -= age * 14;
            sprite(p, radius * .032f, 1 - t * t, 0xffde69, SPARK);
            out[count - 1].rotation = {velocity.x, velocity.y, velocity.z, .052f};
        }
    }
    return count;
}
