#include "renderer.h"

#include <algorithm>
#include <array>

View chase(const Playback &sample, float dt) {
    static uint32_t generation;
    static Float4 heading;
    static float speed, height;
    auto car = sample.pose(0);
    auto &frame = sample.to;
    if (frame.generation != generation) {
        generation = frame.generation;
        heading = frame.heading;
        speed = frame.speed;
        height = car.position.y;
    }
    heading = vec::quat_slerp(heading, frame.heading, 1 - expf(-dt * (frame.sliding ? 5 : 9)));
    speed += (frame.speed - speed) * (1 - expf(-dt * 3));
    height += (car.position.y - height) * (1 - expf(-dt * 9));
    Float3 back = vec::rotate(heading, {0, 0, 1});
    Float3 eye = vec::scale_and_add(car.position, back, 8.5f + .063f * speed);
    eye.y = height + 3.55f + speed * .033f;
    Float3 target = vec::scale_and_add(car.position, back, -3.6f - .052f * speed);
    target.y = height + .15f;
    return {eye, target, false};
}

struct Puff {
    Float3 position;
    float life;
};

void effects(const Playback &sample, float dt, std::vector<Instance> &out) {
    static std::array<Instance, 768> marks;
    static std::array<Puff, 64> smoke;
    static Float3 previous[2];
    static uint32_t generation, total, puffs;
    static float spacing[2];
    static bool sliding;
    auto &frame = sample.to;
    if (generation != frame.generation) {
        generation = frame.generation;
        total = 0;
        sliding = false;
        smoke = {};
    }
    if (frame.boost > 0) {
        for (float sign : {-1.f, 1.f}) {
            auto car = sample.pose(0);
            Float3 p = vec::add(car.position, vec::rotate(frame.heading, {sign * .38f, -.3f, 2.55f}));
            float length = 1.16f + .42f * sinf(frame.ticks * 2.7f);
            out.push_back({p, frame.heading, {.23f, .23f, length}, tint(0x52fff4, EXHAUST), BLOCK});
        }
    }
    bool skid = frame.sliding && frame.grounded && sample.pose(0).position.y < 1.1f;
    for (int i = 0; i < 2; ++i) {
        Float3 p = sample.pose(3 + i).position;
        p.y = .04f;
        Float3 delta = vec::subtract(previous[i], p);
        float length = vec::length(delta);
        if (sliding && skid) {
            if (length < .11f) continue;
            if (length < 3) {
                Float4 q = vec::quat_axis_angle({0, 1, 0}, atan2f(delta.x, delta.z));
                marks[total % marks.size()] = {vec::lerp(p, previous[i], .5f), q, {.42f, 1, length + .08f}, tint(0x292638), SKID};
                spacing[i] += length;
                if (spacing[i] > .76f) {
                    spacing[i] = 0;
                    p.y = .32f;
                    smoke[puffs++ % smoke.size()] = {p, 1};
                }
                ++total;
            }
        }
        previous[i] = p;
    }
    sliding = skid;
    out.insert(out.end(), marks.begin(), marks.begin() + std::min<size_t>(total, marks.size()));
    for (auto &puff : smoke) {
        puff.life -= dt * 1.4f;
        if (puff.life <= 0) continue;
        float size = 1.7f - .95f * puff.life;
        puff.position.y += 2.3f * dt;
        out.push_back({puff.position, identity, {size, size, puff.life}, tint(0xffeddf), SMOKE});
    }
}
