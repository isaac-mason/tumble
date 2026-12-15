#include "city.h"
#include "renderer.h"

#include <algorithm>
#include <cmath>
#include "draw_math.h"

using tumble::Float3;
using tumble::Float4;

static constexpr Part launcher[] = {
    {.center = {0, 0, .33f}, .size = {.32f, .08f, .32f}, .color = 0xffab25, .mesh = DRUM},
    {.center = {0, 0, .15f}, .size = {.28f, .28f, .28f}, .color = 0x42536b, .mesh = DRUM},
    {.center = {0, 0, -.02f}, .size = {.30f, .06f, .30f}, .color = 0x54e4d1, .surface = GLOW, .mesh = DRUM},
    {.center = {0, 0, -.13f}, .size = {.26f, .16f, .26f}, .color = 0x637991, .mesh = DRUM},
    {.center = {0, 0, -.26f}, .size = {.32f, .1f, .32f}, .color = 0x2a334b, .mesh = DRUM},
    {.center = {0, 0, .49f}, .size = {.31f, .24f, .31f}, .color = 0x26314b, .mesh = DRUM}};

static constexpr Part cannon[] = {{.center = {}, .size = {.46f, .72f, .46f}, .color = 0x28283e, .mesh = DRUM},
                                  {.center = {0, 0, -.39f}, .size = {.53f, .1f, .53f}, .color = 0xb88246, .mesh = DRUM},
                                  {.center = {0, 0, .14f}, .size = {.51f, .08f, .51f}, .color = 0xe3a850, .mesh = DRUM},
                                  {.center = {0, 0, .45f}, .size = {.53f, .18f, .53f}, .color = 0x43364b, .mesh = DRUM}};

static constexpr Part remote[] = {{.center = {}, .size = {.38f, .37f, .39f}, .color = 0xcf433e},
                                  {.center = {0, .02f, 0}, .size = {.4f, .07f, .41f}, .color = 0xffc545},
                                  {.center = {0, .21f, 0}, .size = {.29f, .05f, .31f}, .color = 0x272b42},
                                  {.center = {0, .254f, 0}, .size = {.12f, .038f, .13f}, .color = 0xff6039, .surface = GLOW}};

static constexpr float scale = .25f;

struct Pose {
    Float3 origin, tip;
    Float4 rotation;

    Float3 point(Float3 local) const { return vec::scale_and_add(origin, vec::rotate(rotation, local), scale); }
};

static Pose pose(Aim view, Float3 eye, Weapon weapon, float sway, float time, uint32_t fired) {
    const float elapsed = time - fired * STEP;
    constexpr float attack = .09f, cooldown = COOLDOWN * STEP;
    float kick = !fired ? 0 : std::clamp(std::min(elapsed / attack, (cooldown - elapsed) / (cooldown - attack)), 0.f, 1.f);
    Float3 rest = {.5f + sway, -.4f + std::abs(sway) - .22f * kick, -.9f + .22f * kick};
    Float4 camera = vec::quat_multiply(vec::quat_axis_angle({0, 1, 0}, -view.yaw), vec::quat_axis_angle({1, 0, 0}, view.pitch));
    Float4 pitch = vec::quat_axis_angle({1, 0, 0}, .69813f * kick);
    Float3 end = {0, 0, weapon == ROCKET ? -.31f : weapon == CANNON ? -.44f : -.195f};
    return {vec::scale_and_add(eye, vec::rotate(camera, rest), scale), end, vec::quat_multiply(camera, pitch)};
}

Float3 City::muzzle() const {
    const Pose held = pose(view, eye(), weapon, stride.sway, tick * STEP, fired);
    return held.point(held.tip);
}

int viewmodel(const Playback &sample, Aim view, Float3 eye, Instance *out) {
    const Frame &frame = sample.to;
    const float time = std::lerp(float(sample.from.tick), float(frame.tick), sample.fraction) * STEP;
    const float sway = std::lerp(sample.from.sway, frame.sway, sample.fraction);
    const Pose held = pose(view, eye, frame.weapon, sway, time, frame.fired);
    int count = 0;
    auto draw = [&](const auto &parts) {
        for (const Part &part : parts) {
            Instance &item = out[count++];
            item = model(part);
            item.position = held.point(part.center);
            item.rotation = held.rotation;
            if (part.mesh == DRUM) item.rotation = vec::quat_multiply(item.rotation, vec::quat_axis_angle({1, 0, 0}, -1.570796f));
            item.size = vec::scale(item.size, scale);
        }
    };
    switch (frame.weapon) {
    case ROCKET: draw(launcher); break;
    case CANNON: draw(cannon); break;
    case REMOTE: draw(remote); break;
    default: break;
    }
    const float age = time - frame.fired * STEP;
    if (frame.fired && age >= 0 && age < .1f && frame.weapon != REMOTE) {
        const float size = .18f * (1 - age / .1f);
        const Float3 center = vec::add(held.tip, {0, 0, -size / scale});
        out[count++] = model({.center = held.point(center), .size = {size, size, 2 * size},
                              .color = 0xffcf48, .surface = GLOW, .mesh = BALL, .rotation = held.rotation});
    }
    return count;
}
