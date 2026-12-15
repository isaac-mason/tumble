#include "layout.h"
#include "draw_math.h"

#include <algorithm>

using namespace layout;
using tumble::Float3;
using tumble::Float4;

static constexpr uint32_t ebony = 0x472341, brass = 0xd7782e;
static constexpr Part shaft[] = {
    {.center = {0, -.23f, 0}, .size = {.083f, .94f, .083f}, .color = ebony, .mesh = DRUM},
    {.center = {0, -.19f, 0}, .size = {.103f, .31f, .103f}, .color = 0x955337, .mesh = DRUM},
    {.center = {0, -.03f, 0}, .size = {.123f, .048f, .123f}, .color = brass, .mesh = DRUM},
    {.center = {0, .12f, 0}, .size = {.112f, .045f, .112f}, .color = gold, .mesh = DRUM},
    {.center = {0, .19f, 0}, .size = {.16f, .06f, .16f}, .color = brass, .mesh = DRUM},
    {.center = {0, .235f, 0}, .size = {.19f, .04f, .19f}, .color = gold, .mesh = DRUM},
};

static constexpr float scale = .23f;

struct Pose {
    Float3 origin, tip;
    Float4 rotation;

    Float3 point(Float3 local) const { return vec::scale_and_add(origin, vec::rotate(rotation, local), scale); }
};

static Pose pose(Aim view, Float3 eye, Spell spell, float sway, float time, uint32_t fired) {
    const float elapsed = time - fired * STEP;
    const float kick = !fired ? 0 : std::clamp(std::min(elapsed / .09f, (.38f - elapsed) / .29f), 0.f, 1.f);
    const float slam = spell == SHOCKWAVE ? kick : 0;
    Float3 rest = {.65f + sway - .28f * slam, -.54f + std::abs(sway) + .009f * sinf(3 * time) - .18f * slam, -.92f};
    Float4 camera = vec::quat_multiply(vec::quat_axis_angle({0, 1, 0}, -view.yaw), vec::quat_axis_angle({1, 0, 0}, view.pitch));
    Float4 tilt = vec::quat_multiply(vec::quat_axis_angle({1, 0, 0}, -.23f - .45f * kick - .53f * slam),
                                     vec::quat_axis_angle({0, 0, 1}, .21f + .22f * kick));
    Float3 crystal = {0, .474f + .019f * sinf(4 * time), 0};
    return {vec::scale_and_add(eye, vec::rotate(camera, rest), scale), crystal, vec::quat_multiply(camera, tilt)};
}

Float3 Village::staff_tip() const {
    const Pose held = pose(view, eye(), spell, stride.sway, tick * STEP, fired);
    return held.point(held.tip);
}

int viewmodel(const Playback &sample, Aim view, Float3 eye, Instance *out) {
    const Frame &frame = sample.to;
    const float time = std::lerp(float(sample.from.tick), float(frame.tick), sample.fraction) * STEP;
    const float sway = std::lerp(sample.from.sway, frame.sway, sample.fraction);
    const Pose held = pose(view, eye, frame.spell, sway, time, frame.fired);
    int count = 0;
    auto draw = [&](Part part) {
        Instance &item = out[count++];
        item = model(part);
        item.position = held.point(part.center);
        item.rotation = vec::quat_multiply(held.rotation, part.rotation);
        item.size = vec::scale(item.size, scale);
    };
    static_assert(std::size(shaft) + 17 <= MAX_STAFF);
    for (Part part : shaft) draw(part);
    const auto tint = colors[frame.spell];
    for (float side : {-1.f, 1.f}) {
        for (int i = 0; i < 6; ++i) {
            float arc = .24f + i * .41f;
            float width = .069f - .007f * i;
            draw({.center = {side * .189f * sinf(arc), .448f - .197f * cosf(arc), 0},
                  .size = {width, .098f, width}, .color = i < 2 ? brass : gold,
                  .rotation = vec::quat_axis_angle({0, 0, 1}, side * (arc - quarter_turn))});
        }
        draw({.center = {side * .17f, .61f, 0}, .size = {.037f, .037f, .037f}, .color = tint,
              .surface = GLOW, .rotation = vec::quat_axis_angle({0, 0, 1}, .785f)});
    }
    Float4 spin = vec::quat_axis_angle({0, 1, 0}, 1.6f * time);
    Float4 cut = vec::quat_axis_angle({0, 0, 1}, .785f);
    draw({.center = held.tip, .size = {.16f, .16f, .116f},
          .color = tint, .surface = CRYSTAL, .rotation = vec::quat_multiply(spin, cut)});
    draw({.center = {0, .048f, 0}, .size = {.094f, .027f, .094f}, .color = tint, .surface = GLOW, .mesh = DRUM});
    const float age = time - frame.fired * STEP;
    if (frame.fired && age >= 0 && age < .1f) {
        const float size = .12f * (1 - age / .1f);
        out[count++] = model({.center = held.point(held.tip), .size = {size, size, size},
                              .color = tint, .surface = GLOW, .mesh = BALL});
    }
    return count;
}
