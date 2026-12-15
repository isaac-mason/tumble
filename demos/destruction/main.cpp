#include "app.h"
#include "city.h"

#include <algorithm>
#include <cmath>
#include "samples/app/vec.h"

using tumble::Float3;

static Aim view;
static Weapon selected;
static constexpr float ZOOM = 1.49f;

int effects(const Frame &frame, Instance *out);
int viewmodel(const Playback &sample, Aim view, Float3 eye, Instance *out);

void event(const sapp_event *e) {
    if (e->type == SAPP_EVENTTYPE_UNFOCUSED) {
        control(~0u, false);
        sapp_lock_mouse(false);
    }
    if (e->type == SAPP_EVENTTYPE_MOUSE_MOVE && sapp_mouse_locked()) {
        view.yaw += e->mouse_dx * .0027f;
        view.pitch = std::clamp(view.pitch - e->mouse_dy * .0027f, -1.48f, 1.48f);
        aim(view);
    }
    if (e->type == SAPP_EVENTTYPE_MOUSE_DOWN) {
        if (!sapp_mouse_locked()) sapp_lock_mouse(true);
        if (e->mouse_button == SAPP_MOUSEBUTTON_LEFT) control(FIRE | TRIGGER, true);
        if (e->mouse_button == SAPP_MOUSEBUTTON_RIGHT && selected == REMOTE) control(DETONATE, true);
    }
    if (e->type == SAPP_EVENTTYPE_MOUSE_UP && e->mouse_button == SAPP_MOUSEBUTTON_LEFT) control(FIRE, false);
    const bool down = e->type == SAPP_EVENTTYPE_KEY_DOWN;
    if ((!down && e->type != SAPP_EVENTTYPE_KEY_UP) || e->key_repeat) return;
    switch (e->key_code) {
    case SAPP_KEYCODE_W: control(FORWARD, down); break;
    case SAPP_KEYCODE_S: control(BACK, down); break;
    case SAPP_KEYCODE_A: control(LEFT, down); break;
    case SAPP_KEYCODE_D: control(RIGHT, down); break;
    case SAPP_KEYCODE_LEFT_SHIFT: control(SPRINT, down); break;
    case SAPP_KEYCODE_Q:
    case SAPP_KEYCODE_1:
    case SAPP_KEYCODE_2:
    case SAPP_KEYCODE_3:
        if (down) {
            selected =
                e->key_code == SAPP_KEYCODE_Q ? Weapon((selected + 1) % WEAPON_COUNT) : Weapon(e->key_code - SAPP_KEYCODE_1);
            select_weapon(selected);
        }
        break;
    case SAPP_KEYCODE_SPACE:
        if (down) control(JUMP, true);
        break;
    case SAPP_KEYCODE_T:
        if (down) control(THREADS, true);
        break;
    case SAPP_KEYCODE_N:
        if (down) night = !night;
        break;
    case SAPP_KEYCODE_H:
        if (down) show_ui(!show_hud);
        break;
    case SAPP_KEYCODE_M:
        if (down) control(DEMOLISH, true);
        break;
    case SAPP_KEYCODE_ESCAPE:
        if (down) sapp_lock_mouse(false);
        break;
    case SAPP_KEYCODE_R:
        if (down) {
            view = {};
            aim(view);
            control(RESET, true);
        }
        break;
    default: break;
    }
}

void prepare(Draw &draw, const Playback &sample, Instance *grouped) {
    const Frame &frame = sample.to;
    Float3 eye = vec::lerp(sample.from.eye, frame.eye, sample.fraction);
    draw.view = camera(eye, vec::add(eye, view.direction()), ZOOM);
    draw.light = {{eye.x, eye.y, eye.z, night ? 1.f : 0.f}, {}};
    uint32_t recent = 0;
    for (const Blast &blast : frame.blasts) {
        if (blast.tick <= recent || blast.effect == IMPACT) continue;
        recent = blast.tick;
        float strength = expf(-5.f * (frame.tick - recent) * STEP);
        auto &fire = draw.light.fire;
        fire[0] = blast.center.x;
        fire[1] = blast.center.y;
        fire[2] = blast.center.z;
        fire[3] = strength * blast.radius * 3;
    }
    auto &counts = draw.counts;
    auto &ends = draw.ends;
    for (int i = 0; i < frame.count; ++i)
        ++counts[frame.instances[i].mesh];
    Instance held[8];
    int held_count = viewmodel(sample, view, eye, held);
    for (int i = 0; i < held_count; ++i)
        ++counts[held[i].mesh];
    for (int i = 1; i < MESH_COUNT; ++i)
        ends[i] = ends[i - 1] + counts[i - 1];
    for (int i = 0; i < frame.count; ++i) {
        Instance item = sample.pose(i);
        grouped[ends[item.mesh]++] = item;
        if (item.mesh >= FLOOR || item.position.y > 3 || item.color >> 24 == SKY) continue;
        float width = std::min(item.size.x + .65f, 5.f), depth = std::min(item.size.z + .65f, 5.f);
        grouped[ends[SHADOW]++] = {{item.position.x, 0, item.position.z}, {0, 0, 0, 1}, {width, 1, depth}, 0, SHADOW};
        ++counts[SHADOW];
    }
    for (int i = 0; i < held_count; ++i)
        grouped[ends[held[i].mesh]++] = held[i];
    counts[MOTES] = effects(frame, grouped + ends[SHADOW]);
    ends[MOTES] = ends[SHADOW] + counts[MOTES];
}
