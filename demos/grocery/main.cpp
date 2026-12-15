#include <algorithm>
#include <cmath>
#include "app.h"
#include "samples/app/vec.h"
#include "effects.h"
#include "tumble/physics/collision/cast_utils.h"

using tumble::Float3;

static Effects effects;
static bool following = true;
static float orbit = -0.22f;
static float elevation = 4.4f;

void event(const sapp_event *e) {
    if (e->type == SAPP_EVENTTYPE_UNFOCUSED) control(~0u, false);
    if (e->type == SAPP_EVENTTYPE_MOUSE_MOVE && (e->modifiers & SAPP_MODIFIER_LMB)) {
        following = false;
        orbit -= e->mouse_dx * 0.007f;
        elevation = fminf(11, fmaxf(1, elevation + e->mouse_dy * 0.025f));
    }
    bool down = e->type == SAPP_EVENTTYPE_KEY_DOWN;
    if ((!down && e->type != SAPP_EVENTTYPE_KEY_UP) || e->key_repeat) return;
    switch (e->key_code) {
    case SAPP_KEYCODE_W:
        control(GAS, down);
        break;
    case SAPP_KEYCODE_S:
        control(REVERSE, down);
        break;
    case SAPP_KEYCODE_A:
        control(LEFT, down);
        break;
    case SAPP_KEYCODE_D:
        control(RIGHT, down);
        break;
    case SAPP_KEYCODE_SPACE:
        control(BRAKE, down);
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
    case SAPP_KEYCODE_B:
    case SAPP_KEYCODE_R:
        if (down) {
            control(e->key_code == SAPP_KEYCODE_B ? RESTOCK : RESET, true);
            following = true;
            orbit = -0.22f;
            elevation = 4.4f;
        }
        break;
    default:
        break;
    }
}

static float clear_view(const Playback &sample, Float3 focus, Float3 eye) {
    using namespace tumble;
    float reach = 1;
    for (int i = 0; i < sample.to.fixture_count; i++) {
        const auto &bounds = sample.to.fixtures[i];
        const Instance obj = sample.pose(bounds.instance);
        const auto q = obj.rotation;
        const Float4 inverse = {-q.x, -q.y, -q.z, q.w};
        Float3 origin = vec::rotate(inverse, vec::subtract(focus, obj.position));
        Float3 delta = vec::rotate(inverse, vec::subtract(eye, focus));
        Vec3f half = vec3f::add(vec3f::load(bounds.half_size), vec3f::splat(.3f));
        float hit = cast_utils::ray_distance_to_box3({vec3f::load(origin), vec3f::load(delta), 1}, {vec3f::negate(half), half});
        reach = std::min(reach, hit);
    }
    return std::max(.43f, reach);
}

static bool contact_shadow(Instance &shadow, const Instance &item, Float3 half, Float3 eye) {
    float dx = item.position.x - eye.x, dz = item.position.z - eye.z;
    if (dx * dx + dz * dz > 36 * 36 || item.position.y > half.x + half.y + half.z + 1) return false;
    Float3 x = vec::rotate(item.rotation, {half.x, 0, 0});
    Float3 y = vec::rotate(item.rotation, {0, half.y, 0});
    Float3 z = vec::rotate(item.rotation, {0, 0, half.z});
    float gap = item.position.y - std::abs(x.y) - std::abs(y.y) - std::abs(z.y);
    if (gap >= 1) return false;
    auto horizontal = [](Float3 v) { return v.x * v.x + v.z * v.z; };
    Float3 axis = horizontal(x) > horizontal(z) ? x : z;
    if (horizontal(y) > horizontal(axis)) axis = y;
    float scale = 1.f / std::sqrt(horizontal(axis));
    float u = axis.x * scale, v = axis.z * scale;
    auto radius = [&](float a, float b) {
        return std::abs(a * x.x + b * x.z) + std::abs(a * y.x + b * y.z) + std::abs(a * z.x + b * z.z);
    };
    float w = radius(u, v), h = radius(-v, u);
    float blur = .14f + .35f * std::min(w, h);
    shadow = {{item.position.x, 0, item.position.z}, {u, v, blur, std::clamp(1 - gap, 0.f, 1.f)}, {w, 1, h}, 0, SHADOW};
    return true;
}

void prepare(Draw &draw, const Playback &sample, Instance *grouped) {
    const Frame &frame = sample.to;
    const Instance car = sample.pose(0);
    static Float3 previous = car.position;
    static auto heading = car.rotation;
    static uint32_t generation = frame.generation;
    static float reach = 1;
    const float dt = fminf(float(sapp_frame_duration()), 0.05f);
    effects.update(sample, dt);
    float movement = vec::length(vec::subtract(previous, car.position));
    previous = car.position;
    if (generation != frame.generation || movement > 3) {
        heading = car.rotation;
        generation = frame.generation;
        reach = 1;
    }
    if (following && movement > 0.01f && movement < 3) orbit *= expf(-dt * 2.1f);
    heading = vec::quat_slerp(heading, car.rotation, 1 - expf(-dt * 9));
    const Float3 offset = vec::rotate(heading, {8.5f * sinf(orbit), 0, 8.5f * cosf(orbit)});
    Float3 eye = vec::add(car.position, offset);
    eye.x = std::clamp(eye.x, 1 - WALL, WALL - 1);
    eye.z = std::clamp(eye.z, 1 - WALL, WALL - 1);
    float distance = vec::length(vec::subtract(eye, car.position));
    eye.y = std::min(9.1f, car.position.y + elevation + 0.65f * (8.5f - distance));
    const float clear = clear_view(sample, vec::add(car.position, {0, .4f, 0}), eye);
    reach += (clear - reach) * (1 - expf(-dt * (clear < reach ? 15 : 4)));
    eye.x = car.position.x + (eye.x - car.position.x) * reach;
    eye.z = car.position.z + (eye.z - car.position.z) * reach;
    eye.y = std::min(9.1f, eye.y + 2.8f * (1 - reach));
    const float near_sign = std::clamp((4.f - std::abs(eye.z - SIGN_ROW)) * .35f, 0.f, 1.f);
    eye.y = std::min(eye.y, 9.1f - 3.3f * near_sign);
    Float3 target = vec::scale_and_add(car.position, offset, -.32f * reach);
    draw.view = camera(eye, target, effects.ripple);
    Float3 beam = vec::rotate(car.rotation, {0, 0, -1});
    draw.light = {{car.position.x, car.position.z, beam.x, beam.z},
                        {effects.ripple.x, effects.ripple.y, effects.ripple.z, effects.ripple.w},
                        {night ? 1.f : 0.f, 0, 0, 0}};
    auto &counts = draw.counts;
    auto &starts = draw.starts;
    for (int i = 0; i < frame.count; i++)
        ++counts[frame.instances[i].mesh];
    for (int i = 1; i < MESH_COUNT; i++)
        starts[i] = starts[i - 1] + counts[i - 1];
    int fixture = 0, caster = 0;
    for (int i = 0; i < frame.count; i++) {
        Instance &item = grouped[starts[frame.instances[i].mesh]++];
        item = sample.pose(i);
        bool structure = fixture < frame.fixture_count && frame.fixtures[fixture].instance == i;
        bool body = caster < frame.caster_count && frame.casters[caster] == i;
        if (!structure && !body) continue;
        if (body) ++caster;
        Float3 half = structure ? frame.fixtures[fixture++].half_size : vec::scale(item.size, .5f);
        if (contact_shadow(grouped[starts[SHADOW]], item, half, eye)) {
            ++starts[SHADOW];
            ++counts[SHADOW];
        }
    }
    counts[DECAL] = effects.draw_marks(grouped + starts[SHADOW]);
    starts[DECAL] = starts[SHADOW] + counts[DECAL];
    counts[MOTES] = effects.draw_particles(grouped + starts[DECAL]);
    starts[MOTES] = starts[DECAL] + counts[MOTES];
}

const char *hints(int width) {
    return width >= 460   ? "WASD DRIVE  SPACE BRAKE  R RESET  B RESTOCK  T THREADS  N NIGHT  H: HIDE UI"
           : width >= 268 ? "H: HIDE UI  WASD  SPACE  R  B  T  N NIGHT"
                          : "H: HIDE UI  N NIGHT";
}
