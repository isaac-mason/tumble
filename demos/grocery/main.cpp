#include "renderer.h"
#include "layout.h"
#include "draw_math.h"
#include "sokol_app.h"
#include "sokol_log.h"
#include "tumble/physics/collision/cast_utils.h"

#include <algorithm>
#include <cstdio>
#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

using tumble::Float3;

static bool night;
static bool show_hud = true;

static void show_ui(bool visible) {
    show_hud = visible;
#ifdef __EMSCRIPTEN__
    EM_ASM({ document.documentElement.classList.toggle("clean", !$0); }, visible);
    if (!visible) emscripten_set_window_title("Tumble | Grocery");
#else
    sapp_show_mouse(visible);
    if (!visible) sapp_set_window_title("Tumble | Grocery");
#endif
}

static void init() {
#ifdef __EMSCRIPTEN__
    show_ui(!EM_ASM_INT({ return document.documentElement.classList.contains("clean"); }));
#endif
    init_renderer();
    start_simulation();
}

static constexpr float chase_distance = 8.5f, max_height = 9.1f;
static constexpr float default_orbit = -.22f, default_elevation = 4.4f;
static bool following = true;
static float orbit = default_orbit;
static float elevation = default_elevation;

static void event(const sapp_event *e) {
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
            orbit = default_orbit;
            elevation = default_elevation;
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

static void draw() {
    const Playback sample = playback();
    const Frame &frame = sample.to;
    if (!frame.count || sapp_width() <= 0 || sapp_height() <= 0) return;
    if (show_hud && sapp_frame_count() % 15 == 0) {
        char title[80];
        snprintf(title, sizeof(title), "Tumble | %d worker%s | %.2f ms | %d/%d awake", frame.workers,
                 frame.workers == 1 ? "" : "s", frame.milliseconds, frame.awake, frame.bodies);
#ifdef __EMSCRIPTEN__
        emscripten_set_window_title(title);
#else
        sapp_set_window_title(title);
#endif
    }
    const Instance car = sample.pose(Frame::truck);
    static Float3 previous = car.position;
    static auto heading = car.rotation;
    static uint32_t generation = frame.generation;
    static float reach = 1;
    const float dt = fminf(float(sapp_frame_duration()), 0.05f);
    float movement = vec::length(vec::subtract(previous, car.position));
    previous = car.position;
    if (generation != frame.generation || movement > 3) {
        heading = car.rotation;
        generation = frame.generation;
        reach = 1;
    }
    if (following && movement > 0.01f && movement < 3) orbit *= expf(-dt * 2.1f);
    heading = vec::quat_slerp(heading, car.rotation, 1 - expf(-dt * 9));
    const Float3 offset = vec::rotate(heading, {chase_distance * sinf(orbit), 0, chase_distance * cosf(orbit)});
    Float3 eye = vec::add(car.position, offset);
    eye.x = std::clamp(eye.x, 1 - layout::WALL, layout::WALL - 1);
    eye.z = std::clamp(eye.z, 1 - layout::WALL, layout::WALL - 1);
    float distance = vec::length(vec::subtract(eye, car.position));
    eye.y = std::min(max_height, car.position.y + elevation + 0.65f * (chase_distance - distance));
    const float clear = clear_view(sample, vec::add(car.position, {0, .4f, 0}), eye);
    reach += (clear - reach) * (1 - expf(-dt * (clear < reach ? 15 : 4)));
    eye.x = car.position.x + (eye.x - car.position.x) * reach;
    eye.z = car.position.z + (eye.z - car.position.z) * reach;
    eye.y = std::min(max_height, eye.y + 2.8f * (1 - reach));
    const float near_sign = std::clamp((4.f - std::abs(eye.z - layout::SIGN_ROW)) * .35f, 0.f, 1.f);
    eye.y = std::min(eye.y, max_height - 3.3f * near_sign);
    Float3 target = vec::scale_and_add(car.position, offset, -.32f * reach);
    render(sample, {.eye = eye, .target = target, .night = night, .show_hud = show_hud}, dt);
}

static void cleanup() {
    stop_simulation();
    stop_renderer();
}

sapp_desc sokol_main(int, char **) {
    sapp_desc app{};
    app.init_cb = init;
    app.event_cb = event;
    app.frame_cb = draw;
    app.cleanup_cb = cleanup;
    app.width = 1280;
    app.height = 720;
    app.window_title = "Tumble | Grocery";
    app.logger.func = slog_func;
    return app;
}
