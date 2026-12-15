#include "city.h"
#include "renderer.h"
#include "hud.h"
#include "sokol_app.h"
#include "sokol_log.h"
#include "tumble_thread_pool/thread_pool.h"

#include <algorithm>
#include <atomic>
#include <thread>

using namespace tumble;
using Clock = std::chrono::steady_clock;

static constexpr int WORKERS = 4;
static constexpr unsigned actions = RESET | JUMP | DETONATE | TRIGGER | DEMOLISH | THREADS;
static std::atomic<bool> running;
static std::atomic<unsigned> controls;
static std::thread simulation;
static bool night;
static std::atomic<Aim> look;
static std::atomic<Weapon> selection;

static void run_city(City &city, uint32_t generation);

static void simulate() {
    dispatch::init();
    ThreadPool *pool = thread_pool::create(WORKERS);
    WorldSettings settings{};
    thread_pool::use(settings.tasks, *pool);
    const auto moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    const auto fixed = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, moving, moving);
    world_settings::enable_collision(settings, moving, fixed);
    settings.ccd.linear_cast_threshold = 0.65f;

    uint32_t generation = 0;
    while (running) {
        World *world = world::create(settings);
        {
            City city(*world, moving, fixed);
            run_city(city, ++generation);
        }
        settings.tasks.worker_count = world->settings.tasks.worker_count;
        world::destroy(world);
    }
    thread_pool::destroy(pool);
}

void City::step(unsigned keys) {
    ++tick;
    view = look.load();
    weapon = selection.load();
    walk(keys);
    if (keys & DEMOLISH) countdown = 0;
    if (countdown >= 0) demolition();
    projectiles(keys);
    world::step(world, STEP);
    contacts();
}

static void run_city(City &city, uint32_t generation) {
    World &world = city.world;
    constexpr auto interval =
        std::chrono::round<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / steps_per_second));
    auto next = Clock::now();
    while (running) {
        unsigned keys = controls.fetch_and(~actions);
        if (keys & THREADS) world::set_worker_count(world, world.settings.tasks.worker_count == 1 ? WORKERS : 1);
        if (keys & RESET) return;

        const auto start = Clock::now();
        city.step(keys);
        const auto elapsed = Clock::now() - start;

        Frame &frame = writable_frame();
        frame.time = next;
        frame.generation = generation;
        frame.milliseconds = std::chrono::duration<float, std::milli>(elapsed).count();
        frame.workers = world.settings.tasks.worker_count;
        city.snapshot(frame);
        publish_frame();

        next = std::max(next + interval, Clock::now());
        std::this_thread::sleep_until(next);
    }
}

static void init() {
    init_renderer();
    running = true;
    simulation = std::thread(simulate);
}

static void event(const sapp_event *event) {
    if (event->type == SAPP_EVENTTYPE_UNFOCUSED) {
        controls = 0;
        sapp_lock_mouse(false);
    }
    if (event->type == SAPP_EVENTTYPE_MOUSE_MOVE && sapp_mouse_locked()) {
        Aim view = look.load();
        view.yaw += event->mouse_dx * .0027f;
        view.pitch = std::clamp(view.pitch - event->mouse_dy * .0027f, -1.48f, 1.48f);
        look.store(view);
    }
    if (event->type == SAPP_EVENTTYPE_MOUSE_DOWN) {
        if (!sapp_mouse_locked()) sapp_lock_mouse(true);
        if (event->mouse_button == SAPP_MOUSEBUTTON_LEFT) controls.fetch_or(FIRE | TRIGGER);
        if (event->mouse_button == SAPP_MOUSEBUTTON_RIGHT && selection.load() == REMOTE) controls.fetch_or(DETONATE);
    }
    if (event->type == SAPP_EVENTTYPE_MOUSE_UP && event->mouse_button == SAPP_MOUSEBUTTON_LEFT) controls.fetch_and(~FIRE);
    const bool down = event->type == SAPP_EVENTTYPE_KEY_DOWN;
    if ((!down && event->type != SAPP_EVENTTYPE_KEY_UP) || event->key_repeat) return;
    struct Binding {
        sapp_keycode key;
        Control control;
    };
    constexpr Binding movement[] = {
        {.key = SAPP_KEYCODE_W, .control = FORWARD},
        {.key = SAPP_KEYCODE_S, .control = BACK},
        {.key = SAPP_KEYCODE_A, .control = LEFT},
        {.key = SAPP_KEYCODE_D, .control = RIGHT},
        {.key = SAPP_KEYCODE_LEFT_SHIFT, .control = SPRINT},
    };
    for (auto binding : movement) {
        if (binding.key != event->key_code) continue;
        if (down) controls.fetch_or(binding.control);
        else controls.fetch_and(~binding.control);
        return;
    }
    if (!down) return;
    switch (event->key_code) {
    case SAPP_KEYCODE_Q:
    case SAPP_KEYCODE_1:
    case SAPP_KEYCODE_2:
    case SAPP_KEYCODE_3:
        selection = event->key_code == SAPP_KEYCODE_Q ? Weapon((selection.load() + 1) % WEAPON_COUNT)
                                                      : Weapon(event->key_code - SAPP_KEYCODE_1);
        break;
    case SAPP_KEYCODE_SPACE: controls.fetch_or(JUMP); break;
    case SAPP_KEYCODE_T: controls.fetch_or(THREADS); break;
    case SAPP_KEYCODE_N: night = !night; break;
    case SAPP_KEYCODE_H: toggle_hud(); break;
    case SAPP_KEYCODE_M: controls.fetch_or(DEMOLISH); break;
    case SAPP_KEYCODE_ESCAPE: sapp_lock_mouse(false); break;
    case SAPP_KEYCODE_R:
        look.store(Aim{});
        controls.fetch_or(RESET);
        break;
    default: break;
    }
}

static void draw() {
    const Playback sample = playback();
    if (!sample.to.count || sapp_width() <= 0 || sapp_height() <= 0) return;
    render(sample, {.aim = look.load(), .night = night});
}

static void cleanup() {
    running = false;
#ifndef __EMSCRIPTEN__
    simulation.join();
#endif
    stop_renderer();
}

sapp_desc sokol_main(int, char **) {
    sapp_desc app{};
    app.init_cb = init;
    app.event_cb = event;
    app.frame_cb = draw;
    app.cleanup_cb = cleanup;
    app.high_dpi = true;
    app.width = 1280;
    app.height = 720;
    app.window_title = TITLE;
    app.logger.func = slog_func;
    return app;
}
