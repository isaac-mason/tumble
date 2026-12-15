#include "store.h"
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
static constexpr unsigned actions = RESET | RESTOCK | THREADS;
static std::atomic<bool> running;
static std::atomic<unsigned> controls;
static std::thread simulation;
static bool night;

static void run_store(Store &store, uint32_t &generation, uint32_t restock);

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

    uint32_t generation = 0, restocks = 0;
    while (running) {
        World *world = world::create(settings);
        {
            Store store(*world, moving, fixed);
            ++generation;
            run_store(store, generation, ++restocks);
        }
        settings.tasks.worker_count = world->settings.tasks.worker_count;
        world::destroy(world);
    }
    thread_pool::destroy(pool);
}

static void run_store(Store &store, uint32_t &generation, uint32_t restock) {
    World &world = store.world;
    constexpr auto interval = std::chrono::round<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / steps_per_second));
    auto next = Clock::now();
    while (running) {
        unsigned keys = controls.fetch_and(~actions);
        if (keys & THREADS) world::set_worker_count(world, world.settings.tasks.worker_count == 1 ? WORKERS : 1);
        if (keys & RESTOCK) return;
        if (keys & RESET) ++generation;

        const auto start = Clock::now();
        store.move(keys & ~THREADS);
        store.slide_doors(keys & RESET);
        world::step(world, STEP);
        store.collapse_displays();
        const float impact = store.record_impacts();
        store.finish_move(impact);
        store.collect_groceries();
        const auto elapsed = Clock::now() - start;

        Frame &frame = writable_frame();
        frame.time = next;
        frame.generation = generation;
        frame.store = restock;
        frame.milliseconds = std::chrono::duration<float, std::milli>(elapsed).count();
        frame.workers = world.settings.tasks.worker_count;
        store.snapshot(frame);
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
    if (event->type == SAPP_EVENTTYPE_UNFOCUSED) controls = 0;
    if (event->type == SAPP_EVENTTYPE_MOUSE_MOVE && (event->modifiers & SAPP_MODIFIER_LMB))
        orbit_camera(event->mouse_dx, event->mouse_dy);

    const bool down = event->type == SAPP_EVENTTYPE_KEY_DOWN;
    if ((!down && event->type != SAPP_EVENTTYPE_KEY_UP) || event->key_repeat) return;
    struct Binding {
        sapp_keycode key;
        Control control;
    };
    constexpr Binding movement[] = {
        {.key = SAPP_KEYCODE_W, .control = PUSH},
        {.key = SAPP_KEYCODE_S, .control = BACK},
        {.key = SAPP_KEYCODE_A, .control = LEFT},
        {.key = SAPP_KEYCODE_D, .control = RIGHT},
        {.key = SAPP_KEYCODE_SPACE, .control = RIDE},
        {.key = SAPP_KEYCODE_LEFT_SHIFT, .control = SPRINT},
        {.key = SAPP_KEYCODE_RIGHT_SHIFT, .control = RIGHT_SPRINT},
    };
    for (auto binding : movement) {
        if (binding.key != event->key_code) continue;
        if (down) controls.fetch_or(binding.control);
        else controls.fetch_and(~binding.control);
        return;
    }
    if (!down) return;
    switch (event->key_code) {
    case SAPP_KEYCODE_T: controls.fetch_or(THREADS); break;
    case SAPP_KEYCODE_N: night = !night; break;
    case SAPP_KEYCODE_H: toggle_hud(); break;
    case SAPP_KEYCODE_B:
    case SAPP_KEYCODE_R:
        controls.fetch_or(event->key_code == SAPP_KEYCODE_B ? RESTOCK : RESET);
        reset_camera();
        break;
    default: break;
    }
}

static void draw() {
    const Playback sample = playback();
    if (!sample.to.count || sapp_width() <= 0 || sapp_height() <= 0) return;
    const float dt = std::min(float(sapp_frame_duration()), .05f);
    View view = chase_camera(sample, dt);
    view.night = night;
    render(sample, view, dt);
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
    app.width = 1280;
    app.height = 720;
    app.window_title = TITLE;
    app.logger.func = slog_func;
    return app;
}
