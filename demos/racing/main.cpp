#include "rivals.h"
#include "renderer.h"
#include "hud.h"
#include "sokol_log.h"
#include "tumble_thread_pool/thread_pool.h"

#include <algorithm>
#include <atomic>
#include <optional>
#include <thread>

using namespace tumble;
using Clock = std::chrono::steady_clock;

static constexpr int WORKERS = 4;
static std::atomic<bool> running, paused;
static std::atomic<unsigned> controls;
static std::thread simulation;
static Editor editor;
static bool night;

static void run_race(WorldSettings &settings, RaceLayers layers, const Session &session, uint32_t &generation);

static void simulate() {
    dispatch::init();
    ThreadPool *pool = thread_pool::create(WORKERS);
    WorldSettings settings{};
    thread_pool::use(settings.tasks, *pool);
    auto layer = [&] { return world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings)); };
    RaceLayers layers{layer(), layer(), layer()};
    world_settings::enable_collision(settings, layers.moving, layers.moving);
    world_settings::enable_collision(settings, layers.moving, layers.fixed);
    world_settings::enable_collision(settings, layers.moving, layers.surface);
    settings.ccd.linear_cast_threshold = .65f;

    Session session;
    uint32_t generation = 0;
    while (running) {
        if (!next_race(session)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(4));
            continue;
        }
        run_race(settings, layers, session, generation);
    }
    thread_pool::destroy(pool);
}

bool Run::step(unsigned keys) {
    if (keys & RESET || cell_at(car.state.position) < 0) car.reset(spawn(lap.track, lap.checkpoint));
    car.drive(lap.track, keys);
    world::step(*world, STEP);
    car.read();
    lap.recording.inputs.push_back(uint8_t(keys));
    return lap.advance(car);
}

void Race::step(unsigned keys) {
    if (finished == racers || ++ticks <= 0) return;
    if (drivers[0].time) keys = steer(0, player.car, player.lap);
    if (keys & RESET || cell_at(player.car.state.position) < 0)
        player.car.reset(spawn(player.lap.track, player.lap.checkpoint));
    player.car.drive(player.lap.track, keys);
    for (int i = 1; i < racers; ++i) {
        Rival &r = rivals[i - 1];
        r.car.drive(r.lap.track, steer(i, r.car, r.lap));
    }
    world::step(*player.world, STEP);
    update(0, player.car, player.lap);
    for (int i = 1; i < racers; ++i) update(i, rivals[i - 1].car, rivals[i - 1].lap);
}

static void run_race(WorldSettings &settings, RaceLayers layers, const Session &session, uint32_t &generation) {
    Course course(session.track);
    Replay best{};
    Start start = spawn(session.track, session.track.start());
    int lap = 1, last = 0;
    constexpr auto interval = std::chrono::round<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / frequency));
    while (running) {
        Run player(settings, layers, session, course, start);
        std::optional<Race> race;
        if (session.race) {
            race.emplace(player, layers, session.car);
            if (race->rivals.empty()) race.reset();
        }
        std::optional<Run> ghost;
        if (!best.inputs.empty()) ghost.emplace(settings, layers, session, course, best.initial);
        ++generation;
        auto next = Clock::now();
        while (running) {
            if (race_pending()) return;
            auto keys = controls.fetch_and(~(RESET | THREADS));
            if (keys & THREADS) {
                settings.tasks.worker_count = settings.tasks.worker_count == 1 ? WORKERS : 1;
                world::set_worker_count(*player.world, settings.tasks.worker_count);
                if (ghost) world::set_worker_count(*ghost->world, settings.tasks.worker_count);
                keys &= ~THREADS;
            }
            if (keys & RESET) ++generation;
            auto begin = Clock::now();
            size_t tick = player.lap.recording.inputs.size();
            bool driving = !paused;
            if (driving && race) race->step(keys);
            else if (driving && (tick || (keys & (GAS | REVERSE)))) {
                if (player.step(keys)) {
                    start = player.car.state;
                    last = int(tick + 1);
                    if (best.inputs.empty() || tick + 1 < best.inputs.size()) best = std::move(player.lap.recording);
                    ++lap;
                    break;
                }
                if (tick < best.inputs.size()) ghost->step(best.inputs[tick]);
            }
            Frame &frame = writable_frame();
            frame.milliseconds = std::chrono::duration<float, std::milli>(Clock::now() - begin).count();
            player.snapshot(frame);
            if (ghost && tick < best.inputs.size()) ghost->car.draw(frame, true);
            frame.race = race.has_value();
            frame.lap = lap;
            if (race) race->snapshot(frame);
            frame.count = int(frame.instances.size());
            frame.revision = session.revision;
            frame.generation = generation;
            frame.time = next;
            frame.best = int(best.inputs.size());
            frame.last = last;
            publish_frame();
            next = std::max(next + interval, Clock::now());
            std::this_thread::sleep_until(next);
        }
    }
}

static void init() {
    init_renderer();
    editor.init();
    running = true;
    simulation = std::thread(simulate);
}

static void event(const sapp_event *event) {
    if (event->type == SAPP_EVENTTYPE_UNFOCUSED) controls = 0;
    if (editor.active) editor.mouse(*event);
    paused = editor.active;
    bool down = event->type == SAPP_EVENTTYPE_KEY_DOWN;
    if ((!down && event->type != SAPP_EVENTTYPE_KEY_UP) || event->key_repeat) return;
    auto key = event->key_code;
    if (down && key == SAPP_KEYCODE_E) editor.toggle();
    else if (down && key == SAPP_KEYCODE_H) toggle_hud();
    else if (down && key == SAPP_KEYCODE_N) night = !night;
    else if (down && key == SAPP_KEYCODE_T) controls.fetch_or(THREADS);
    else if (down && key >= SAPP_KEYCODE_1 && key <= SAPP_KEYCODE_3) editor.select(key - SAPP_KEYCODE_1);
    else if (down && editor.active) editor.key(key);
    else if (down && (key == SAPP_KEYCODE_C || key == SAPP_KEYCODE_M || key == SAPP_KEYCODE_ENTER)) {
        if (key == SAPP_KEYCODE_C) editor.session.car = (editor.session.car + 1) % std::size(garage);
        if (key == SAPP_KEYCODE_M) editor.session.race = !editor.session.race;
        ++editor.session.revision;
        start_race(editor.session);
    } else if (down && key == SAPP_KEYCODE_R) controls.fetch_or(RESET);
    paused = editor.active;
    struct Binding { sapp_keycode key; Control control; };
    constexpr Binding driving[] = {
        {SAPP_KEYCODE_W, GAS}, {SAPP_KEYCODE_UP, GAS}, {SAPP_KEYCODE_S, REVERSE}, {SAPP_KEYCODE_DOWN, REVERSE},
        {SAPP_KEYCODE_A, LEFT}, {SAPP_KEYCODE_LEFT, LEFT}, {SAPP_KEYCODE_D, RIGHT}, {SAPP_KEYCODE_RIGHT, RIGHT},
        {SAPP_KEYCODE_SPACE, BRAKE}
    };
    for (auto binding : driving) {
        if (key != binding.key) continue;
        if (down && !editor.active) controls.fetch_or(binding.control);
        else controls.fetch_and(~binding.control);
    }
}

static void draw() {
    auto sample = playback();
    if (sapp_width() <= 0 || sapp_height() <= 0) return;
    if (!editor.active && (!sample.to.count || sample.to.revision != editor.session.revision)) return;
    float dt = std::min(.05f, float(sapp_frame_duration()));
    View view = editor.active ? View{} : chase(sample, dt);
    view.night = night;
    render(sample, editor, view, dt);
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
