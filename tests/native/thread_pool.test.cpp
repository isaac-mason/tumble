#include <atomic>
#include <thread>

#include "physics/ccd_scene.h"
#include "physics/collide_scene.h"
#include "physics/finish_scene.h"
#include "physics/pairs_scene.h"
#include "physics/solver_scene.h"
#include "physics/world_test_scene.h"
#include "test.h"
#include "tumble/physics/parallel_for.h"
#include "tumble_thread_pool/thread_pool.h"

namespace {

struct Hash {
    uint32_t value = 2166136261u;

    void word(uint32_t w) {
        for (int i = 0; i < 4; i++) {
            value ^= (w >> (i * 8)) & 0xffu;
            value *= 16777619u;
        }
    }
    void real(float f) { word(f != f ? 0x7fc00000u : __builtin_bit_cast(uint32_t, f)); }
    void vec3(Vec3f v) {
        real(vec3f::x(v));
        real(vec3f::y(v));
        real(vec3f::z(v));
    }
    void quat(Quatf q) {
        real(quatf::x(q));
        real(quatf::y(q));
        real(quatf::z(q));
        real(quatf::w(q));
    }
};

constexpr uint32_t PILE_LAYERS = 3;
constexpr uint32_t PILE_COLUMNS = 24;
constexpr uint32_t PILE_ROWS = 30;
constexpr uint32_t PILE_BODIES = PILE_LAYERS * PILE_COLUMNS * PILE_ROWS;
constexpr uint32_t PILE_STEPS = 40;

World *make_pile(ThreadPool *pool, uint32_t worker_count) {
    uint32_t moving;
    uint32_t not_moving;
    WorldSettings settings = make_world_test_settings(moving, not_moving);
    if (pool != nullptr) thread_pool::use(settings.tasks, *pool);
    settings.tasks.worker_count = worker_count;
    settings.sleeping.allow_sleeping = false;
    World *world = world::create(settings);
    Ref<Shape> floor = box::create({.half_extents = vec3f::make(30.0f, 1.0f, 30.0f)});
    rigid_body::create(*world, body_settings(floor, not_moving, MotionType::STATIC, {0.0f, -1.0f, 0.0f}));
    Ref<Shape> block = box::create({.half_extents = vec3f::make(0.45f, 0.4f, 0.4f)});
    Ref<Shape> ball = sphere::create({.radius = 0.4f});
    for (uint32_t i = 0; i < PILE_BODIES; i++) {
        const uint32_t column = i % PILE_COLUMNS;
        const uint32_t row = (i / PILE_COLUMNS) % PILE_ROWS;
        const uint32_t layer = i / (PILE_COLUMNS * PILE_ROWS);
        const Float3 position = {1.05f * (float)column - 12.0f + 0.05f * (float)(layer % 2), 0.45f + 1.2f * (float)layer + 0.03f * (float)(i % 7),
                                 1.0f * (float)row - 15.0f + 0.04f * (float)(i % 5)};
        rigid_body::create(*world, body_settings(i % 5 == 0 ? ball : block, moving, MotionType::DYNAMIC, position));
    }
    return world;
}

uint32_t hash_world(const World &world) {
    Hash hash;
    for (uint32_t i = 0; i < world.bodies.pool.length; i++) {
        const RigidBody *body = world.bodies.pool[i];
        if (body == nullptr) continue;
        hash.vec3(bodies::sim(world.bodies, *body).position);
        hash.quat(bodies::sim(world.bodies, *body).quaternion);
        hash.vec3(bodies::linear_velocity(world.bodies, *body));
        hash.vec3(bodies::angular_velocity(world.bodies, *body));
    }
    hash.word(bodies::awake_count(world.bodies));
    hash.word(world.contacts.contact_count);
    return hash.value;
}

uint32_t run_pile(ThreadPool *pool, uint32_t worker_count) {
    World *world = make_pile(pool, worker_count);
    Hash hash;
    for (uint32_t step = 0; step < PILE_STEPS; step++) {
        step_world(*world);
        hash.word(hash_world(*world));
    }
    world::destroy(world);
    return hash.value;
}

struct SumContext {
    std::atomic<uint32_t> *sums;
    const uint32_t *values;
    std::thread::id *threads;
};

void sum_range(uint32_t begin, uint32_t end, uint32_t worker_index, void *context) {
    const SumContext &sum = *static_cast<const SumContext *>(context);
    uint32_t total = 0;
    for (uint32_t i = begin; i < end; i++) total += sum.values[i];
    sum.sums[worker_index].fetch_add(total, std::memory_order_relaxed);
    sum.threads[worker_index] = std::this_thread::get_id();
}

struct StepperContext {
    ThreadPool *pool;
    uint32_t worker_count;
    uint32_t hash;
};

}  // namespace

void test_thread_pool_pile_is_identical_for_every_worker_count(TestCtx &ctx) {
    dispatch::init();
    CHECK(ctx, PILE_BODIES >= 256 * 8);
    const uint32_t reference = run_pile(nullptr, 1);
    const uint32_t counts[4] = {1, 2, 4, 8};
    for (uint32_t worker_count : counts) {
        ThreadPool *pool = thread_pool::create(worker_count);
        CHECK(ctx, run_pile(pool, worker_count) == reference);
        thread_pool::destroy(pool);
    }
}

void test_thread_pool_pile_is_identical_with_more_workers_than_threads_and_the_reverse(TestCtx &ctx) {
    dispatch::init();
    const uint32_t reference = run_pile(nullptr, 1);
    ThreadPool *small = thread_pool::create(2);
    CHECK(ctx, run_pile(small, 8) == reference);
    thread_pool::destroy(small);
    ThreadPool *large = thread_pool::create(8);
    CHECK(ctx, run_pile(large, 3) == reference);
    thread_pool::destroy(large);
}

void test_thread_pool_parallel_for_ranges_sum_to_the_whole(TestCtx &ctx) {
    dispatch::init();
    constexpr uint32_t COUNT = 100000;
    static uint32_t values[COUNT];
    uint32_t expected = 0;
    for (uint32_t i = 0; i < COUNT; i++) {
        values[i] = (i * 2654435761u) >> 20;
        expected += values[i];
    }
    ThreadPool *pool = thread_pool::create(6);
    uint32_t moving;
    uint32_t not_moving;
    WorldSettings settings = make_world_test_settings(moving, not_moving);
    thread_pool::use(settings.tasks, *pool);
    World *world = world::create(settings);
    CHECK(ctx, world->workers.length == 6);
    for (uint32_t round = 0; round < 300; round++) {
        std::atomic<uint32_t> sums[MAX_WORKER_COUNT];
        std::thread::id threads[MAX_WORKER_COUNT];
        for (std::atomic<uint32_t> &sum : sums) sum.store(0);
        SumContext sum_context = {sums, values, threads};
        parallel_for(*world, sum_range, COUNT, 1000, &sum_context);
        uint32_t total = 0;
        for (std::atomic<uint32_t> &sum : sums) total += sum.load();
        CHECK(ctx, total == expected);
        CHECK(ctx, threads[0] == std::thread::id{} || threads[0] == std::this_thread::get_id());
    }
    world::destroy(world);
    thread_pool::destroy(pool);
}

void test_thread_pool_worlds_step_on_threads_of_their_own_over_one_pool(TestCtx &ctx) {
    constexpr uint32_t STEPPERS = 3;
    dispatch::init();
    const uint32_t reference = run_pile(nullptr, 1);
    ThreadPool *pool = thread_pool::create(4);
    uint32_t hashes[STEPPERS] = {};
    std::thread threads[STEPPERS];
    for (uint32_t i = 0; i < STEPPERS; i++) {
        threads[i] = std::thread([pool, &hashes, i] { hashes[i] = run_pile(pool, 4); });
    }
    for (std::thread &thread : threads) thread.join();
    for (uint32_t hash : hashes) CHECK(ctx, hash == reference);
    thread_pool::destroy(pool);
}

void test_thread_pool_one_thread_pool_runs_inline(TestCtx &ctx) {
    ThreadPool *pool = thread_pool::create(1);
    WorldSettings::Tasks tasks;
    thread_pool::use(tasks, *pool);
    CHECK(ctx, tasks.worker_count == 1);
    thread_pool::destroy(pool);
}

namespace {

WorldSettings::Tasks pool_tasks(ThreadPool &pool, uint32_t worker_count) {
    WorldSettings::Tasks tasks;
    thread_pool::use(tasks, pool);
    tasks.worker_count = worker_count;
    return tasks;
}

bool same_trace(const collide_scene::Trace &a, const collide_scene::Trace &b) {
    if (a.step_hashes.length != b.step_hashes.length) return false;
    for (uint32_t i = 0; i < a.step_hashes.length; i++) {
        if (a.step_hashes[i] != b.step_hashes[i]) return false;
    }
    return a.begins_seen == b.begins_seen && a.ends_seen == b.ends_seen;
}

void check_collide_scene_matches_one_thread(TestCtx &ctx, bool listening) {
    dispatch::init();
    const collide_scene::Trace reference = collide_scene::run(WorldSettings::Tasks(), listening);
    CHECK(ctx, reference.step_hashes.length == collide_scene::STEP_COUNT);
    CHECK(ctx, reference.begins_seen > 0 && reference.ends_seen > 0);
    const uint32_t counts[3] = {2, 4, 8};
    for (uint32_t worker_count : counts) {
        ThreadPool *pool = thread_pool::create(worker_count);
        const collide_scene::Trace threaded = collide_scene::run(pool_tasks(*pool, worker_count), listening);
        CHECK(ctx, same_trace(reference, threaded));
        CHECK(ctx, threaded.used_multiple_blocks);
        thread_pool::destroy(pool);
    }
}

}  // namespace

void test_thread_pool_collide_scene_is_identical_on_every_thread_count(TestCtx &ctx) { check_collide_scene_matches_one_thread(ctx, false); }

void test_thread_pool_collide_scene_with_a_listener_that_rejects_and_edits_is_identical_on_every_thread_count(TestCtx &ctx) {
    check_collide_scene_matches_one_thread(ctx, true);
}

void test_thread_pool_collide_scene_with_a_listener_matches_over_threads_of_their_own_worlds(TestCtx &ctx) {
    constexpr uint32_t STEPPERS = 3;
    dispatch::init();
    const collide_scene::Trace reference = collide_scene::run(WorldSettings::Tasks(), true);
    ThreadPool *pool = thread_pool::create(4);
    const WorldSettings::Tasks tasks = pool_tasks(*pool, 4);
    collide_scene::Trace traces[STEPPERS];
    std::thread threads[STEPPERS];
    for (uint32_t i = 0; i < STEPPERS; i++) {
        threads[i] = std::thread([&traces, tasks, i] { traces[i] = collide_scene::run(tasks, true); });
    }
    for (std::thread &thread : threads) thread.join();
    for (const collide_scene::Trace &trace : traces) CHECK(ctx, same_trace(reference, trace));
    thread_pool::destroy(pool);
}

namespace {

bool same_solver_trace(const solver_scene::Trace &a, const solver_scene::Trace &b) {
    if (a.step_hashes.length != b.step_hashes.length) return false;
    for (uint32_t i = 0; i < a.step_hashes.length; i++) {
        if (a.step_hashes[i] != b.step_hashes[i]) return false;
    }
    return a.joint_events == b.joint_events && a.sleeping_peak == b.sleeping_peak;
}

}  // namespace

void test_thread_pool_solver_scene_is_identical_on_every_thread_count(TestCtx &ctx) {
    dispatch::init();
    const solver_scene::Trace reference = solver_scene::run(WorldSettings::Tasks());
    CHECK(ctx, reference.joint_events > 0 && reference.sleeping_peak > 0);
    const uint32_t counts[4] = {2, 3, 4, 8};
    for (uint32_t worker_count : counts) {
        ThreadPool *pool = thread_pool::create(worker_count);
        CHECK(ctx, same_solver_trace(reference, solver_scene::run(pool_tasks(*pool, worker_count))));
        thread_pool::destroy(pool);
    }
}

void test_thread_pool_solver_scene_is_identical_with_more_workers_than_threads(TestCtx &ctx) {
    dispatch::init();
    const solver_scene::Trace reference = solver_scene::run(WorldSettings::Tasks());
    ThreadPool *small = thread_pool::create(2);
    CHECK(ctx, same_solver_trace(reference, solver_scene::run(pool_tasks(*small, 8))));
    thread_pool::destroy(small);
    ThreadPool *single = thread_pool::create(1);
    CHECK(ctx, same_solver_trace(reference, solver_scene::run(pool_tasks(*single, 5))));
    thread_pool::destroy(single);
}

void test_thread_pool_solver_scene_matches_over_threads_of_their_own_worlds(TestCtx &ctx) {
    constexpr uint32_t STEPPERS = 3;
    dispatch::init();
    const solver_scene::Trace reference = solver_scene::run(WorldSettings::Tasks());
    ThreadPool *pool = thread_pool::create(4);
    const WorldSettings::Tasks tasks = pool_tasks(*pool, 4);
    solver_scene::Trace traces[STEPPERS];
    std::thread threads[STEPPERS];
    for (uint32_t i = 0; i < STEPPERS; i++) {
        threads[i] = std::thread([&traces, tasks, i] { traces[i] = solver_scene::run(tasks); });
    }
    for (std::thread &thread : threads) thread.join();
    for (const solver_scene::Trace &trace : traces) CHECK(ctx, same_solver_trace(reference, trace));
    thread_pool::destroy(pool);
}

namespace {

bool same_finish_trace(const finish_scene::Trace &a, const finish_scene::Trace &b) {
    if (a.step_hashes.length != b.step_hashes.length) return false;
    for (uint32_t i = 0; i < a.step_hashes.length; i++) {
        if (a.step_hashes[i] != b.step_hashes[i]) return false;
    }
    return a.split_candidates > 0 && a.split_candidates == b.split_candidates && a.ccd_bodies == b.ccd_bodies && a.sleeping_peak == b.sleeping_peak &&
           a.wakes == b.wakes && a.islands_at_end == b.islands_at_end && b.valid;
}

}  // namespace

void test_thread_pool_finish_scene_is_identical_on_every_thread_count(TestCtx &ctx) {
    dispatch::init();
    const finish_scene::Trace reference = finish_scene::run(WorldSettings::Tasks());
    CHECK(ctx, reference.ccd_bodies > 0 && reference.sleeping_peak > 0 && reference.wakes > 0 && reference.valid);
    const uint32_t counts[3] = {2, 4, 8};
    for (uint32_t worker_count : counts) {
        ThreadPool *pool = thread_pool::create(worker_count);
        CHECK(ctx, same_finish_trace(reference, finish_scene::run(pool_tasks(*pool, worker_count))));
        thread_pool::destroy(pool);
    }
}

void test_thread_pool_finish_scene_is_identical_with_more_workers_than_threads(TestCtx &ctx) {
    dispatch::init();
    const finish_scene::Trace reference = finish_scene::run(WorldSettings::Tasks());
    ThreadPool *small = thread_pool::create(2);
    CHECK(ctx, same_finish_trace(reference, finish_scene::run(pool_tasks(*small, 8))));
    thread_pool::destroy(small);
}

void test_thread_pool_finish_scene_matches_over_threads_of_their_own_worlds(TestCtx &ctx) {
    constexpr uint32_t STEPPERS = 3;
    dispatch::init();
    const finish_scene::Trace reference = finish_scene::run(WorldSettings::Tasks());
    ThreadPool *pool = thread_pool::create(4);
    const WorldSettings::Tasks tasks = pool_tasks(*pool, 4);
    finish_scene::Trace traces[STEPPERS];
    std::thread threads[STEPPERS];
    for (uint32_t i = 0; i < STEPPERS; i++) {
        threads[i] = std::thread([&traces, tasks, i] { traces[i] = finish_scene::run(tasks); });
    }
    for (std::thread &thread : threads) thread.join();
    for (const finish_scene::Trace &trace : traces) CHECK(ctx, same_finish_trace(reference, trace));
    thread_pool::destroy(pool);
}

namespace {

bool same_pairs_trace(const pairs_scene::Trace &a, const pairs_scene::Trace &b) {
    if (a.step_hashes.length != b.step_hashes.length) return false;
    for (uint32_t i = 0; i < a.step_hashes.length; i++) {
        if (a.step_hashes[i] != b.step_hashes[i]) return false;
    }
    return a.begins_seen == b.begins_seen && a.ends_seen == b.ends_seen && a.contacts_peak == b.contacts_peak && a.sleeping_peak == b.sleeping_peak &&
           a.wakes == b.wakes && b.valid;
}

}  // namespace

void test_thread_pool_pairs_scene_is_identical_on_every_thread_count(TestCtx &ctx) {
    dispatch::init();
    const pairs_scene::Trace reference = pairs_scene::run(WorldSettings::Tasks());
    CHECK(ctx, reference.begins_seen > 0 && reference.ends_seen > 0 && reference.sleeping_peak > 0 && reference.wakes > 0 && reference.valid);
    const uint32_t counts[3] = {2, 4, 8};
    for (uint32_t worker_count : counts) {
        ThreadPool *pool = thread_pool::create(worker_count);
        CHECK(ctx, same_pairs_trace(reference, pairs_scene::run(pool_tasks(*pool, worker_count))));
        thread_pool::destroy(pool);
    }
}

void test_thread_pool_pairs_scene_is_identical_with_more_workers_than_threads(TestCtx &ctx) {
    dispatch::init();
    const pairs_scene::Trace reference = pairs_scene::run(WorldSettings::Tasks());
    ThreadPool *small = thread_pool::create(2);
    CHECK(ctx, same_pairs_trace(reference, pairs_scene::run(pool_tasks(*small, 8))));
    thread_pool::destroy(small);
}

void test_thread_pool_pairs_scene_matches_over_threads_of_their_own_worlds(TestCtx &ctx) {
    constexpr uint32_t STEPPERS = 3;
    dispatch::init();
    const pairs_scene::Trace reference = pairs_scene::run(WorldSettings::Tasks());
    ThreadPool *pool = thread_pool::create(4);
    const WorldSettings::Tasks tasks = pool_tasks(*pool, 4);
    pairs_scene::Trace traces[STEPPERS];
    std::thread threads[STEPPERS];
    for (uint32_t i = 0; i < STEPPERS; i++) {
        threads[i] = std::thread([&traces, tasks, i] { traces[i] = pairs_scene::run(tasks); });
    }
    for (std::thread &thread : threads) thread.join();
    for (const pairs_scene::Trace &trace : traces) CHECK(ctx, same_pairs_trace(reference, trace));
    thread_pool::destroy(pool);
}

void test_thread_pool_dense_pile_with_a_free_body_slot(TestCtx &ctx) {
    dispatch::init();
    const uint32_t reference = solver_scene::dense_pile_hash(ctx, WorldSettings::Tasks());
    ThreadPool *pool = thread_pool::create(4);
    CHECK(ctx, solver_scene::dense_pile_hash(ctx, pool_tasks(*pool, 7)) == reference);
    thread_pool::destroy(pool);
}

void test_thread_pool_block_outputs_merge_in_item_order(TestCtx &ctx) {
    uint32_t moving, not_moving;
    WorldSettings settings = make_world_test_settings(moving, not_moving);
    ThreadPool *pool = thread_pool::create(4);
    thread_pool::use(settings.tasks, *pool);
    World *world = world::create(settings);
    BlockOutputs<collections::Array<uint32_t>> buffers;
    auto outputs = parallel_for_outputs(buffers, *world, 997, 13, [](auto &out, uint32_t begin, uint32_t end, uint32_t) {
        for (uint32_t i = begin; i < end; i++) if (i % 3 == 0) out.push(i);
    });
    uint32_t next = 0;
    for (uint32_t b = 0; b < outputs.length; b++) {
        for (uint32_t i = 0; i < outputs[b].length; i++) {
            CHECK(ctx, outputs[b][i] == next);
            next += 3;
        }
    }
    CHECK(ctx, outputs.length == 16 && next == 999);
    world::destroy(world);
    thread_pool::destroy(pool);
}

void test_thread_pool_ccd_candidates_and_impacts_match_one_worker(TestCtx &ctx) {
    const uint32_t reference = ccd_scene::run(ctx, {});
    const uint32_t counts[] = {2, 7};
    for (uint32_t count : counts) {
        ThreadPool *pool = thread_pool::create(count);
        CHECK(ctx, ccd_scene::run(ctx, pool_tasks(*pool, count)) == reference);
        thread_pool::destroy(pool);
    }
}
