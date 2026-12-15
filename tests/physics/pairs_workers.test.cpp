#include "physics/pairs_scene.h"
#include "test.h"

using namespace pairs_scene;

namespace {

WorldSettings::Tasks inline_tasks(uint32_t worker_count) {
    WorldSettings::Tasks tasks;
    tasks.worker_count = worker_count;
    if (worker_count > 1) {
        tasks.enqueue_task = collide_scene::run_task_now;
        tasks.finish_task = collide_scene::finish_task_that_ran;
    }
    return tasks;
}

void check_same_as_one_worker(TestCtx &ctx, uint32_t worker_count) {
    dispatch::init();
    const Trace one = run(inline_tasks(1));
    const Trace many = run(inline_tasks(worker_count));
    CHECK(ctx, one.step_hashes.length == STEP_COUNT && many.step_hashes.length == STEP_COUNT);
    uint32_t differing = 0;
    for (uint32_t i = 0; i < STEP_COUNT; i++) differing += one.step_hashes[i] != many.step_hashes[i];
    CHECK(ctx, differing == 0);
    CHECK(ctx, one.valid && many.valid);
    CHECK(ctx, one.begins_seen > 0 && one.begins_seen == many.begins_seen);
    CHECK(ctx, one.ends_seen > 0 && one.ends_seen == many.ends_seen);
    CHECK(ctx, one.contacts_peak > 1000 && one.contacts_peak == many.contacts_peak);
    CHECK(ctx, one.sleeping_peak > 0 && one.sleeping_peak == many.sleeping_peak);
    CHECK(ctx, one.wakes > 0 && one.wakes == many.wakes);
    CHECK(ctx, one.moved_peak >= 100 && one.moved_peak == many.moved_peak);
}

}  // namespace

void test_pairs_workers_two_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 2); }

void test_pairs_workers_three_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 3); }

void test_pairs_workers_seven_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 7); }

void test_pairs_workers_sixty_four_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 64); }

void test_pairs_workers_the_scene_finds_on_a_later_worker_and_sweeps_in_blocks(TestCtx &ctx) {
    dispatch::init();
    const Trace many = run(inline_tasks(4));
    CHECK(ctx, many.found_on_a_later_worker);
    CHECK(ctx, many.used_sweep_blocks);
}

void test_pairs_workers_plan_for_one_worker_without_both_callbacks(TestCtx &ctx) {
    dispatch::init();
    auto planned_walks = [](WorldSettings::Tasks tasks) {
        Scene scene = make_scene(tasks);
        pairs::discover_pairs(*scene.world, scene.world->settings.narrowphase.speculative_contact_distance);
        const uint32_t count = scene.world->pairs.walks.length;
        world::destroy(scene.world);
        return count;
    };
    const uint32_t serial = planned_walks(inline_tasks(1));
    CHECK(ctx, serial > 0);
    auto tasks = inline_tasks(7);
    tasks.finish_task = nullptr;
    CHECK(ctx, planned_walks(tasks) == serial);
    tasks = inline_tasks(7);
    tasks.enqueue_task = nullptr;
    CHECK(ctx, planned_walks(tasks) == serial);
}
