#include "physics/finish_scene.h"
#include "test.h"

using namespace finish_scene;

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
    CHECK(ctx, one.ccd_bodies > 0 && one.ccd_bodies == many.ccd_bodies);
    CHECK(ctx, one.sleeping_peak > 0 && one.sleeping_peak == many.sleeping_peak);
    CHECK(ctx, one.wakes > 0 && one.wakes == many.wakes);
    CHECK(ctx, one.islands_at_end > TOWER_COUNT && one.islands_at_end == many.islands_at_end);
}

}  // namespace

void test_finish_workers_two_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 2); }

void test_finish_workers_three_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 3); }

void test_finish_workers_seven_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 7); }

void test_finish_workers_sixty_four_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 64); }

void test_finish_workers_the_scene_uses_a_later_worker_for_the_finish_and_the_ccd(TestCtx &ctx) {
    dispatch::init();
    Scene scene = make_scene(inline_tasks(4));
    World &world = *scene.world_scene.world;
    bool finished_on_a_later_worker = false;
    bool swept_on_a_later_worker = false;
    for (uint32_t step = 0; step < 30; step++) {
        act(scene, step);
        step_world(world);
        for (uint32_t w = 1; w < world.workers.length; w++) {
            finished_on_a_later_worker = finished_on_a_later_worker || world.workers[w].finish.ccd_moves.capacity != 0;
            swept_on_a_later_worker = swept_on_a_later_worker || world.workers[w].ccd_filter.enabled_object_layers.capacity != 0;
        }
    }
    CHECK(ctx, finished_on_a_later_worker);
    CHECK(ctx, swept_on_a_later_worker);
    release_world_scene(scene.world_scene);
}
