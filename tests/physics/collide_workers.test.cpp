#include "physics/collide_scene.h"
#include "test.h"

using namespace collide_scene;

namespace {

WorldSettings::Tasks inline_tasks(uint32_t worker_count) {
    WorldSettings::Tasks tasks;
    tasks.worker_count = worker_count;
    if (worker_count > 1) {
        tasks.enqueue_task = run_task_now;
        tasks.finish_task = finish_task_that_ran;
    }
    return tasks;
}

void check_same_as_one_worker(TestCtx &ctx, uint32_t worker_count, bool listening) {
    dispatch::init();
    const Trace one = run(inline_tasks(1), listening);
    const Trace many = run(inline_tasks(worker_count), listening);
    CHECK(ctx, one.step_hashes.length == STEP_COUNT && many.step_hashes.length == STEP_COUNT);
    uint32_t differing = 0;
    for (uint32_t i = 0; i < STEP_COUNT; i++) differing += one.step_hashes[i] != many.step_hashes[i];
    CHECK(ctx, differing == 0);
    CHECK(ctx, one.begins_seen > 0 && one.ends_seen > 0);
    CHECK(ctx, one.begins_seen == many.begins_seen && one.ends_seen == many.ends_seen);
    CHECK(ctx, many.used_a_later_worker);
    CHECK(ctx, many.used_every_worker);
}

}  // namespace

void test_collide_workers_three_ranges_match_one_worker(TestCtx &ctx) { check_same_as_one_worker(ctx, 3, false); }

void test_collide_workers_seven_ranges_match_one_worker(TestCtx &ctx) { check_same_as_one_worker(ctx, 7, false); }

void test_collide_workers_a_listener_that_rejects_and_edits_collides_the_same_on_three_ranges(TestCtx &ctx) {
    check_same_as_one_worker(ctx, 3, true);
}

void test_collide_workers_a_listener_that_rejects_and_edits_collides_the_same_on_seven_ranges(TestCtx &ctx) {
    check_same_as_one_worker(ctx, 7, true);
}

void test_collide_workers_the_listener_changes_what_the_world_does(TestCtx &ctx) {
    dispatch::init();
    const Trace plain = run(inline_tasks(1), false);
    const Trace listened = run(inline_tasks(1), true);
    uint32_t differing = 0;
    for (uint32_t i = 0; i < STEP_COUNT; i++) differing += plain.step_hashes[i] != listened.step_hashes[i];
    CHECK(ctx, differing > 0);
    CHECK(ctx, plain.begins_seen != listened.begins_seen || plain.ends_seen != listened.ends_seen);
}

void test_collide_workers_a_removed_hook_alone_hears_every_removal_on_four_ranges(TestCtx &ctx) {
    dispatch::init();
    static uint32_t removals;
    const auto count_removals = [](ContactListener &, const ContactRemovedEvent &) { removals++; };
    uint32_t totals[2];
    for (uint32_t k = 0; k < 2; k++) {
        const uint32_t workers = k == 0 ? 1 : 4;
        Scene scene = make_scene(inline_tasks(workers));
        World &world = *scene.world_scene.world;
        ContactListener listener = {};
        listener.on_contact_removed = count_removals;
        world::set_contact_listener(world, &listener);
        removals = 0;
        for (uint32_t step = 0; step < STEP_COUNT; step++) {
            act(scene, step);
            step_world(world);
        }
        totals[k] = removals;
        CHECK(ctx, world.workers[workers - 1].narrowphase.pair.points.capacity != 0);
        world::destroy(&world);
    }
    CHECK(ctx, totals[0] > 0 && totals[0] == totals[1]);
}
