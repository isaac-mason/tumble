#include "physics/solver_scene.h"
#include "test.h"

using namespace solver_scene;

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

uint32_t differing_steps(const Trace &a, const Trace &b) {
    uint32_t differing = 0;
    for (uint32_t i = 0; i < STEP_COUNT; i++) differing += a.step_hashes[i] != b.step_hashes[i];
    return differing;
}

void check_same_as_one_worker(TestCtx &ctx, uint32_t worker_count) {
    dispatch::init();
    const Trace one = run(inline_tasks(1));
    const Trace many = run(inline_tasks(worker_count));
    CHECK(ctx, one.step_hashes.length == STEP_COUNT && many.step_hashes.length == STEP_COUNT);
    CHECK(ctx, differing_steps(one, many) == 0);
    CHECK(ctx, one.joint_events > 0);
    CHECK(ctx, one.joint_events == many.joint_events);
    CHECK(ctx, one.sleeping_peak > 0);
}

}  // namespace

void test_solver_workers_two_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 2); }

void test_solver_workers_three_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 3); }

void test_solver_workers_seven_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 7); }

void test_solver_workers_sixty_four_workers_run_inline_and_match_one(TestCtx &ctx) { check_same_as_one_worker(ctx, 64); }

void test_solver_workers_two_isolated_bodies_need_no_helpers(TestCtx &ctx) {
    dispatch::init();
    WorldScene scene = {};
    WorldSettings settings = make_world_test_settings(scene.moving, scene.not_moving);
    uint32_t submitted = 0;
    settings.tasks = inline_tasks(7);
    settings.tasks.user_task_context = &submitted;
    settings.tasks.enqueue_task = [](Task task, void *context, void *user) -> void * {
        ++*static_cast<uint32_t *>(user);
        task(context);
        return nullptr;
    };
    scene.world = world::create(settings);
    Shape *ball = sphere::create({.radius = 0.5f});
    add_body(scene, ball, MotionType::DYNAMIC, {});
    add_body(scene, ball, MotionType::DYNAMIC, {5, 0, 0});
    step_world(*scene.world);
    submitted = 0;
    step_world(*scene.world);
    CHECK(ctx, submitted == 0);
    release_world_scene(scene);
}

void test_solver_workers_dense_pile_with_a_free_body_slot(TestCtx &ctx) {
    dispatch::init();
    const uint32_t reference = dense_pile_hash(ctx, inline_tasks(1));
    CHECK(ctx, dense_pile_hash(ctx, inline_tasks(3)) == reference);
}
