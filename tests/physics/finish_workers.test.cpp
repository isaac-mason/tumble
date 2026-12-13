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
    CHECK(ctx, one.split_candidates > 0 && many.split_candidates == one.split_candidates);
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

void test_finish_workers_the_scene_uses_finish_blocks_and_runs_ccd_on_a_later_worker(TestCtx &ctx) {
    dispatch::init();
    Scene scene = make_scene(inline_tasks(4));
    World &world = *scene.world_scene.world;
    bool used_finish_blocks = false;
    bool swept_on_a_later_worker = false;
    for (uint32_t step = 0; step < 30; step++) {
        act(scene, step);
        step_world(world);
        used_finish_blocks = used_finish_blocks || world.finish_outputs.blocks.length > 1;
        for (uint32_t w = 1; w < world.workers.length; w++) {
            swept_on_a_later_worker = swept_on_a_later_worker || world.workers[w].ccd_filter.enabled_object_layers.capacity != 0;
        }
    }
    CHECK(ctx, used_finish_blocks);
    CHECK(ctx, swept_on_a_later_worker);
    release_world_scene(scene.world_scene);
}

void test_finish_workers_ccd_listener_hears_hits_in_impact_order(TestCtx &ctx) {
    struct Listener : ContactListener {
        collections::Array<uint32_t> bullets;
    };
    const uint32_t worker_counts[] = {1u, 3u, 7u};
    for (uint32_t workers : worker_counts) {
        dispatch::init();
        Scene scene = {};
        WorldScene &w = scene.world_scene;
        WorldSettings settings = make_world_test_settings(w.moving, w.not_moving);
        settings.tasks = inline_tasks(workers);
        w.world = world::create(settings);
        Listener listener = {};
        listener.on_contact_added = [](ContactListener &self, const ContactEvent &event, ContactSettings &) {
            static_cast<Listener &>(self).bullets.push(event.body_index_b);
        };
        world::set_contact_listener(*w.world, &listener);
        add_body(w, box::create({.half_extents = vec3f::make(50.0f, 4.0f, 0.1f)}), MotionType::STATIC, {0.0f, 0.0f, 2.0f});
        for (uint32_t i = 0; i < 37; i++) fire(scene, {(float)i, 0.0f, 0.0f}, {0.0f, 0.0f, i % 3 == 0 ? -240.0f : 240.0f});
        step_world(*w.world);
        const auto &bodies = w.world->ccd.ccd_bodies;
        CHECK(ctx, bodies.length == 37 && listener.bullets.length == 24);
        uint32_t hit = 0;
        for (uint32_t i = 0; i < bodies.length; i++) {
            const CCD::Body &cast = bodies[i];
            const RigidBody &body = *w.world->bodies.pool[cast.body_index];
            const BodySim &sim = bodies::sim(w.world->bodies, body);
            CHECK(ctx, sim.ccd_body_index == (int32_t)i);
            const CCD::Trajectory &path = w.world->ccd.trajectories[body.local_index];
            CHECK_NEAR(ctx, vec3f::z(sim.position), vec3f::z(path.displacement) * path.stop, 1.0e-6f);
            CHECK_NEAR(ctx, vec3f::z(aabox::center(sim.aabb)), vec3f::z(sim.position), 1.0e-6f);
            const AABox fat = broadphase::read_fat_bounds(w.world->broadphase, body);
            CHECK(ctx, aabox::contains(fat, sim.aabb));
            CHECK(ctx, path.expanded_bounds);
            CHECK(ctx, aabox::contains(aabox::expand_by_margin(sim.aabb, 0.05f), fat));
            CHECK(ctx, !aabox::contains_point(fat, vec3f::make((float)i, 0.0f, 0.0f)));
            if (cast.hit_body_index == ~0u) continue;
            hit++;
        }
        CHECK(ctx, hit == listener.bullets.length);
        float previous = -1.0f;
        int32_t ordinal = -1;
        for (uint32_t i = 0; i < listener.bullets.length; i++) {
            const RigidBody &body = *w.world->bodies.pool[listener.bullets[i]];
            const int32_t index = bodies::sim(w.world->bodies, body).ccd_body_index;
            const CCD::Body &cast = bodies[(uint32_t)index];
            CHECK(ctx, cast.hit_body_index != ~0u);
            CHECK(ctx, cast.fraction > previous || (cast.fraction == previous && index > ordinal));
            previous = cast.fraction;
            ordinal = index;
        }
        release_world_scene(w);
    }
}

void test_finish_workers_rebuild_joins_with_no_awake_bodies(TestCtx &ctx) {
    struct Pending {
        Task task;
        void *context;
        uint32_t joins;
    } pending = {};
    dispatch::init();
    WorldScene scene = {};
    WorldSettings settings = make_world_test_settings(scene.moving, scene.not_moving);
    settings.tasks.worker_count = 3;
    settings.tasks.user_task_context = &pending;
    settings.tasks.enqueue_task = [](Task task, void *context, void *user) -> void * {
        Pending &p = *static_cast<Pending *>(user);
        p.task = task;
        p.context = context;
        return user;
    };
    settings.tasks.finish_task = [](void *handle, void *) {
        Pending &p = *static_cast<Pending *>(handle);
        p.task(p.context);
        p.joins++;
    };
    scene.world = world::create(settings);
    Shape *shape = sphere::create({.radius = 0.5f});
    add_body(scene, shape, MotionType::STATIC, {0, 0, 0});
    add_body(scene, shape, MotionType::STATIC, {5, 0, 0});
    step_world(*scene.world);
    CHECK(ctx, pending.joins == 1);
    step_world(*scene.world);
    CHECK(ctx, pending.joins == 1);
    release_world_scene(scene);
}
