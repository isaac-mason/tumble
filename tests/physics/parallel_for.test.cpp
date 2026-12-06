#include "physics/world_test_scene.h"
#include "test.h"
#include "tumble/physics/parallel_for.h"

namespace {

constexpr uint32_t MAX_RECORDS = 128;

struct Record {
    uint32_t begin;
    uint32_t end;
    uint32_t worker_index;
};

struct Recorder {
    Record records[MAX_RECORDS];
    uint32_t count;
    uint32_t enqueued;
    uint32_t finished;
    uint32_t ran_in_enqueue;
    bool null_handles;
};

void record_range(uint32_t begin, uint32_t end, uint32_t worker_index, void *context) {
    Recorder &recorder = *static_cast<Recorder *>(context);
    recorder.records[worker_index] = {begin, end, worker_index};
    recorder.count++;
}

struct Deferred {
    Task task;
    void *task_context;
    bool finished;
};

struct DeferredSystem {
    Recorder *recorder;
    Deferred tasks[MAX_RECORDS];
};

void *enqueue_deferred(Task task, void *task_context, void *user_context) {
    DeferredSystem &system = *static_cast<DeferredSystem *>(user_context);
    Recorder &recorder = *system.recorder;
    const uint32_t index = recorder.enqueued++;
    if (recorder.null_handles) {
        recorder.ran_in_enqueue++;
        task(task_context);
        return nullptr;
    }
    system.tasks[index] = {task, task_context, false};
    return &system.tasks[index];
}

void finish_deferred(void *task_handle, void *user_context) {
    DeferredSystem &system = *static_cast<DeferredSystem *>(user_context);
    Deferred &deferred = *static_cast<Deferred *>(task_handle);
    system.recorder->finished++;
    deferred.finished = true;
    deferred.task(deferred.task_context);
}

World *make_world(uint32_t worker_count, DeferredSystem *system, bool with_callbacks) {
    uint32_t moving;
    uint32_t not_moving;
    WorldSettings settings = make_world_test_settings(moving, not_moving);
    settings.tasks.worker_count = worker_count;
    if (with_callbacks) {
        settings.tasks.enqueue_task = enqueue_deferred;
        settings.tasks.finish_task = finish_deferred;
        settings.tasks.user_task_context = system;
    }
    return world::create(settings);
}

bool covers_in_order(const Recorder &recorder, uint32_t ranges, uint32_t count) {
    uint32_t expected_begin = 0;
    for (uint32_t r = 0; r < ranges; r++) {
        const Record &record = recorder.records[r];
        if (record.worker_index != r || record.begin != expected_begin || record.end < record.begin) return false;
        expected_begin = record.end;
    }
    return expected_begin == count;
}

}  // namespace

void test_parallel_for_one_worker_runs_one_range_on_worker_zero(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(1, &system, true);
    parallel_for(*world, record_range, 1000, 1, &recorder);
    CHECK(ctx, recorder.count == 1);
    CHECK(ctx, recorder.records[0].begin == 0 && recorder.records[0].end == 1000 && recorder.records[0].worker_index == 0);
    CHECK(ctx, recorder.enqueued == 0);
    world::destroy(world);
}

void test_parallel_for_without_callbacks_runs_one_range_on_worker_zero(TestCtx &ctx) {
    Recorder recorder = {};
    World *world = make_world(4, nullptr, false);
    parallel_for(*world, record_range, 1000, 1, &recorder);
    CHECK(ctx, recorder.count == 1);
    CHECK(ctx, recorder.records[0].begin == 0 && recorder.records[0].end == 1000 && recorder.records[0].worker_index == 0);
    world::destroy(world);
}

void test_parallel_for_with_one_callback_runs_one_range(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(4, &system, true);
    world->settings.tasks.finish_task = nullptr;
    parallel_for(*world, record_range, 1000, 1, &recorder);
    CHECK(ctx, recorder.count == 1 && recorder.enqueued == 0);
    world::destroy(world);
}

void test_parallel_for_fewer_items_than_min_range_run_inline(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(4, &system, true);
    parallel_for(*world, record_range, 99, 100, &recorder);
    CHECK(ctx, recorder.count == 1 && recorder.enqueued == 0);
    CHECK(ctx, recorder.records[0].begin == 0 && recorder.records[0].end == 99);
    recorder = {};
    parallel_for(*world, record_range, 199, 100, &recorder);
    CHECK(ctx, recorder.count == 1 && recorder.enqueued == 0);
    world::destroy(world);
}

void test_parallel_for_no_items_runs_the_callback_once_on_an_empty_range(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(4, &system, true);
    parallel_for(*world, record_range, 0, 8, &recorder);
    CHECK(ctx, recorder.count == 1 && recorder.records[0].begin == 0 && recorder.records[0].end == 0);
    world::destroy(world);
}

void test_parallel_for_ranges_are_contiguous_and_run_with_their_own_index(TestCtx &ctx) {
    for (uint32_t workers = 2; workers <= 8; workers++) {
        const uint32_t counts[5] = {workers * 10, workers * 10 + 1, workers * 10 + workers - 1, 1000u, 4097u};
        for (uint32_t count : counts) {
            Recorder recorder = {};
            DeferredSystem system = {&recorder, {}};
            World *world = make_world(workers, &system, true);
            parallel_for(*world, record_range, count, 10, &recorder);
            const uint32_t ranges = count / 10 < workers ? count / 10 : workers;
            CHECK(ctx, recorder.count == ranges);
            CHECK(ctx, recorder.enqueued == ranges - 1 && recorder.finished == ranges - 1);
            CHECK(ctx, covers_in_order(recorder, ranges, count));
            for (uint32_t r = 0; r < ranges; r++) CHECK(ctx, recorder.records[r].end - recorder.records[r].begin >= 10);
            world::destroy(world);
        }
    }
}

void test_parallel_for_range_count_is_capped_by_the_items_per_range(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(8, &system, true);
    parallel_for(*world, record_range, 350, 100, &recorder);
    CHECK(ctx, recorder.count == 3 && covers_in_order(recorder, 3, 350));
    world::destroy(world);
}

void test_parallel_for_a_task_that_ran_in_enqueue_is_not_finished(TestCtx &ctx) {
    Recorder recorder = {};
    recorder.null_handles = true;
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(4, &system, true);
    parallel_for(*world, record_range, 400, 10, &recorder);
    CHECK(ctx, recorder.count == 4 && recorder.enqueued == 3 && recorder.ran_in_enqueue == 3 && recorder.finished == 0);
    CHECK(ctx, covers_in_order(recorder, 4, 400));
    world::destroy(world);
}

void test_parallel_for_zero_items_per_range_takes_one(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(4, &system, true);
    parallel_for(*world, record_range, 40, 0, &recorder);
    CHECK(ctx, recorder.count == 4 && covers_in_order(recorder, 4, 40));
    world::destroy(world);
}

void test_parallel_for_the_worker_count_is_the_worlds_and_clamped(TestCtx &ctx) {
    uint32_t moving;
    uint32_t not_moving;
    WorldSettings settings = make_world_test_settings(moving, not_moving);
    settings.tasks.worker_count = 0;
    World *world = world::create(settings);
    CHECK(ctx, world->workers.length == 1 && world->settings.tasks.worker_count == 1);
    world::destroy(world);

    settings.tasks.worker_count = MAX_WORKER_COUNT + 40;
    world = world::create(settings);
    CHECK(ctx, world->workers.length == MAX_WORKER_COUNT && world->settings.tasks.worker_count == MAX_WORKER_COUNT);
    world::set_worker_count(*world, 3);
    CHECK(ctx, world->workers.length == 3 && world->settings.tasks.worker_count == 3);
    world::destroy(world);

    settings.tasks.worker_count = 5;
    world = world::create(settings);
    CHECK(ctx, world->workers.length == 5);
    world::destroy(world);
}

void test_parallel_for_blocks_first_available_worker_claims_remaining_blocks(TestCtx &ctx) {
    const bool inline_task_modes[] = {false, true};
    for (bool inline_tasks : inline_task_modes) {
        Recorder recorder = {};
        recorder.null_handles = inline_tasks;
        DeferredSystem system = {&recorder, {}};
        World *world = make_world(3, &system, true);
        uint32_t owners[11] = {};
        parallel_for_blocks(*world, [](uint32_t begin, uint32_t end, uint32_t worker, void *context) {
            auto *owners = static_cast<uint32_t *>(context);
            for (uint32_t i = begin; i < end; i++) owners[i] += 1 + worker;
        }, 11, owners);
        for (uint32_t i = 0; i < 11; i++) {
            const uint32_t expected = inline_tasks ? 1 : 0;
            CHECK(ctx, owners[i] == expected + 1);
        }
        world::destroy(world);
    }
}

void test_parallel_for_blocks_without_tasks_runs_one_range(TestCtx &ctx) {
    Recorder recorder = {};
    World *world = make_world(4, nullptr, false);
    parallel_for_blocks(*world, record_range, 37, &recorder);
    CHECK(ctx, recorder.count == 1 && recorder.records[0].begin == 0 && recorder.records[0].end == 37);
    world::destroy(world);
}

void test_parallel_for_outputs_orders_blocks_and_uses_one_serial_output_without_tasks(TestCtx &ctx) {
    const bool modes[] = {false, true};
    for (bool tasks : modes) {
        Recorder recorder = {};
        recorder.null_handles = true;
        DeferredSystem system = {&recorder, {}};
        World *world = make_world(3, &system, tasks);
        BlockOutputs<Record> buffers;
        auto outputs = parallel_for_outputs(buffers, *world, 101, 4, [](Record &out, uint32_t begin, uint32_t end, uint32_t worker) {
            out = {begin, end, worker};
        });
        CHECK(ctx, outputs.length == (tasks ? 12u : 1u));
        CHECK(ctx, tasks || (buffers.blocks.capacity == 0 && outputs.data == &buffers.serial));
        uint32_t next = 0;
        for (uint32_t i = 0; i < outputs.length; i++) {
            CHECK(ctx, outputs[i].begin == next && outputs[i].end > next);
            CHECK(ctx, outputs[i].worker_index == (tasks ? 1u : 0u));
            next = outputs[i].end;
        }
        CHECK(ctx, next == 101);
        world::destroy(world);
    }
}
