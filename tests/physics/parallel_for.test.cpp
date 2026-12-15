#include "physics/world_test_scene.h"
#include "test.h"
#include "tumble/physics/parallel_for.h"
#include "tumble/physics/stage_runner.h"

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
    recorder.records[recorder.count++] = {begin, end, worker_index};
}

void record_ranges(Recorder &recorder, World &world, uint32_t count, uint32_t min_range) {
    const auto blocks = parallel_for_detail::layout(world, count, min_range);
    parallel_for_detail::run(world, blocks, count, [&](uint32_t, uint32_t begin, uint32_t end, uint32_t worker) {
        record_range(begin, end, worker, &recorder);
    });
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

bool covers_in_order(const Recorder &recorder, uint32_t ranges, uint32_t count, uint32_t worker = 0) {
    uint32_t expected_begin = 0;
    for (uint32_t r = 0; r < ranges; r++) {
        const Record &record = recorder.records[r];
        if (record.worker_index != worker || record.begin != expected_begin || record.end < record.begin) return false;
        expected_begin = record.end;
    }
    return expected_begin == count;
}

}  // namespace

void test_parallel_for_one_worker_runs_one_range_on_worker_zero(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(1, &system, true);
    record_ranges(recorder, *world, 1000, 1);
    CHECK(ctx, recorder.count == 1);
    CHECK(ctx, recorder.records[0].begin == 0 && recorder.records[0].end == 1000 && recorder.records[0].worker_index == 0);
    CHECK(ctx, recorder.enqueued == 0);
    world::destroy(world);
}

void test_parallel_for_without_callbacks_runs_one_range_on_worker_zero(TestCtx &ctx) {
    Recorder recorder = {};
    World *world = make_world(4, nullptr, false);
    record_ranges(recorder, *world, 1000, 1);
    CHECK(ctx, recorder.count == 1);
    CHECK(ctx, recorder.records[0].begin == 0 && recorder.records[0].end == 1000 && recorder.records[0].worker_index == 0);
    world::destroy(world);
}

void test_parallel_for_with_one_callback_runs_one_range(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(4, &system, true);
    world->settings.tasks.finish_task = nullptr;
    record_ranges(recorder, *world, 1000, 1);
    CHECK(ctx, recorder.count == 1 && recorder.enqueued == 0);
    world::destroy(world);
}

void test_parallel_for_fewer_items_than_min_range_run_inline(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(4, &system, true);
    record_ranges(recorder, *world, 99, 100);
    CHECK(ctx, recorder.count == 1 && recorder.enqueued == 0);
    CHECK(ctx, recorder.records[0].begin == 0 && recorder.records[0].end == 99);
    recorder = {};
    record_ranges(recorder, *world, 100, 100);
    CHECK(ctx, recorder.count == 1 && recorder.enqueued == 0);
    world::destroy(world);
}

void test_parallel_for_no_items_runs_the_callback_once_on_an_empty_range(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(4, &system, true);
    record_ranges(recorder, *world, 0, 8);
    CHECK(ctx, recorder.count == 1 && recorder.records[0].begin == 0 && recorder.records[0].end == 0);
    world::destroy(world);
}

void test_parallel_for_caller_claims_contiguous_blocks_before_deferred_tasks_run(TestCtx &ctx) {
    for (uint32_t workers = 2; workers <= 8; workers++) {
        const uint32_t counts[5] = {workers * 10, workers * 10 + 1, workers * 10 + workers - 1, 1000u, 4097u};
        for (uint32_t count : counts) {
            Recorder recorder = {};
            DeferredSystem system = {&recorder, {}};
            World *world = make_world(workers, &system, true);
            record_ranges(recorder, *world, count, 10);
            const uint32_t limit = 4 * workers;
            const uint32_t size = count <= 10 * limit ? 10 : (count + limit - 1) / limit;
            const uint32_t blocks = (count + size - 1) / size;
            CHECK(ctx, recorder.count == blocks);
            CHECK(ctx, recorder.enqueued == workers - 1 && recorder.finished == workers - 1);
            CHECK(ctx, covers_in_order(recorder, blocks, count));
            for (uint32_t i = 0; i < blocks; i++) CHECK(ctx, recorder.records[i].begin == i * size);
            world::destroy(world);
        }
    }
}

void test_parallel_for_partial_last_block_counts_towards_the_task_limit(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(8, &system, true);
    record_ranges(recorder, *world, 350, 100);
    CHECK(ctx, recorder.count == 4 && covers_in_order(recorder, 4, 350));
    CHECK(ctx, recorder.enqueued == 3 && recorder.finished == 3);
    CHECK(ctx, recorder.records[3].begin == 300);
    world::destroy(world);
}

void test_parallel_for_a_task_that_ran_in_enqueue_is_not_finished(TestCtx &ctx) {
    Recorder recorder = {};
    recorder.null_handles = true;
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(4, &system, true);
    record_ranges(recorder, *world, 400, 10);
    CHECK(ctx, recorder.count == 16 && recorder.enqueued == 3 && recorder.ran_in_enqueue == 3 && recorder.finished == 0);
    CHECK(ctx, covers_in_order(recorder, 16, 400, 1));
    world::destroy(world);
}

void test_parallel_for_zero_items_per_range_takes_one(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(4, &system, true);
    record_ranges(recorder, *world, 40, 0);
    CHECK(ctx, recorder.count == 14 && covers_in_order(recorder, 14, 40));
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

void test_parallel_for_finer_blocks_keep_the_same_worker_limit(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    World *world = make_world(3, &system, true);
    BlockOutputs<Record> buffers;
    auto outputs = parallel_for_outputs<32>(buffers, *world, 960, 4, [](Record &out, uint32_t begin, uint32_t end, uint32_t worker) {
        out = {begin, end, worker};
    });
    CHECK(ctx, outputs.length == 96);
    CHECK(ctx, recorder.enqueued == 2 && recorder.finished == 2);
    for (uint32_t i = 0; i < outputs.length; i++) {
        CHECK(ctx, outputs[i].begin == i * 10 && outputs[i].end == (i + 1) * 10);
    }
    world::destroy(world);
}

void test_stage_runner_caller_completes_all_stages_before_deferred_helpers_start(TestCtx &ctx) {
    Recorder recorder = {};
    DeferredSystem system = {&recorder, {}};
    stage_runner::Block blocks[3] = {};
    stage_runner::Stage stages[] = {{0, blocks, 3}, {1, blocks, 1}};
    stage_runner::Runner runner;
    uint32_t calls[2] = {};
    stage_runner::init(runner, stages,
        [](void *context, uint32_t kind, const stage_runner::Block &) { static_cast<uint32_t *>(context)[kind]++; },
        [](void *, stage_runner::Runner &runner) {
            stage_runner::run(runner, 0);
            stage_runner::run(runner, 1);
            stage_runner::run(runner, 0);
        }, calls, 4);
    World *world = make_world(4, &system, true);
    stage_runner::execute(runner, *world);
    world::destroy(world);
    CHECK(ctx, recorder.enqueued == 3 && recorder.finished == 3);
    CHECK(ctx, runner.orchestrator_worker == 0 && runner.serial == 2);
    CHECK(ctx, calls[0] == 6 && calls[1] == 1);
}
