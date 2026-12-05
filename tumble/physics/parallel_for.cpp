#include "tumble/physics/parallel_for.h"

TUMBLE_NAMESPACE_BEGIN

namespace parallel_for_detail {

namespace {

struct RangeTask {
    ParallelForCallback callback;
    void *context;
    uint32_t begin;
    uint32_t end;
    uint32_t worker_index;
};

void run_range(void *task_context) {
    const RangeTask &range = *static_cast<const RangeTask *>(task_context);
    range.callback(range.begin, range.end, range.worker_index, range.context);
}

}  // namespace

void run_ranges(World &world, ParallelForCallback callback, uint32_t count, uint32_t min_range, void *context) {
    const WorldSettings::Tasks &tasks = world.settings.tasks;
    const uint32_t items_per_range = min_range > 0 ? min_range : 1;
    uint32_t range_count = count / items_per_range;
    if (range_count > world.workers.length) range_count = world.workers.length;
    if (range_count > MAX_WORKER_COUNT) range_count = MAX_WORKER_COUNT;
    if (range_count <= 1 || tasks.enqueue_task == nullptr || tasks.finish_task == nullptr) {
        callback(0, count, 0, context);
        return;
    }

    RangeTask ranges[MAX_WORKER_COUNT];
    void *handles[MAX_WORKER_COUNT];
    for (uint32_t r = 1; r < range_count; r++) {
        ranges[r] = {callback, context, (uint32_t)((uint64_t)count * r / range_count), (uint32_t)((uint64_t)count * (r + 1) / range_count), r};
        handles[r] = tasks.enqueue_task(run_range, &ranges[r], tasks.user_task_context);
    }
    callback(0, (uint32_t)((uint64_t)count / range_count), 0, context);
    for (uint32_t r = 1; r < range_count; r++) {
        if (handles[r] != nullptr) tasks.finish_task(handles[r], tasks.user_task_context);
    }
}

}  // namespace parallel_for_detail

TUMBLE_NAMESPACE_END
