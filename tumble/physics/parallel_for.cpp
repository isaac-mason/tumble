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

namespace {

struct BlockQueue {
    ParallelForCallback callback;
    void *context;
    uint32_t count;
    uint64_t next;
};

void claim_blocks(uint32_t begin, uint32_t end, uint32_t worker, void *context) {
    BlockQueue &queue = *static_cast<BlockQueue *>(context);
    queue.callback(begin, end, worker, queue.context);
    for (uint64_t block = __atomic_fetch_add(&queue.next, 1, __ATOMIC_RELAXED); block < queue.count;
         block = __atomic_fetch_add(&queue.next, 1, __ATOMIC_RELAXED)) {
        queue.callback((uint32_t)block, (uint32_t)block + 1, worker, queue.context);
    }
}

}

void parallel_for_blocks(World &world, ParallelForCallback callback, uint32_t block_count, void *context) {
    const uint32_t workers = block_count < world.workers.length ? block_count : world.workers.length;
    if (workers <= 1 || !world.settings.tasks.enqueue_task || !world.settings.tasks.finish_task) {
        callback(0, block_count, 0, context);
        return;
    }
    BlockQueue queue = {callback, context, block_count, workers};
    parallel_for(world, claim_blocks, workers, 1, &queue);
}

TUMBLE_NAMESPACE_END
