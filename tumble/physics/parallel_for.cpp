#include "tumble/physics/parallel_for.h"

TUMBLE_NAMESPACE_BEGIN

namespace {

struct BlockQueue {
    ParallelForCallback callback;
    void *context;
    uint32_t count;
    uint64_t next;
};

struct BlockTask {
    BlockQueue *queue;
    uint32_t worker;
};

void claim_blocks(void *context) {
    const BlockTask &task = *static_cast<const BlockTask *>(context);
    BlockQueue &queue = *task.queue;
    for (;;) {
        const uint64_t block = __atomic_fetch_add(&queue.next, 1, __ATOMIC_RELAXED);
        if (block >= queue.count) return;
        queue.callback((uint32_t)block, (uint32_t)block + 1, task.worker, queue.context);
    }
}

}

void parallel_for_blocks(World &world, ParallelForCallback callback, uint32_t block_count, void *context) {
    const uint32_t workers = parallel_for_detail::worker_count(world);
    const uint32_t task_count = block_count < workers ? block_count : workers;
    if (task_count <= 1) {
        callback(0, block_count, 0, context);
        return;
    }

    const WorldSettings::Tasks &tasks = world.settings.tasks;
    BlockQueue queue = {callback, context, block_count, 0};
    BlockTask entries[MAX_WORKER_COUNT];
    void *handles[MAX_WORKER_COUNT];
    for (uint32_t i = 1; i < task_count; i++) {
        entries[i] = {&queue, i};
        handles[i] = tasks.enqueue_task(claim_blocks, &entries[i], tasks.user_task_context);
    }
    entries[0] = {&queue, 0};
    claim_blocks(&entries[0]);
    for (uint32_t i = 1; i < task_count; i++) {
        if (handles[i] != nullptr) tasks.finish_task(handles[i], tasks.user_task_context);
    }
}

void parallel_for(World &world, ParallelForCallback callback, uint32_t count, uint32_t min_range, void *context) {
    const auto blocks = parallel_for_detail::layout(world, count, min_range);
    parallel_for_detail::run(world, blocks, count, [&](uint32_t, uint32_t begin, uint32_t end, uint32_t worker) {
        callback(begin, end, worker, context);
    });
}

TUMBLE_NAMESPACE_END
