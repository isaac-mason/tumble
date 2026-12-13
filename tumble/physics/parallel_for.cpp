#include "tumble/physics/parallel_for.h"

TUMBLE_NAMESPACE_BEGIN

namespace {

struct BlockQueue {
    ParallelForCallback callback;
    void *context;
    uint32_t count;
    uint64_t next;
};

void claim_blocks(BlockQueue &queue, uint32_t worker) {
    for (;;) {
        const uint64_t block = __atomic_fetch_add(&queue.next, 1, __ATOMIC_RELAXED);
        if (block >= queue.count) return;
        queue.callback((uint32_t)block, (uint32_t)block + 1, worker, queue.context);
    }
}

}

void parallel_for_blocks(World &world, ParallelForCallback callback, uint32_t block_count, void *context) {
    const uint32_t workers = task_dispatch::worker_count(world);
    const uint32_t task_count = block_count < workers ? block_count : workers;
    if (task_count <= 1) {
        callback(0, block_count, 0, context);
        return;
    }

    BlockQueue queue = {callback, context, block_count, 0};
    task_dispatch::run_workers(world, task_count, [&](uint32_t worker) { claim_blocks(queue, worker); });
}

TUMBLE_NAMESPACE_END
