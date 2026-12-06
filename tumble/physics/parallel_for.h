#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/world.h"

TUMBLE_NAMESPACE_BEGIN

/** runs items [begin, end) on the worker with the index */
typedef void (*ParallelForCallback)(uint32_t begin, uint32_t end, uint32_t worker_index, void *context);

namespace parallel_for_detail {

void run_ranges(World &world, ParallelForCallback callback, uint32_t count, uint32_t min_range, void *context);

}  // namespace parallel_for_detail

/**
 * runs the callback over items [0, count) in contiguous ranges, range r over the items [count * r / n, count * (r + 1) / n)
 * on worker r, for n ranges of at least min_range items, at most the world's workers. the ranges in worker order are the
 * items in order, so what each worker writes for its own concatenated is what one worker writes, whichever thread ran which.
 * range 0 runs on the calling thread and the call returns when every range has. one range, on worker 0, runs when the world
 * has one worker or no task system or fewer than min_range items are given
 */
inline void parallel_for(World &world, ParallelForCallback callback, uint32_t count, uint32_t min_range, void *context) {
    if (world.workers.length <= 1) {
        callback(0, count, 0, context);
        return;
    }
    parallel_for_detail::run_ranges(world, callback, count, min_range, context);
}

/**
 * runs the callback over blocks [0, block_count), each worker taking the next unclaimed block when it finishes one, so the
 * worker of a block depends on timing: what a block writes must be found by its block index, not its worker. all of them
 * on worker 0 in one call when the world has one worker or no task system
 */
void parallel_for_blocks(World &world, ParallelForCallback callback, uint32_t block_count, void *context);

template <typename Output, typename Run>
inline collections::Span<Output> parallel_for_outputs(BlockOutputs<Output> &outputs, World &world, uint32_t count, uint32_t min_range, Run run) {
    const uint32_t workers = world.workers.length;
    if (workers <= 1 || count <= min_range || !world.settings.tasks.enqueue_task || !world.settings.tasks.finish_task) {
        run(outputs.serial, 0, count, 0);
        return {&outputs.serial, 1};
    }
    const uint32_t target = 4 * workers;
    const uint32_t per_block = 1 + (count - 1) / target;
    const uint32_t size = per_block < min_range ? min_range : per_block;
    const uint32_t blocks = 1 + (count - 1) / size;
    if (outputs.blocks.length < blocks) outputs.blocks.resize(blocks);
    struct Context {
        Output *outputs;
        Run &run;
        uint32_t size;
        uint32_t count;
    } context = {outputs.blocks.data, run, size, count};
    parallel_for_blocks(world, [](uint32_t begin, uint32_t end, uint32_t worker, void *context) {
        auto &work = *static_cast<Context *>(context);
        for (uint32_t block = begin; block < end; block++) {
            const uint32_t first = block * work.size;
            const uint32_t last = work.count - first < work.size ? work.count : first + work.size;
            work.run(work.outputs[block], first, last, worker);
        }
    }, blocks, &context);
    return {outputs.blocks.data, blocks};
}

TUMBLE_NAMESPACE_END
