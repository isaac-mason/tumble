#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/task_dispatch.h"

TUMBLE_NAMESPACE_BEGIN

/** runs items [begin, end) on the worker with the index */
typedef void (*ParallelForCallback)(uint32_t begin, uint32_t end, uint32_t worker_index, void *context);

/**
 * runs the callback over blocks [0, block_count), each worker taking the next unclaimed block when it finishes one, so the
 * worker of a block depends on timing: what a block writes must be found by its block index, not its worker. all of them
 * on worker 0 in one call when the world has one worker or no task system
 */
void parallel_for_blocks(World &world, ParallelForCallback callback, uint32_t block_count, void *context);

namespace parallel_for_detail {

constexpr uint32_t BLOCKS_PER_WORKER = 4;

inline uint32_t max_blocks(uint32_t workers, uint32_t blocks_per_worker = BLOCKS_PER_WORKER) {
    return workers > 1 ? blocks_per_worker * workers : 1;
}

inline uint32_t block_size(uint32_t count, uint32_t min_range, uint32_t limit) {
    const uint32_t size = count == 0 ? 1 : 1 + (count - 1) / limit;
    return size < min_range ? min_range : size;
}

struct BlockLayout {
    uint32_t size;
    uint32_t count;
};

inline BlockLayout layout(const World &world, uint32_t count, uint32_t min_range, uint32_t blocks_per_worker = BLOCKS_PER_WORKER) {
    const uint32_t size = block_size(count, min_range, max_blocks(task_dispatch::worker_count(world), blocks_per_worker));
    return {size, count == 0 ? 0 : 1 + (count - 1) / size};
}

template <typename Run>
inline void run(World &world, BlockLayout blocks, uint32_t count, Run run) {
    if (blocks.count <= 1) {
        run(0, 0, count, 0);
        return;
    }
    struct Context {
        Run &run;
        uint32_t size;
        uint32_t count;
    } context = {run, blocks.size, count};
    parallel_for_blocks(world, [](uint32_t begin, uint32_t end, uint32_t worker, void *context) {
        auto &work = *static_cast<Context *>(context);
        for (uint32_t block = begin; block < end; block++) {
            const uint32_t first = block * work.size;
            const uint32_t last = work.count - first < work.size ? work.count : first + work.size;
            work.run(block, first, last, worker);
        }
    }, blocks.count, &context);
}

}

template <uint32_t BLOCKS_PER_WORKER = parallel_for_detail::BLOCKS_PER_WORKER, typename Output, typename Run>
inline collections::Span<Output> parallel_for_outputs(BlockOutputs<Output> &outputs, World &world, uint32_t count, uint32_t min_range, Run run) {
    static_assert(BLOCKS_PER_WORKER > 0 && BLOCKS_PER_WORKER <= UINT32_MAX / MAX_WORKER_COUNT);
    const auto blocks = parallel_for_detail::layout(world, count, min_range, BLOCKS_PER_WORKER);
    if (blocks.count <= 1) {
        run(outputs.serial, 0, count, 0);
        return {&outputs.serial, 1};
    }
    if (outputs.blocks.length < blocks.count) outputs.blocks.resize(blocks.count);
    parallel_for_detail::run(world, blocks, count, [&](uint32_t block, uint32_t begin, uint32_t end, uint32_t worker) {
        run(outputs.blocks[block], begin, end, worker);
    });
    return {outputs.blocks.data, blocks.count};
}

TUMBLE_NAMESPACE_END
