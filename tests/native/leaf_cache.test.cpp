#include "physics/leaf_cache_scene.h"
#include "tumble_thread_pool/thread_pool.h"

using namespace leaf_cache_scene;

void test_leaf_cache_replacement_matches_a_cold_pair_on_pools(TestCtx &ctx) {
    dispatch::init();
    const uint32_t cold = run(ctx, {}, Start::COLD);
    const uint32_t counts[] = {2, 7};
    for (uint32_t count : counts) {
        ThreadPool *pool = thread_pool::create(count);
        WorldSettings::Tasks tasks;
        thread_pool::use(tasks, *pool);
        CHECK(ctx, run(ctx, tasks, Start::SWAP) == cold);
        CHECK(ctx, run(ctx, tasks, Start::RECYCLE) == cold);
        thread_pool::destroy(pool);
    }
}
