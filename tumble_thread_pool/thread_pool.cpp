#include "tumble_thread_pool/thread_pool.h"

#include <atomic>
#include <semaphore>
#include <thread>

TUMBLE_NAMESPACE_BEGIN

namespace {

constexpr uint32_t SLOT_COUNT = 256;

enum SlotState : uint32_t { FREE, WRITING, PENDING, CLAIMED, COMPLETE };

}  // namespace

struct ThreadPool {
    struct alignas(64) Slot {
        std::atomic<uint32_t> state{FREE};
        Task task = nullptr;
        void *task_context = nullptr;
    };

    Slot slots[SLOT_COUNT];
    std::atomic<uint32_t> cursor{0};
    std::atomic<uint32_t> pending{0};
    std::atomic<bool> stopping{false};
    std::counting_semaphore<> wake{0};
    std::thread threads[MAX_WORKER_COUNT - 1];
    uint32_t thread_count = 0;
};

namespace {

bool run_one(ThreadPool &pool) {
    if (pool.pending.load(std::memory_order_relaxed) == 0) return false;
    for (uint32_t i = 0; i < SLOT_COUNT; i++) {
        ThreadPool::Slot &slot = pool.slots[i];
        uint32_t expected = PENDING;
        if (slot.state.load(std::memory_order_relaxed) != PENDING) continue;
        if (!slot.state.compare_exchange_strong(expected, CLAIMED, std::memory_order_acquire, std::memory_order_relaxed)) continue;
        pool.pending.fetch_sub(1, std::memory_order_relaxed);
        slot.task(slot.task_context);
        slot.state.store(COMPLETE, std::memory_order_release);
        return true;
    }
    return false;
}

void worker_main(ThreadPool *pool) {
    for (;;) {
        pool->wake.acquire();
        if (pool->stopping.load(std::memory_order_acquire)) return;
        while (run_one(*pool)) {}
    }
}

}  // namespace

namespace thread_pool {

ThreadPool *create(uint32_t worker_count) {
    if (worker_count < 1) worker_count = 1;
    if (worker_count > MAX_WORKER_COUNT) worker_count = MAX_WORKER_COUNT;
    ThreadPool *pool = new ThreadPool();
    pool->thread_count = worker_count - 1;
    for (uint32_t i = 0; i < pool->thread_count; i++) pool->threads[i] = std::thread(worker_main, pool);
    return pool;
}

void destroy(ThreadPool *pool) {
    pool->stopping.store(true, std::memory_order_release);
    pool->wake.release(pool->thread_count);
    for (uint32_t i = 0; i < pool->thread_count; i++) pool->threads[i].join();
    delete pool;
}

void use(WorldSettings::Tasks &tasks, ThreadPool &pool) {
    tasks.worker_count = pool.thread_count + 1;
    tasks.enqueue_task = enqueue_task;
    tasks.finish_task = finish_task;
    tasks.user_task_context = &pool;
}

void *enqueue_task(Task task, void *task_context, void *user_context) {
    ThreadPool &pool = *static_cast<ThreadPool *>(user_context);
    const uint32_t first = pool.cursor.fetch_add(1, std::memory_order_relaxed);
    for (uint32_t i = 0; i < SLOT_COUNT; i++) {
        ThreadPool::Slot &slot = pool.slots[(first + i) % SLOT_COUNT];
        uint32_t expected = FREE;
        if (slot.state.load(std::memory_order_relaxed) != FREE) continue;
        if (!slot.state.compare_exchange_strong(expected, WRITING, std::memory_order_acquire, std::memory_order_relaxed)) continue;
        slot.task = task;
        slot.task_context = task_context;
        pool.pending.fetch_add(1);
        slot.state.store(PENDING, std::memory_order_release);
        if (pool.thread_count != 0) pool.wake.release();
        return &slot;
    }
    task(task_context);
    return nullptr;
}

void finish_task(void *task_handle, void *user_context) {
    ThreadPool &pool = *static_cast<ThreadPool *>(user_context);
    ThreadPool::Slot &slot = *static_cast<ThreadPool::Slot *>(task_handle);
    while (slot.state.load(std::memory_order_acquire) != COMPLETE) {
        if (!run_one(pool)) std::this_thread::yield();
    }
    slot.state.store(FREE, std::memory_order_release);
}

}  // namespace thread_pool

TUMBLE_NAMESPACE_END
