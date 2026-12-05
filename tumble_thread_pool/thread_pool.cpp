#include "tumble_thread_pool/thread_pool.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <new>
#include <thread>

#if defined(_MSC_VER)
#include <intrin.h>
#endif

TUMBLE_NAMESPACE_BEGIN

namespace {

constexpr uint32_t SLOT_COUNT = 128;
constexpr int64_t SPIN_NANOSECONDS = 100000;
constexpr uint32_t SPINS_BEFORE_YIELD = 1024;

enum SlotState : uint32_t { FREE, WRITING, PENDING, CLAIMED, COMPLETE };

inline void relax() {
#if defined(_MSC_VER)
    _mm_pause();
#elif defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#elif defined(__aarch64__)
    asm volatile("yield");
#endif
}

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
    std::atomic<uint32_t> sleepers{0};
    std::atomic<bool> stopping{false};
    std::mutex mutex;
    std::condition_variable wake;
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

bool spin_for_work(const ThreadPool &pool) {
    const auto start = std::chrono::steady_clock::now();
    for (uint32_t i = 0;; i++) {
        if (pool.pending.load(std::memory_order_acquire) != 0) return true;
        if (pool.stopping.load(std::memory_order_relaxed)) return true;
        if ((i & 31u) == 31u && std::chrono::steady_clock::now() - start > std::chrono::nanoseconds(SPIN_NANOSECONDS)) return false;
        relax();
    }
}

void worker_main(ThreadPool *pool) {
    while (!pool->stopping.load(std::memory_order_acquire)) {
        if (run_one(*pool)) continue;
        if (spin_for_work(*pool)) continue;
        std::unique_lock<std::mutex> lock(pool->mutex);
        pool->sleepers.fetch_add(1);
        pool->wake.wait(lock, [pool] { return pool->stopping.load() || pool->pending.load() != 0; });
        pool->sleepers.fetch_sub(1);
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
    {
        std::lock_guard<std::mutex> lock(pool->mutex);
        pool->stopping.store(true);
    }
    pool->wake.notify_all();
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
        if (pool.sleepers.load() != 0) {
            std::lock_guard<std::mutex> lock(pool.mutex);
            pool.wake.notify_one();
        }
        return &slot;
    }
    task(task_context);
    return nullptr;
}

void finish_task(void *task_handle, void *user_context) {
    ThreadPool &pool = *static_cast<ThreadPool *>(user_context);
    ThreadPool::Slot &slot = *static_cast<ThreadPool::Slot *>(task_handle);
    for (uint32_t spins = 0; slot.state.load(std::memory_order_acquire) != COMPLETE;) {
        if (run_one(pool)) continue;
        relax();
        if (++spins >= SPINS_BEFORE_YIELD) {
            std::this_thread::yield();
            spins = 0;
        }
    }
    slot.state.store(FREE, std::memory_order_release);
}

}  // namespace thread_pool

TUMBLE_NAMESPACE_END
