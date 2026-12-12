#include "tumble/physics/stage_runner.h"

#if defined(_WIN32)
#include <windows.h>
#elif defined(__APPLE__) || defined(__unix__)
#include <sched.h>
#endif

TUMBLE_NAMESPACE_BEGIN

namespace stage_runner {

namespace {

constexpr uint64_t EXIT = ~0ull;
constexpr uint32_t POLLS_BEFORE_YIELD = 30000;
constexpr uint32_t POLLS_AFTER_YIELD = 10000;

inline void pause() {
#if defined(__aarch64__)
    __asm__ __volatile__("yield");
#elif defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#endif
}

inline void yield_thread() {
#if defined(_WIN32)
    SwitchToThread();
#elif defined(__APPLE__) || defined(__unix__)
    sched_yield();
#else
    pause();
#endif
}

inline uint32_t start_index(uint32_t worker, uint32_t count, uint32_t workers) {
    if (count <= workers) return worker % count;
    const uint32_t per_worker = count / workers;
    const uint32_t remainder = count - per_worker * workers;
    return per_worker * worker + (remainder < worker ? remainder : worker);
}

uint32_t take_blocks(const Runner &runner, const Stage &stage, uint32_t serial, uint32_t worker) {
    const uint32_t count = stage.count;
    Block *blocks = stage.blocks;
    uint32_t index = start_index(worker, count, runner.worker_count);
    uint32_t taken = 0;
    for (uint32_t i = 0; i < count; i++) {
        Block &block = blocks[index];
        uint32_t claim = __atomic_load_n(&block.claim, __ATOMIC_RELAXED);
        if (claim < serial && __atomic_compare_exchange_n(&block.claim, &claim, serial, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
            runner.execute(runner.context, stage.kind, block);
            taken++;
        }
        index = index + 1 == count ? 0 : index + 1;
    }
    return taken;
}

void help(Runner &runner, uint32_t worker) {
    uint64_t last = 0;
    for (;;) {
        uint64_t published;
        uint32_t polls = POLLS_BEFORE_YIELD;
        while ((published = __atomic_load_n(&runner.published, __ATOMIC_ACQUIRE)) == last) {
            if (--polls == 0) {
                yield_thread();
                polls = POLLS_AFTER_YIELD;
            }
        }
        if (published == EXIT) return;
        const uint32_t taken = take_blocks(runner, runner.stages[(uint32_t)published], (uint32_t)(published >> 32), worker);
        if (taken != 0) __atomic_fetch_add(&runner.completed, taken, __ATOMIC_RELEASE);
        last = published;
    }
}

struct Entry {
    Runner *runner;
    uint32_t worker;
};

void enter(Runner &runner, uint32_t worker) {
    uint32_t unclaimed = 0;
    if (__atomic_compare_exchange_n(&runner.orchestrator, &unclaimed, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
        runner.orchestrator_worker = worker;
        runner.program(runner.context, runner);
        __atomic_store_n(&runner.published, EXIT, __ATOMIC_RELEASE);
    } else {
        help(runner, worker);
    }
}

void enter_task(void *task_context) {
    const Entry &entry = *static_cast<const Entry *>(task_context);
    enter(*entry.runner, entry.worker);
}

}  // namespace

void init(Runner &runner, const Stage *stages, ExecuteBlock execute, Program program, void *context, uint32_t worker_count) {
    runner.stages = stages;
    runner.execute = execute;
    runner.program = program;
    runner.context = context;
    runner.worker_count = worker_count;
    runner.serial = 0;
    runner.published = 0;
    runner.completed = 0;
    runner.orchestrator = 0;
    runner.orchestrator_worker = 0;
}

void run(Runner &runner, uint32_t code) {
    const Stage &stage = runner.stages[code];
    if (stage.count <= 1) {
        if (stage.count == 1) runner.execute(runner.context, stage.kind, stage.blocks[0]);
        return;
    }
    const uint32_t serial = ++runner.serial;
    __atomic_store_n(&runner.completed, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&runner.published, (uint64_t)serial << 32 | code, __ATOMIC_RELEASE);
    const uint32_t taken = take_blocks(runner, stage, serial, runner.orchestrator_worker);
    while (taken + __atomic_load_n(&runner.completed, __ATOMIC_ACQUIRE) != stage.count) pause();
}

void execute(Runner &runner, uint32_t helpers, EnqueueTask enqueue_task, FinishTask finish_task, void *user_context) {
    Entry entries[MAX_WORKER_COUNT];
    void *handles[MAX_WORKER_COUNT];
    for (uint32_t worker = 1; worker <= helpers; worker++) {
        entries[worker] = {&runner, worker};
        handles[worker] = enqueue_task(enter_task, &entries[worker], user_context);
    }
    enter(runner, 0);
    for (uint32_t worker = 1; worker <= helpers; worker++) {
        if (handles[worker] != nullptr) finish_task(handles[worker], user_context);
    }
}

}  // namespace stage_runner

TUMBLE_NAMESPACE_END
