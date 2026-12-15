#pragma once

#include "tumble/physics/world.h"

TUMBLE_NAMESPACE_BEGIN

namespace task_dispatch {

inline uint32_t worker_count(const World &world) {
    const auto &tasks = world.settings.tasks;
    return tasks.enqueue_task && tasks.finish_task ? world.workers.length : 1;
}

inline void *submit(const World &world, Task task, void *context) {
    const auto &tasks = world.settings.tasks;
    if (worker_count(world) > 1) return tasks.enqueue_task(task, context, tasks.user_task_context);
    task(context);
    return nullptr;
}

inline void join(const World &world, void *handle) {
    const auto &tasks = world.settings.tasks;
    if (handle) tasks.finish_task(handle, tasks.user_task_context);
}

template <typename Work>
void run_workers(const World &world, uint32_t count, Work work) {
    struct TaskContext {
        Work *work;
        uint32_t worker;
        void *handle;
    };
    TaskContext entries[MAX_WORKER_COUNT];
    for (uint32_t i = 1; i < count; i++) {
        entries[i] = {&work, i, nullptr};
        entries[i].handle = submit(world, [](void *context) {
            auto &entry = *static_cast<TaskContext *>(context);
            (*entry.work)(entry.worker);
        }, &entries[i]);
    }
    work(0);
    for (uint32_t i = 1; i < count; i++) join(world, entries[i].handle);
}

}

TUMBLE_NAMESPACE_END
