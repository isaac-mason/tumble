#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/world_settings.h"

TUMBLE_NAMESPACE_BEGIN

/**
 * threads that run the tasks a world steps with, for native hosts. it is not part of the freestanding core, which takes any
 * task system through WorldSettings::Tasks: link tumble::thread_pool to use this one.
 *
 * a world's step blocks in the pool's finish_task on the tasks it spawned, and the waiting thread runs other pending tasks
 * meanwhile, so the thread that steps takes part as a worker. call a step from a thread of your own, not from inside a task
 * of a pool that has no spare thread: a task that blocks on its own sub-tasks without giving up its thread can deadlock.
 * any number of threads may step worlds over one pool at once
 */
struct ThreadPool;

namespace thread_pool {

/**
 * a pool of `worker_count` workers, clamped to 1..MAX_WORKER_COUNT: the thread that steps is one and the pool starts the other
 * worker_count - 1. idle threads spin briefly for work, then sleep until some is enqueued
 */
ThreadPool *create(uint32_t worker_count);
/** joins the threads. no step may be running over it */
void destroy(ThreadPool *pool);

/** the settings' task system made the pool, which must outlive every world created from them */
void use(WorldSettings::Tasks &tasks, ThreadPool &pool);

/** the callbacks `use` sets, which take the pool as the user context. a task runs on the calling thread when every slot is taken */
void *enqueue_task(Task task, void *task_context, void *user_context);
void finish_task(void *task_handle, void *user_context);

}  // namespace thread_pool

TUMBLE_NAMESPACE_END
