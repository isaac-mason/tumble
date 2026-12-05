#pragma once

#include <stdint.h>

#include "tumble/config.h"

TUMBLE_NAMESPACE_BEGIN

/** the most workers a world spreads a step over */
constexpr uint32_t MAX_WORKER_COUNT = 64;

/** a unit of work for a task system to run on some thread, exactly once per enqueue, with the context it was enqueued with */
typedef void (*Task)(void *task_context);

/**
 * hands the task to the task system. returns a handle for finish_task, or null when the task ran before this returned, as it
 * does for a task system with no thread free: a null handle is not finished
 */
typedef void *(*EnqueueTask)(Task task, void *task_context, void *user_context);

/**
 * blocks until the task the handle names has run, which a world waits on for every handle it was given: a step blocks here on
 * the tasks it spawned and holds its stack across them. call a step from a thread the task system's workers do not need, or
 * one that runs other pending tasks while it waits, as the thread pool's does: a job that blocks on its own sub-jobs without
 * giving up its thread can deadlock
 */
typedef void (*FinishTask)(void *task_handle, void *user_context);

TUMBLE_NAMESPACE_END
