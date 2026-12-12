#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/tasks.h"

TUMBLE_NAMESPACE_BEGIN

namespace stage_runner {

/** the items of one unit of a stage's work, which one worker takes whole. what the numbers index is up to the stage's kind */
struct Block {
    uint32_t first;
    uint32_t end;
    uint32_t joint_first;
    uint32_t joint_end;
    /** the serial of the last run of a stage that took the block */
    uint32_t claim;
    uint32_t group = 0;
};

/** blocks that are independent of each other: any of them may run on any worker, in any order, alongside the rest */
struct Stage {
    uint32_t kind;
    Block *blocks;
    uint32_t count;
};

struct Runner;

typedef void (*ExecuteBlock)(void *context, uint32_t kind, const Block &block);
/** the sequence of stages, as the orchestrating worker runs it */
typedef void (*Program)(void *context, Runner &runner);

/**
 * a program of stages over workers that share its blocks. one worker, whichever starts first, runs the program and publishes each
 * stage it reaches; the others, which the task system starts, take blocks of whatever stage is published until the program ends.
 * a stage ends when every block of it has run: the barrier is a spin on an atomic, no waiting on the operating system, so a
 * worker that starts late or never (a task system with fewer threads than workers, or one that runs tasks inline) cannot
 * stall it: the orchestrator takes whatever block is left
 */
struct Runner {
    const Stage *stages;
    ExecuteBlock execute;
    Program program;
    void *context;
    uint32_t worker_count;
    alignas(64) uint64_t published;
    uint32_t serial;
    alignas(64) uint32_t completed;
    /** 0 until a worker takes the program, then 1 */
    alignas(64) uint32_t orchestrator;
    /** the index of the worker that took the program, which only it reads */
    uint32_t orchestrator_worker;
};

/** a runner for the program over the stages. with one worker, or a stage of one block, run() takes no atomics */
void init(Runner &runner, const Stage *stages, ExecuteBlock execute, Program program, void *context, uint32_t worker_count);

/** from the program: runs the stage, returning once all its blocks have */
void run(Runner &runner, uint32_t stage);

/** runs the program with the world's tasks: `helpers` tasks enqueued and the calling thread joining, which returns when all have finished */
void execute(Runner &runner, uint32_t helpers, EnqueueTask enqueue_task, FinishTask finish_task, void *user_context);

}  // namespace stage_runner

TUMBLE_NAMESPACE_END
