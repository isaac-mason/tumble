#include "tumble/physics/body/solver_set.h"

#include "tumble/physics/body/rigid_body.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace solver_sets {

void init(SolverSets &sets) { sets.sets.resize(solver_set::FIRST_SLEEPING); }

uint32_t acquire_sleeping_set(SolverSets &sets) {
    if (sets.free_sets.length > 0) {
        const uint32_t index = sets.free_sets[sets.free_sets.length - 1];
        sets.free_sets.pop();
        return index;
    }
    sets.sets.push(SolverSet{});
    return sets.sets.length - 1;
}

static void release_set(SolverSets &sets, uint32_t set_index) {
    SolverSet &set = sets.sets[set_index];
    set.sims.length = 0;
    set.joints.length = 0;
    set.island = islands::NONE;
    sets.free_sets.push(set_index);
}

void add_body(Bodies &bodies, RigidBody &body, uint32_t set_index, const BodySim &sim) {
    SolverSet &set = bodies.sets.sets[set_index];
    body.set_index = set_index;
    body.local_index = set.sims.length;
    set.sims.push(sim);
    if (body.index >= bodies.awake_indices.length) bodies.awake_indices.resize(body.index + 1);
    bodies.awake_indices[body.index] = bodies::active_index(body);
    if (set_index == solver_set::AWAKE) set.states.push(body_state::at_rest());
}

void remove_body(Bodies &bodies, RigidBody &body) {
    TUMBLE_ASSERT(body.set_index != solver_set::NONE);
    const uint32_t set_index = body.set_index;
    SolverSet &set = bodies.sets.sets[set_index];
    const uint32_t local_index = body.local_index;
    const uint32_t last_index = set.sims.length - 1;
    if (local_index != last_index) bodies.pool[set.sims[last_index].body_index]->local_index = local_index;
    set.sims.swap_remove(local_index);
    if (set_index == solver_set::AWAKE) {
        bodies.awake_indices[body.index] = sleep::INACTIVE_BODY_INDEX;
        if (local_index != last_index) bodies.awake_indices[set.sims[local_index].body_index] = local_index;
        set.states.swap_remove(local_index);
    }
    body.set_index = solver_set::NONE;
    if (set_index >= solver_set::FIRST_SLEEPING && set.sims.length == 0) release_set(bodies.sets, set_index);
}

void move_body(Bodies &bodies, RigidBody &body, uint32_t set_index) {
    const BodySim sim = bodies::sim(bodies, body);
    remove_body(bodies, body);
    add_body(bodies, body, set_index, sim);
    if (set_index == solver_set::AWAKE) bodies.woken_body_indices.push(body.index);
}

}  // namespace solver_sets

TUMBLE_NAMESPACE_END
