#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/body/body_sim.h"
#include "tumble/physics/constraints/body_state.h"
#include "tumble/physics/constraints/constraint_id.h"
#include "tumble/physics/island_links.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct RigidBody;
struct Bodies;

namespace solver_set {

/** the static bodies */
constexpr uint32_t STATIC = 0;
/** reserved for bodies out of the world's simulation without being removed; empty */
constexpr uint32_t DISABLED = 1;
/** the dynamic and kinematic bodies the step simulates, in the order the solver and the active iteration take them */
constexpr uint32_t AWAKE = 2;
/** the first of the sleeping sets, which are taken from a free list */
constexpr uint32_t FIRST_SLEEPING = 3;

/** a RigidBody::set_index that names no set: a body not in the world */
constexpr uint32_t NONE = 0xffffffffu;

}  // namespace solver_set

/** the bodies and joints of one set. `states` is parallel to `sims` in the awake set and empty in every other */
struct SolverSet {
    collections::Array<BodySim> sims;
    collections::Array<BodyState> states;
    /** the joints of the set's islands, which the step solves in this order in the awake set */
    collections::Array<ConstraintId> joints;
    /** the awake set's islands, by island id */
    collections::Array<uint32_t> islands;
    /** the island a sleeping set holds, islands::NONE when it holds one body of no island (a kinematic one) */
    uint32_t island = islands::NONE;
};

struct SolverSets {
    /** by set index: the static, disabled and awake sets, then the sleeping sets, a freed one left empty */
    collections::Array<SolverSet> sets;
    /** the sleeping sets with no bodies, taken by the next to sleep */
    collections::Array<uint32_t> free_sets;
};

namespace solver_sets {

/** the three fixed sets, empty */
void init(SolverSets &sets);

/** a sleeping set with no bodies: a freed one, or a new one */
uint32_t acquire_sleeping_set(SolverSets &sets);

/** the body takes the set's last place with this sim (and a body state at rest in the awake set) */
void add_body(Bodies &bodies, RigidBody &body, uint32_t set_index, const BodySim &sim);

/**
 * out of its set: the set's last body takes its place, so that body's local index changes, and a sleeping set left empty
 * is freed. the body is in no set after
 */
void remove_body(Bodies &bodies, RigidBody &body);

/** into the set, appended; its velocities are lost unless both sets are awake, which no move is */
void move_body(Bodies &bodies, RigidBody &body, uint32_t set_index);

}  // namespace solver_sets

TUMBLE_NAMESPACE_END
