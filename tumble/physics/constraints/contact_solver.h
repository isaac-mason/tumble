#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/constraints/constraint_part/softness.h"
#include "tumble/physics/constraints/contact_constraint.h"
#include "tumble/physics/constraints/contact_constraints.h"
#include "tumble/physics/constraints/body_state.h"
#include "tumble/util/collections.h"
#include "tumble/util/temp_allocator.h"

TUMBLE_NAMESPACE_BEGIN

struct JointBody;

namespace contact_solver {

constexpr uint32_t GRAPH_COLOUR_COUNT = 24;
constexpr uint32_t GRAPH_GROUP_COUNT = GRAPH_COLOUR_COUNT;

struct SolverBody;

}  // namespace contact_solver

enum class StaticBody : uint32_t { NONE, A, B };

struct ContactBatch {
    uint32_t state_a[4];
    uint32_t state_b[4];
    uint32_t contact_index[4];
    uint32_t manifold_index[4];
    /** the lane's row in ContactConstraints::rows */
    uint32_t row_index[4];
    uint32_t first_point;
    uint32_t num_points;
    uint16_t translation_locked_lanes;
    /** the lanes whose bodies the batch writes back, a bit each for a's lanes then b's: those that are dynamic and in the awake set */
    uint16_t write_lanes;
    StaticBody static_body;
    V128 inv_mass_a;
    V128 inv_mass_b;
    /** world space inverse inertia: xx, xy, xz, yy, yz, zz */
    V128 inv_inertia_a[6];
    V128 inv_inertia_b[6];
    V128 normal[3];
    V128 tangent_1[3];
    V128 tangent_2[3];
    /** the friction anchors, relative to each body's centre of mass */
    V128 centre_a[3];
    V128 centre_b[3];
    V128 friction;
    V128 restitution;
    V128 bias_rate;
    V128 mass_scale;
    V128 impulse_scale;
    V128 inverse_tangent_mass_11;
    V128 inverse_tangent_mass_12;
    V128 inverse_tangent_mass_22;
    V128 tangent_velocity_1;
    V128 tangent_velocity_2;
    V128 friction_impulse_1;
    V128 friction_impulse_2;
    V128 twist_mass;
    V128 twist_velocity;
    V128 twist_impulse;
};

struct ContactPointBlock {
    V128 anchor_a[3];
    V128 anchor_b[3];
    V128 normal_mass;
    V128 normal_impulse;
    V128 total_normal_impulse;
    V128 restitution_impulse;
    V128 base_separation;
    V128 relative_velocity;
    V128 lever_arm;
};

struct ContactSolver {
    collections::Span<ContactBatch> batches;
    collections::Span<ContactPointBlock> points;
    collections::Span<uint32_t> order;
    collections::Span<uint32_t> buckets;
    collections::Span<uint32_t> body_colours;
    /** by body index, the bodies of this step's contacts as prepare reads them */
    collections::Span<contact_solver::SolverBody> bodies;
    /** the awake set's states, then the still slot and the padding slot */
    BodyState *states;
    /** the awake set's sims, by the same slots */
    const BodySim *sims;
    uint32_t group_batch_start[contact_solver::GRAPH_GROUP_COUNT + 1];
    /** what the fill of the batches reads, set by prepare */
    const ContactRow *rows;
    Contacts *contacts;
    float warm_start_ratio;
    Softness contact_softness;
    Softness static_softness;
    float inv_speculative_distance;
};

namespace contact_solver {

constexpr uint32_t OVERFLOW_COLOUR = GRAPH_COLOUR_COUNT - 1;
constexpr uint32_t DYNAMIC_COLOUR_COUNT = GRAPH_COLOUR_COUNT - 4;

/**
 * the awake set's states ready for a solve: room for the still slot and the padding slot after the awake bodies, both at
 * rest, and every body's motion this step cleared; velocities kept. a contact side that is static takes the still slot and
 * one in no awake set the padding slot. the pointer is valid until a body joins the awake set
 */
BodyState *prepare_states(Bodies &bodies);
/** the states as prepare_states leaves them but for those of the awake bodies, whose motion the caller clears */
BodyState *reserve_states(Bodies &bodies);
void begin_colouring(ContactSolver &solver, TempAllocator &temp, const Bodies &bodies);
uint32_t colour_group(ContactSolver &solver, const RigidBody &body_a, const RigidBody &body_b);
/** as above, from the bodies a joint's prepare found, a slot at or past the active bodies being no active body */
uint32_t colour_group(ContactSolver &solver, const JointBody &body_a, const JointBody &body_b);
/**
 * the batches for the step's rows, built from their manifolds: the manifolds' points and impulses are what the batches
 * warm start from. a contact keeps last step's colour while it is still free for both bodies, the rest are coloured after in
 * order, and the colours are stored back on the contacts. a contact of one manifold goes in a batch of four with others of
 * its colour; a contact flagged multi_manifold has each of its manifolds in a batch of its own, in the contact's colour, the batches of one contact together
 * in a colour. it places the rows and leaves the batches to fill_batches
 */
void prepare(ContactSolver &solver, TempAllocator &temp, ContactConstraints &contact_constraints, Contacts &contacts, Bodies &bodies,
             float warm_start_ratio, Softness contact_softness, Softness static_softness, float speculative_distance);
/** the fill of the batches [first, end) from the rows prepare placed in them: each batch is written alone, so ranges of it may be filled at once */
void fill_batches(ContactSolver &solver, uint32_t first, uint32_t end);
/** the passes over the batches [first, end): a group's, or a block of one */
void warm_start(ContactSolver &solver, uint32_t first, uint32_t end);
void push(ContactSolver &solver, uint32_t first, uint32_t end, float inv_substep_time, float contact_speed);
void relax(ContactSolver &solver, uint32_t first, uint32_t end, float inv_substep_time);
void apply_restitution(ContactSolver &solver, uint32_t first, uint32_t end, float inv_substep_time, float threshold);
/** the batches' impulses back into the manifolds they were built from */
void store_impulses(const ContactSolver &solver, const ContactConstraints &contact_constraints, Contacts &contacts, uint32_t first, uint32_t end);
void release(ContactSolver &solver, TempAllocator &temp);

}  // namespace contact_solver

TUMBLE_NAMESPACE_END
