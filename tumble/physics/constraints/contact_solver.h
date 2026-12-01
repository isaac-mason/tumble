#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/constraints/constraint_part/softness.h"
#include "tumble/physics/constraints/contact_constraints.h"
#include "tumble/physics/constraints/body_state.h"
#include "tumble/util/collections.h"
#include "tumble/util/temp_allocator.h"

TUMBLE_NAMESPACE_BEGIN

struct JointBody;

namespace contact_solver {

constexpr uint32_t GRAPH_COLOUR_COUNT = 24;
constexpr uint32_t GRAPH_GROUP_COUNT = GRAPH_COLOUR_COUNT;

}  // namespace contact_solver

enum class StaticBody : uint32_t { NONE, A, B };

struct ContactBatch {
    uint32_t state_a[4];
    uint32_t state_b[4];
    uint32_t contact_index[4];
    uint32_t first_point;
    uint32_t num_points;
    uint32_t translation_locked_lanes;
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

/** a body as contact prepare reads it, gathered once a step in active order */
struct SolverBody {
    /** the world inverse inertia, zero unless dynamic: its xx, xy and xz, then its yy, yz and zz */
    Vec3f inv_inertia_x;
    Vec3f inv_inertia_yz;
    MotionType motion_type;
    /** sleep::INACTIVE_BODY_INDEX when not active */
    uint32_t active_index;
    bool translation_locked;
};

struct SolverBodies {
    /** the active bodies by active index, the still slot, the padding slot, then the inactive bodies the contacts touch */
    collections::Span<SolverBody> bodies;
    /** by slot, as bodies */
    collections::Span<BodyState> states;
    /** by slot: the allowed degrees of freedom */
    collections::Span<uint32_t> allowed_dofs;
    /** by body index: its entry in bodies, sleep::INACTIVE_BODY_INDEX for a body no contact touches */
    collections::Span<uint32_t> slots;
    /** the body indices given a slot: the active bodies, then the inactive ones in slot order from the first after the padding slot */
    collections::Span<uint32_t> slotted;
    uint32_t slotted_capacity;
};

struct ContactSolver {
    collections::Span<ContactBatch> batches;
    collections::Span<ContactPointBlock> points;
    collections::Span<uint32_t> order;
    collections::Span<uint32_t> buckets;
    collections::Span<uint32_t> body_colours;
    BodyState *states;
    const uint32_t *allowed_dofs;
    uint32_t group_batch_start[contact_solver::GRAPH_GROUP_COUNT + 1];
};

namespace contact_solver {

constexpr uint32_t OVERFLOW_COLOUR = GRAPH_COLOUR_COUNT - 1;
constexpr uint32_t DYNAMIC_COLOUR_COUNT = GRAPH_COLOUR_COUNT - 4;

/** the solver state of the active bodies and of the inactive bodies the contacts touch, read after anything that moves them before the solve */
void read_bodies(SolverBodies &out, TempAllocator &temp, Bodies &bodies, const ContactConstraints &contact_constraints, const Contacts &contacts);
/** read_bodies without the active bodies, whose slots are their active indices, each read by read_solver_body */
void read_inactive_bodies(SolverBodies &out, TempAllocator &temp, Bodies &bodies, const ContactConstraints &contact_constraints, const Contacts &contacts);
/** a body's solver state into a slot */
void read_solver_body(SolverBodies &out, uint32_t slot, const RigidBody &body);
/** as above, the world inverse inertia memoised on the body for the step's joints */
void read_solver_body(SolverBodies &out, uint32_t slot, RigidBody &body, uint32_t step_stamp);
/** the solved velocities back to every body that is not static */
void write_velocities(const SolverBodies &solver_bodies, Bodies &bodies);
/** write_velocities without the active bodies */
void write_inactive_velocities(const SolverBodies &solver_bodies, Bodies &bodies);
void release_bodies(SolverBodies &solver_bodies, TempAllocator &temp);
void begin_colouring(ContactSolver &solver, TempAllocator &temp, const Bodies &bodies);
uint32_t colour_group(ContactSolver &solver, const RigidBody &body_a, const RigidBody &body_b);
/** as above, from the bodies a joint's prepare found, a slot at or past the active bodies being no active body */
uint32_t colour_group(ContactSolver &solver, const JointBody &body_a, const JointBody &body_b);
/**
 * the batches for `constraint_indices`. a contact keeps last step's colour while it is still free for both bodies, the
 * rest are coloured after in order, and the colours are stored back on the contacts
 */
void prepare(ContactSolver &solver, TempAllocator &temp, ContactConstraints &contact_constraints, Contacts &contacts, Bodies &bodies,
             const SolverBodies &solver_bodies, collections::Span<const uint32_t> constraint_indices, float warm_start_ratio, Softness contact_softness,
             Softness static_softness, float speculative_distance);
void warm_start(ContactSolver &solver, uint32_t group);
void push(ContactSolver &solver, uint32_t group, float inv_substep_time, float contact_speed);
void relax(ContactSolver &solver, uint32_t group, float inv_substep_time);
void apply_restitution(ContactSolver &solver, float inv_substep_time, float threshold);
void store_impulses(const ContactSolver &solver, Contacts &contacts);
void release(ContactSolver &solver, TempAllocator &temp);

}  // namespace contact_solver

TUMBLE_NAMESPACE_END
