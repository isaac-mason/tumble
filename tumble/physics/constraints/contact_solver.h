#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/constraints/constraint_part/softness.h"
#include "tumble/physics/constraints/contact_constraints.h"
#include "tumble/physics/constraints/constraint_graph.h"
#include "tumble/physics/constraints/body_state.h"
#include "tumble/util/collections.h"
#include "tumble/util/temp_allocator.h"

TUMBLE_NAMESPACE_BEGIN

struct World;

namespace contact_solver {

constexpr uint32_t GRAPH_GROUP_COUNT = constraint_graph::COLOUR_COUNT;

struct SolverBody {
    Vec3f inv_inertia_x;
    Vec3f inv_inertia_yz;
    MotionType motion_type;
    bool translation_locked;
};

inline void read_body(SolverBody &out, const MotionProperties &motion, MotionType type) {
    const Mat4f &inertia = motion.world_inverse_inertia;
    out.inv_inertia_x = {v4f::shuffle2<0, 1, 4, 5>(v4f::shuffle2<0, 4, 0, 4>(inertia.c[0], inertia.c[1]), inertia.c[2])};
    out.inv_inertia_yz = {v4f::shuffle2<1, 5, 6, 6>(inertia.c[1], inertia.c[2])};
    out.motion_type = type;
    out.translation_locked = (motion.allowed_degrees_of_freedom & 0b111u) != 0b111u;
}

struct PrepareSpan {
    const uint32_t *ids;
    uint32_t first;
    uint32_t count;
    uint32_t end;
    uint32_t first_point;
    uint32_t points;
};

}  // namespace contact_solver

struct ContactBatch {
    uint32_t lane_count;
    uint32_t bundle_end;
    /** the lane's row in ContactConstraints::rows */
    uint32_t row_index[4];
    uint32_t state_a[4];
    uint32_t state_b[4];
    uint32_t first_point;
    uint32_t num_points;
    uint16_t translation_locked_lanes;
    /** the lanes whose bodies the batch writes back, a bit each for a's lanes then b's: those that are dynamic and in the awake set */
    uint16_t write_lanes;
    StaticBody static_body;
    V128 restitution;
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
    V128 base_separation;
    V128 lever_arm;
    V128 initial_normal_velocity;
};

struct ContactSolver {
    collections::Span<ContactBatch> batches;
    collections::Span<ContactPointBlock> points;
    collections::Span<contact_solver::PrepareSpan> spans;
    collections::Span<uint32_t> lane_order;
    uint32_t awake_count;
    const uint32_t *awake_indices;
    collections::Span<contact_solver::SolverBody> bodies;
    /** the awake set's states, then three spare ones: the still slot, the padding slot and one more to fill the last batch of bodies */
    BodyState *states;
    /** the awake set's sims, by the same slots */
    const BodySim *sims;
    uint32_t group_batch_start[contact_solver::GRAPH_GROUP_COUNT + 1];
    uint32_t group_single_end[contact_solver::GRAPH_GROUP_COUNT];
    /** what the fill of the batches reads, set by prepare */
    const ContactRow *rows;
    Contacts *contacts;
    float warm_start_ratio;
    Softness contact_softness;
    Softness static_softness;
    float inv_speculative_distance;
};

namespace contact_solver {

BodyState *reserve_states(Bodies &bodies);
void prepare(ContactSolver &solver, World &world, float warm_start_ratio, Softness contact_softness, Softness static_softness,
             float speculative_distance);
void fill_batches(ContactSolver &solver, uint32_t first, uint32_t end);
/** the passes over the batches [first, end): a group's, or a block of one */
void warm_start(ContactSolver &solver, uint32_t first, uint32_t end);
void push(ContactSolver &solver, uint32_t first, uint32_t end, float inv_substep_time, float contact_speed);
void relax(ContactSolver &solver, uint32_t first, uint32_t end, float inv_substep_time);
void apply_restitution(ContactSolver &solver, uint32_t first, uint32_t end, float threshold);
/** the batches' impulses back into the manifolds they were built from */
void store_impulses(const ContactSolver &solver, const ContactConstraints &contact_constraints, Contacts &contacts, uint32_t first, uint32_t end);
void release(ContactSolver &solver, TempAllocator &temp);

}  // namespace contact_solver

TUMBLE_NAMESPACE_END
