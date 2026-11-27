#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/constraints/constraint_part/softness.h"
#include "tumble/physics/constraints/contact_constraints.h"
#include "tumble/util/collections.h"
#include "tumble/util/temp_allocator.h"

TUMBLE_NAMESPACE_BEGIN

// the contact constraints of a step solved four at a time: coloured so that no two lanes of a batch share a dynamic
// body, batched colour by colour with the constraints that found no colour last, one to a batch

/** a body's motion since the step began; the static slot, at the active body count, never moves */
struct SolverDelta {
    Vec3f position;
    Quatf rotation;
};

struct ContactBatch {
    /** MotionProperties::linear_velocity, the angular velocity following it */
    float *velocity_a[4];
    float *velocity_b[4];
    uint32_t delta_a[4];
    uint32_t delta_b[4];
    /** ~0u on a lane with no constraint */
    uint32_t constraint_index[4];
    uint32_t first_point;
    uint32_t num_points;
    /** lanes whose body a (bits 0-3) or body b (bits 4-7) has a locked translation axis */
    uint32_t locked_lanes;
    V128 inv_mass_a;
    V128 inv_mass_b;
    V128 normal[3];
    V128 tangent_1[3];
    V128 tangent_2[3];
    V128 friction;
    V128 restitution;
    V128 bias_rate;
    V128 mass_scale;
    V128 impulse_scale;
    V128 friction_1_r1_x_axis[3];
    V128 friction_1_r2_x_axis[3];
    V128 friction_1_inv_i1[3];
    V128 friction_1_inv_i2[3];
    V128 friction_1_mass;
    V128 friction_1_impulse;
    V128 friction_1_bias;
    V128 friction_2_r1_x_axis[3];
    V128 friction_2_r2_x_axis[3];
    V128 friction_2_inv_i1[3];
    V128 friction_2_inv_i2[3];
    V128 friction_2_mass;
    V128 friction_2_impulse;
    V128 friction_2_bias;
    V128 twist_inv_i1[3];
    V128 twist_inv_i2[3];
    V128 twist_mass;
    V128 twist_impulse;
    V128 twist_bias;
};

struct ContactPointBlock {
    V128 r1_x_normal[3];
    V128 r2_x_normal[3];
    V128 inv_i1[3];
    V128 inv_i2[3];
    V128 anchor_a[3];
    V128 anchor_b[3];
    V128 mass;
    V128 impulse;
    V128 max_impulse;
    V128 adjusted_separation;
    V128 relative_velocity;
    V128 friction_distance;
};

struct ContactSolver {
    collections::Span<ContactBatch> batches;
    collections::Span<ContactPointBlock> points;
    collections::Span<uint32_t> order;
    collections::Span<uint32_t> colours;
    collections::Span<uint32_t> body_colours;
    alignas(16) float static_velocity[8];
};

namespace contact_solver {

constexpr uint32_t COLOUR_COUNT = 24;

/** batches the constraints at the given indices, in that order, their warm start impulses scaled by warm_start_ratio */
void prepare(ContactSolver &solver, TempAllocator &temp, ContactConstraints &contact_constraints, Bodies &bodies,
             collections::Span<const uint32_t> constraint_indices, float warm_start_ratio, Softness contact_softness,
             Softness static_softness);
void warm_start(ContactSolver &solver, const SolverDelta *deltas);
/** use_bias false is the relax pass */
void solve(ContactSolver &solver, const SolverDelta *deltas, bool use_bias, float inv_substep_time, float max_push_velocity);
void apply_restitution(ContactSolver &solver, float threshold);
/** the impulses back into the constraints, for store_applied_impulses */
void store_impulses(const ContactSolver &solver, ContactConstraints &contact_constraints);
void release(ContactSolver &solver, TempAllocator &temp);

}  // namespace contact_solver

TUMBLE_NAMESPACE_END
