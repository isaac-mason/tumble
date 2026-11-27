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

struct SolverDelta {
    Vec3f position;
    Quatf rotation;
};

struct ContactBatch {
    float *velocity_a[4];
    float *velocity_b[4];
    uint32_t delta_a[4];
    uint32_t delta_b[4];
    uint32_t constraint_index[4];
    uint32_t first_point;
    uint32_t num_points;
    uint32_t translation_locked_lanes;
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
    V128 centre_a_x_tangent_1[3];
    V128 centre_a_x_tangent_2[3];
    V128 centre_b_x_tangent_1[3];
    V128 centre_b_x_tangent_2[3];
    V128 inv_i1_centre_a_x_tangent_1[3];
    V128 inv_i1_centre_a_x_tangent_2[3];
    V128 inv_i2_centre_b_x_tangent_1[3];
    V128 inv_i2_centre_b_x_tangent_2[3];
    V128 inverse_tangent_mass_11;
    V128 inverse_tangent_mass_12;
    V128 inverse_tangent_mass_22;
    V128 tangent_velocity_1;
    V128 tangent_velocity_2;
    V128 friction_impulse_1;
    V128 friction_impulse_2;
    V128 inv_i1_normal[3];
    V128 inv_i2_normal[3];
    V128 twist_mass;
    V128 twist_velocity;
    V128 twist_impulse;
};

struct ContactPointBlock {
    V128 r1_x_normal[3];
    V128 r2_x_normal[3];
    V128 inv_i1_r1_x_normal[3];
    V128 inv_i2_r2_x_normal[3];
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
    alignas(16) float static_velocity[8];
};

namespace contact_solver {

constexpr uint32_t GRAPH_COLOUR_COUNT = 24;
constexpr uint32_t OVERFLOW_COLOUR = GRAPH_COLOUR_COUNT - 1;
constexpr uint32_t DYNAMIC_COLOUR_COUNT = GRAPH_COLOUR_COUNT - 4;

void prepare(ContactSolver &solver, TempAllocator &temp, ContactConstraints &contact_constraints, Bodies &bodies,
             collections::Span<const uint32_t> constraint_indices, float warm_start_ratio, Softness contact_softness,
             Softness static_softness, float speculative_distance);
void warm_start(ContactSolver &solver);
void push(ContactSolver &solver, const SolverDelta *deltas, float inv_substep_time, float contact_speed);
void relax(ContactSolver &solver, const SolverDelta *deltas, float inv_substep_time);
void apply_restitution(ContactSolver &solver, const SolverDelta *deltas, float inv_substep_time, float threshold);
void store_impulses(const ContactSolver &solver, ContactConstraints &contact_constraints);
void release(ContactSolver &solver, TempAllocator &temp);

}  // namespace contact_solver

TUMBLE_NAMESPACE_END
