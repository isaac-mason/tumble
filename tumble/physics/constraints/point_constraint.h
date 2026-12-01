#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/constraints/constraints.h"

TUMBLE_NAMESPACE_BEGIN

struct RigidBody;

// a point on each body held together: the three translational degrees of freedom

/** point constraint removes 3 translational DOF */
struct PointConstraint {
    ConstraintBase base;
    Vec3f local_space_position1;
    Vec3f local_space_position2;
    Vec3f anchor_a;
    Vec3f anchor_b;
    Vec3f delta_center;
    Vec3f linear_impulse;
};

struct PointConstraintSettings {
    /** point on body a in world space or local space depending on `space` */
    Vec3f point_a = vec3f::zero();
    /** point on body b in world space or local space depending on `space` */
    Vec3f point_b = vec3f::zero();
    ConstraintSpace space = ConstraintSpace::WORLD;
    /** 0 takes the world's iteration counts */
    uint32_t num_velocity_steps_override = 0;
    uint32_t num_position_steps_override = 0;
    /** the stiffness the constraint holds with, capped at a quarter of the substep rate */
    float constraint_hertz = 60.0f;
    /** 1 is critically damped */
    float constraint_damping_ratio = 2.0f;
    /** N: a joint event each step the constraint force reaches it; 0 reports every step it is awake */
    float force_threshold = scalar::FLOAT_MAX;
    /** N m: a joint event each step the constraint torque reaches it */
    float torque_threshold = scalar::FLOAT_MAX;
    uint64_t user_data = 0;
    /** whether the two bodies collide with each other; off by default, so no pair is made between them */
    bool collide_connected = false;
};

namespace point_constraint {

/** a point constraint between two live bodies, linked into both bodies' constraint_ids; INVALID_CONSTRAINT_ID (Error::QUOTA) when the pool is at its most */
ConstraintId create(World &world, RigidBody *body_a,
                                   RigidBody *body_b, const PointConstraintSettings &settings);
/** null when the id is stale or not a point constraint */
PointConstraint *get(World &world, ConstraintId id);

void prepare(PointConstraint &constraint, Bodies &bodies, const JointContext &context);
void warm_start(PointConstraint &constraint, const JointContext &context);
void solve(PointConstraint &constraint, const JointContext &context, bool use_bias);
/** the body's centre of mass moved by delta_com in its local space: the point on it follows, so the joint holds where it was */
void notify_shape_changed(PointConstraint &constraint, BodyId body_id, Vec3f delta_com);
void reset_warm_start(PointConstraint &constraint);
void get_iteration_overrides(Constraints::IterationOverrides &out, const PointConstraint &constraint);
/** world space, along the axes prepared for the last step: the substep impulse the warm start applies, the r x p aside */
Vec3f get_linear_impulse(const PointConstraint &constraint);
Vec3f get_angular_impulse(const PointConstraint &constraint);

/** total accumulated impulse, for debugging, telemetry, or breaking constraints by force */
Vec3f get_total_lambda(const PointConstraint &constraint);

}  // namespace point_constraint

TUMBLE_NAMESPACE_END
