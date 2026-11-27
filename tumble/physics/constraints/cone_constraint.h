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

struct ConeConstraint {
    ConstraintBase base;
    Vec3f local_space_position1;
    Vec3f local_space_position2;
    Vec3f local_space_twist_axis1;
    Vec3f local_space_twist_axis2;
    Quatf local_space_frame1;
    Quatf local_space_frame2;
    float half_cone_angle;
    float cos_half_cone_angle;
    Quatf frame_a;
    Quatf frame_b;
    Vec3f anchor_a;
    Vec3f anchor_b;
    Vec3f delta_center;
    Vec3f swing_axis;
    float swing_mass;
    Vec3f linear_impulse;
    float swing_impulse;
};

struct ConeConstraintSettings {
    /** pivot point on body a */
    Vec3f point_a = vec3f::zero();
    /** twist axis on body a (normalized on create) */
    Vec3f twist_axis_a = vec3f::axis_x();
    /** pivot point on body b */
    Vec3f point_b = vec3f::zero();
    /** twist axis on body b (normalized on create) */
    Vec3f twist_axis_b = vec3f::axis_x();
    /** half cone angle in radians (0 = no swing, pi/2 = a 90 degree cone) */
    float half_cone_angle = 0.0f;
    ConstraintSpace space = ConstraintSpace::WORLD;
    /** 0 takes the world's iteration counts */
    uint32_t num_velocity_steps_override = 0;
    uint32_t num_position_steps_override = 0;
};

namespace cone_constraint {

/** a cone constraint between two live bodies, linked into both bodies' constraint_ids; INVALID_CONSTRAINT_ID (Error::QUOTA) when the pool is at its most */
ConstraintId create(World &world, RigidBody *body_a,
                                   RigidBody *body_b, const ConeConstraintSettings &settings);
/** null when the id is stale or not a cone constraint */
ConeConstraint *get(World &world, ConstraintId id);

/** half cone angle in radians, in [0, pi] */
void set_half_cone_angle(ConeConstraint &constraint, float half_cone_angle);
float get_cos_half_cone_angle(const ConeConstraint &constraint);
/** half cone angle in radians */
float get_half_cone_angle(const ConeConstraint &constraint);

void prepare(ConeConstraint &constraint, Bodies &bodies, const JointContext &context);
void warm_start(ConeConstraint &constraint, const JointContext &context);
void solve(ConeConstraint &constraint, const JointContext &context, bool use_bias);
/** the body's centre of mass moved by delta_com in its local space: the point on it follows, so the joint holds where it was */
void notify_shape_changed(ConeConstraint &constraint, BodyId body_id, Vec3f delta_com);
void reset_warm_start(ConeConstraint &constraint);
void get_iteration_overrides(Constraints::IterationOverrides &out, const ConeConstraint &constraint);

/** total lambda of the position constraint */
Vec3f get_total_lambda_position(const ConeConstraint &constraint);
/** total lambda of the rotation constraint */
float get_total_lambda_rotation(const ConeConstraint &constraint);

}  // namespace cone_constraint

TUMBLE_NAMESPACE_END
