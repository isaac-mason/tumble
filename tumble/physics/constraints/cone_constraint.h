#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/constraints/constraint_part/softness.h"
#include "tumble/math/types.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/constraints/constraint_part/angle_constraint_part.h"
#include "tumble/physics/constraints/constraint_part/point_constraint_part.h"
#include "tumble/physics/constraints/constraints.h"

TUMBLE_NAMESPACE_BEGIN

struct RigidBody;

// a point on each body held together, and the angle between the two twist axes kept within a cone (t1 . t2 >= cos(half
// cone angle)); twist about the axis stays free

/** removes 3 translation DOF (point constraint) and limits rotation to a cone (1 DOF limit) */
struct ConeConstraint {
    ConstraintBase base;
    /** attachment point on body 1 relative to its center of mass, in body space */
    Vec3f local_space_position1;
    /** attachment point on body 2 relative to its center of mass, in body space */
    Vec3f local_space_position2;
    /** twist axis on body 1 in body space (normalized) */
    Vec3f local_space_twist_axis1;
    /** twist axis on body 2 in body space (normalized) */
    Vec3f local_space_twist_axis2;
    /** cos of the half cone angle; the limit acts while t1 . t2 is below it */
    float cos_half_cone_angle;
    /** world space rotation axis (t2 x t1, normalized) of the angular limit; kept from the last step when the axes align */
    Vec3f world_space_rotation_axis;
    /** cos of the angle between the twist axes (t1 . t2) */
    float cos_theta;
    /** point constraint for translation (3 DOF) */
    PointConstraintPart point_constraint_part;
    /** angle constraint for the cone limit (1 DOF) */
    AngleConstraintPart angle_constraint_part;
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
    /** higher numbers are more likely to be solved correctly (solved later) */
    uint32_t constraint_priority = 0;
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

void setup_velocity(ConeConstraint &constraint, Bodies &bodies, float delta_time);
void warm_start_velocity(ConeConstraint &constraint, Bodies &bodies, float warm_start_impulse_ratio);
/** soft null is the relax pass: rigid, no position error */
bool solve_velocity(ConeConstraint &constraint, Bodies &bodies, float delta_time, const Softness *soft);
/** the body's centre of mass moved by delta_com in its local space: the point on it follows, so the joint holds where it was */
void notify_shape_changed(ConeConstraint &constraint, BodyId body_id, Vec3f delta_com);
void reset_warm_start(ConeConstraint &constraint);
void get_iteration_overrides(Constraints::IterationOverrides &out, const ConeConstraint &constraint);
void get_sort_fields(Constraints::SortFields &out, const ConeConstraint &constraint);

/** total lambda of the position constraint */
Vec3f get_total_lambda_position(const ConeConstraint &constraint);
/** total lambda of the rotation constraint */
float get_total_lambda_rotation(const ConeConstraint &constraint);

}  // namespace cone_constraint

TUMBLE_NAMESPACE_END
