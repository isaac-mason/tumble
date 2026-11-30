#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/manifold/manifold.h"

TUMBLE_NAMESPACE_BEGIN

// a contact constraint: one manifold's points, the impulses they warm start from, the friction pair's and the twist's
// with the surface velocities they drive towards

/** eight floats in this order, which prepare reads as two rows */
struct ContactConstraintPoint {
    /** world oriented, from each body's centre of mass to its point */
    Float3 anchor_a;
    Float3 anchor_b;
    /** of b's point from a's along the normal */
    float separation;
    /** the non-penetration impulse, the warm start until the solve and the applied impulse after */
    float normal_lambda;
};

struct ContactConstraint {
    uint32_t body_index_a = ~0u;
    uint32_t body_index_b = ~0u;
    /** world space, from a to b */
    Float3 normal;
    Float3 tangent_1;
    Float3 tangent_2;
    uint32_t num_contact_points;
    /** the contact record this constraint stores its impulses back into */
    int32_t contact_index = -1;
    ContactConstraintPoint contact_points[manifold::MAX_CONTACT_POINTS];
    // the scalars by fours, which prepare reads across a batch's constraints at once
    float friction = 0.5f;
    float restitution;
    /** the bodies' inverse masses after the contact's scales */
    float inv_mass_a;
    float inv_mass_b;
    float inv_inertia_scale_a = 1.0f;
    float inv_inertia_scale_b = 1.0f;
    /** the relative surface velocity along each tangent and about the normal; 0 without friction, the twist's also with one point */
    float surface_velocity_1;
    float surface_velocity_2;
    float surface_twist;
    /** the friction impulses along each tangent and about the normal, as the normal lambdas */
    float friction_lambda_1;
    float friction_lambda_2;
    float twist_lambda;
};

TUMBLE_NAMESPACE_END
