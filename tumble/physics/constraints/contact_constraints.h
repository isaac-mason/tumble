#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/constraints/contact_settings.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/events.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/pairs.h"
#include "tumble/physics/world_settings.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

/** a surface's friction and restitution, which stand in for a body's own on the side of a contact whose part reports its material id */
struct WorldMaterial {
    float friction;
    float restitution;
};

// the solver's contact constraints, one per manifold, rebuilt every step from the narrowphase or the pair cache: the
// points and the impulses they warm start from, the friction pair's and the twist's with the surface velocities they
// drive towards

struct ContactConstraints {
    struct WorldContactPoint {
        /** world oriented, from each body's centre of mass to its point */
        Float3 anchor_a;
        Float3 anchor_b;
        /** of b's point from a's along the normal */
        float separation;
        /** the non-penetration impulse, the warm start until the solve and the applied impulse after */
        float normal_lambda;
    };

    struct Constraint {
        uint32_t body_index_a = ~0u;
        uint32_t body_index_b = ~0u;
        /** world space, from a to b */
        Float3 normal;
        Float3 tangent_1;
        Float3 tangent_2;
        float friction = 0.5f;
        float restitution;
        uint32_t num_contact_points;
        WorldContactPoint contact_points[manifold::MAX_CONTACT_POINTS];
        /** the friction impulses along each tangent and about the normal, as the normal lambdas */
        float friction_lambda_1;
        float friction_lambda_2;
        float twist_lambda;
        /** the relative surface velocity along each tangent and about the normal; 0 without friction, the twist's also with one point */
        float surface_velocity_1;
        float surface_velocity_2;
        float surface_twist;
        /** the bodies' inverse masses after the contact's scales */
        float inv_mass_a;
        float inv_mass_b;
        float inv_inertia_scale_a = 1.0f;
        float inv_inertia_scale_b = 1.0f;
        /** the contact record this constraint stores its impulses back into */
        int32_t contact_index = -1;
    };

    /** count live, the rest reused */
    collections::Array<Constraint> pool;
    uint32_t count;
    /** by material id; an id past the end, or -1, takes the body's own */
    collections::Array<WorldMaterial> materials;
};

namespace contact_constraints {

ContactConstraints create();

/**
 * the combined friction and restitution of a contact, each side's from its material when the table holds the id,
 * else from its body; the bodies' combine modes decide how they combine
 */
void combine_materials(ContactSettings &io_settings, const ContactConstraints &contact_constraints, const RigidBody &body_a,
                       int32_t material_id_a, const RigidBody &body_b, int32_t material_id_b);

/**
 * builds a constraint from a fresh manifold, matching its points against the pair's cached contact for warm
 * starting; tells the contact listener, which may reject it or change its settings. false when it made no constraint
 * (a sensor, or no points).
 */
bool add_contact_constraint(ContactConstraints &contact_constraints, Contacts &contacts, Pairs &pairs, int32_t pair_record,
                            RigidBody &body_a, RigidBody &body_b, const ContactManifold &manifold,
                            const WorldSettings &settings, WorldEvents &events);
/** builds a constraint from last step's cached manifold when the pair barely moved; tells the listener it persisted */
bool add_contact_constraint_from_cache(ContactConstraints &contact_constraints, Contacts &contacts, RigidBody &body_a,
                                       RigidBody &body_b, Contacts::Contact &contact, WorldEvents &events);

/** the point on body a, or on b, in world space */
Vec3f world_point_a(const ContactConstraints::Constraint &constraint, const ContactConstraints::WorldContactPoint &point, const Bodies &bodies);
Vec3f world_point_b(const ContactConstraints::Constraint &constraint, const ContactConstraints::WorldContactPoint &point, const Bodies &bodies);

/** copies every constraint's accumulated impulses into its contact's write manifold */
void store_applied_impulses(ContactConstraints &contact_constraints, Contacts &contacts);

}  // namespace contact_constraints

TUMBLE_NAMESPACE_END
