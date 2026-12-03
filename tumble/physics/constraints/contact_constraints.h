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
    using WorldContactPoint = ContactConstraintPoint;
    using Constraint = ContactConstraint;

    /** the contacts with a manifold built into a constraint this step, in the order the narrowphase made them */
    collections::Array<uint32_t> contact_indices;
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
 * builds a constraint from a fresh manifold, matching its points against the contact's manifold record of the same sub
 * shapes for warm starting, or adding the record; tells the contact listener, which may reject it or change its
 * settings. false when it made no constraint (a sensor, or no points).
 */
bool add_contact_constraint(ContactConstraints &contact_constraints, Contacts &contacts, const Bodies &bodies, int32_t contact_index,
                            RigidBody &body_a, RigidBody &body_b, const ContactManifold &manifold,
                            const WorldSettings &settings, WorldEvents &events);
/** builds a constraint from last step's record of the contact's manifold when the pair barely moved; tells the listener it persisted */
bool add_contact_constraint_from_cache(ContactConstraints &contact_constraints, Contacts &contacts, const Bodies &bodies, RigidBody &body_a,
                                       RigidBody &body_b, int32_t contact_index, uint32_t manifold_index, WorldEvents &events);

/** the point on body a, or on b, in world space */
Vec3f world_point_a(const Contacts::Contact &contact, const ContactConstraints::WorldContactPoint &point, const Bodies &bodies);
Vec3f world_point_b(const Contacts::Contact &contact, const ContactConstraints::WorldContactPoint &point, const Bodies &bodies);

inline const Contacts::Contact &contact_at(const ContactConstraints &contact_constraints, const Contacts &contacts, uint32_t index) {
    return contacts.contacts[contact_constraints.contact_indices[index]];
}

/** the first of the index-th contact's manifolds that was built into a constraint this step */
inline ManifoldRecord &manifold_at(const ContactConstraints &contact_constraints, Contacts &contacts, uint32_t index) {
    const Contacts::Contact &contact = contacts.contacts[contact_constraints.contact_indices[index]];
    ManifoldRecord *manifolds = contacts::manifolds_of(contacts, contact);
    uint32_t first = 0;
    while (!contacts::is_constrained(contacts, manifolds[first])) first++;
    return manifolds[first];
}

inline const ManifoldRecord &manifold_at(const ContactConstraints &contact_constraints, const Contacts &contacts, uint32_t index) {
    const Contacts::Contact &contact = contacts.contacts[contact_constraints.contact_indices[index]];
    const ManifoldRecord *manifolds = contacts::manifolds_of(contacts, contact);
    uint32_t first = 0;
    while (!contacts::is_constrained(contacts, manifolds[first])) first++;
    return manifolds[first];
}

inline ContactConstraint &constraint_at(const ContactConstraints &contact_constraints, Contacts &contacts, uint32_t index) {
    return manifold_at(contact_constraints, contacts, index).constraint;
}

inline const ContactConstraint &constraint_at(const ContactConstraints &contact_constraints, const Contacts &contacts, uint32_t index) {
    return manifold_at(contact_constraints, contacts, index).constraint;
}

}  // namespace contact_constraints

TUMBLE_NAMESPACE_END
