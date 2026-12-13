#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/collision/pair_manifold.h"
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

/**
 * what a step's solve takes of a manifold beyond the manifold: its combined materials, the bodies' masses after the
 * contact's scales and the surface velocities it drives towards. made when the manifold is processed, gone after the solve
 */
struct ContactRow {
    uint32_t contact_index;
    uint32_t manifold_index;
    float friction;
    float restitution;
    float inv_mass_a;
    float inv_mass_b;
    float inv_inertia_scale_a;
    float inv_inertia_scale_b;
    /** the relative surface velocity along each tangent and about the normal; 0 without friction, the twist's also with one point */
    float surface_velocity_1;
    float surface_velocity_2;
    float surface_twist;
    /** the contact's, as its collide left them, so the solve reaches the bodies and the manifold without the contact */
    uint32_t body_index_a;
    uint32_t body_index_b;
    uint32_t manifold_class;
    uint32_t manifold_block;
    uint8_t point_count;
    StaticBody static_body;
};

// the solver's rows, one per manifold that is solved this step, a contact's together in the order the narrowphase made
// them: the manifolds' impulses are what the solve warm starts from and ends on

struct ContactConstraints {
    /** the step's, in the order the narrowphase made them */
    collections::Array<ContactRow> rows;
    /** by material id; an id past the end, or -1, takes the body's own */
    collections::Array<WorldMaterial> materials;
};

/**
 * each block covers a contiguous range of pairs. concatenating its outputs in block order preserves pair order
 */
struct ContactOutput {
    collections::Array<ContactRow> rows;
    collections::Array<ContactBeginEvent> contact_begins;
};

namespace contact_constraints {

ContactConstraints create();

/**
 * the combined friction and restitution of a contact, each side's from its material when the table holds the id,
 * else from its body; the bodies' combine modes decide how they combine
 */
void combine_materials(ContactSettings &io_settings, const ContactConstraints &contact_constraints, const RigidBody &body_a,
                       int32_t material_id_a, const RigidBody &body_b, int32_t material_id_b);

ContactEvent make_contact_event(int32_t contact_index, const RigidBody &body_a, const RigidBody &body_b,
                                SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b, int32_t material_id_a,
                                int32_t material_id_b, Vec3f normal, float penetration, uint32_t num_points,
                                const Float3 *points_a, const Float3 *points_b);

/**
 * tells the contact listener of a manifold, which may reject it or change `contact_settings`; false when the listener
 * rejects it. a kept manifold of a body observing contacts that has not `began` begins now, in the contact begin events.
 * the points are world space
 */
bool report_manifold(collections::Array<ContactBeginEvent> &contact_begins, WorldEvents &events, Manifold &record, ContactSettings &contact_settings,
                     int32_t contact_index, const RigidBody &body_a, const RigidBody &body_b, int32_t material_id_a, int32_t material_id_b,
                     Vec3f normal, float penetration, uint32_t num_points, const Float3 *points_a, const Float3 *points_b, bool validate = true);

/**
 * a manifold of a pair's narrowphase, its points from `base`, into the contact's manifold it continues or a new one,
 * which warm starts from the one it replaces by feature and primitive; tells the contact listener, which may reject it or
 * change its settings, and makes a row of it unless it is a sensor's. the bodies are in the narrowphase's order; the
 * contact's are by id, and the manifold is turned to them. true when it made a row.
 */
bool add_pair_manifold(ContactOutput &out, const ContactConstraints &contact_constraints, Contacts &contacts, const Bodies &bodies, int32_t contact_index,
                       RigidBody &body_a, RigidBody &body_b, const PairManifold &pair, const PairPoint *points, Vec3f base,
                       const WorldSettings &settings, WorldEvents &events);
/**
 * the contact's manifold kept for a pair that barely moved: its separations from the bodies' motion since the pair's
 * narrowphase, `rotation_a` and `rotation_b` being the bodies' rotations then, in the contact's order. tells the listener
 * it persisted and makes a row of it unless it is a sensor's
 */
bool add_contact_constraint_from_cache(ContactOutput &out, Contacts &contacts, const Bodies &bodies, RigidBody &body_a, RigidBody &body_b, int32_t contact_index, uint32_t manifold_index, const Float4 &rotation_a,
                                       const Float4 &rotation_b, WorldEvents &events);

/** the point on body a, or on b, in world space */
Vec3f world_point_a(const Contacts::Contact &contact, const ContactPoint &point, const Bodies &bodies);
Vec3f world_point_b(const Contacts::Contact &contact, const ContactPoint &point, const Bodies &bodies);

/** rows [first, end) take what the solve reads of their contacts; once a contact's manifolds are final for the step */
void stamp_rows(collections::Array<ContactRow> &rows, Contacts &contacts, uint32_t first, uint32_t end);

inline Manifold &row_manifold(Contacts &contacts, const ContactRow &row) {
    return contacts::manifolds_in_block(contacts, row.manifold_class, row.manifold_block)[row.manifold_index];
}

inline const Manifold &row_manifold(const Contacts &contacts, const ContactRow &row) {
    return contacts::manifolds_in_block(contacts, row.manifold_class, row.manifold_block)[row.manifold_index];
}

inline const Contacts::Contact &contact_of(const ContactConstraints &contact_constraints, const Contacts &contacts, uint32_t row) {
    return contacts.contacts[contact_constraints.rows[row].contact_index];
}

inline Manifold &manifold_of(const ContactConstraints &contact_constraints, Contacts &contacts, uint32_t row) {
    return row_manifold(contacts, contact_constraints.rows[row]);
}

inline const Manifold &manifold_of(const ContactConstraints &contact_constraints, const Contacts &contacts, uint32_t row) {
    return row_manifold(contacts, contact_constraints.rows[row]);
}

}  // namespace contact_constraints

TUMBLE_NAMESPACE_END
