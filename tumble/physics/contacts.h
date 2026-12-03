#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/collision/convex_manifold.h"
#include "tumble/physics/constraints/contact_constraint.h"
#include "tumble/physics/events.h"
#include "tumble/physics/island_links.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/shapes/triangle_mesh.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct Islands;

// a world's contacts: one per body pair that is near enough to collide, found from the move set, with the caches of its
// narrowphase and a manifold record for each pair of sub shapes touching. a contact chains into each of its bodies' pair
// lists by edge keys

namespace contacts {

/** the end of a body's pair list, and a free contact's body_index[0] */
constexpr int32_t INVALID_CONTACT_KEY = -1;
/** a contact not yet given a graph colour */
constexpr uint32_t NO_COLOUR = ~0u;
/** manifold blocks hold 1 << class records, up to the most a mesh can give */
constexpr uint32_t MANIFOLD_CLASS_COUNT = 16;

}  // namespace contacts

struct ManifoldRecord {
    SubShapeId sub_shape_id_a;
    SubShapeId sub_shape_id_b;
    /** Contacts::frame_stamp of the last step that processed this manifold; 0 at first */
    uint32_t last_processed_frame;
    /** the combined materials of its last narrowphase, which a recycled step solves with */
    float combined_friction;
    float combined_restitution;
    /** whether it was solved the last time it was processed: the constraint holds impulses to warm start from */
    bool has_solved;
    ContactConstraint constraint;
    /** in body b's local space */
    Float3 contact_normal;
    /** in body a's local centre of mass space */
    ContactPointSource sources[manifold::MAX_CONTACT_POINTS];
    Float3 local_points_a[manifold::MAX_CONTACT_POINTS];
    /** in body b's local centre of mass space */
    Float3 local_points_b[manifold::MAX_CONTACT_POINTS];
};

struct Contacts {
    /** a contact's links through one body's pair list, as edge keys */
    struct Edge {
        int32_t prev;
        int32_t next;
    };

    /** at the pair's last narrowphase: body b's origin and rotation in a's frame, and each body's rotation */
    struct PoseCache {
        bool reduced;
        bool valid;
        /** whether that narrowphase made manifolds; a pair without may keep having none while it moves less */
        bool touching;
        Float3 relative_position;
        Float4 relative_rotation;
        Float4 rotation_a;
        Float4 rotation_b;
    };

    /** the gjk query the pair's last narrowphase ended on, valid while body a and both shapes are the ones it was made with */
    struct SimplexCache {
        const Shape *shape_a;
        const Shape *shape_b;
        uint32_t body_index_a;
        ConvexPairCache convex;
    };

    struct Contact {
        /** body a's index, then body b's, by side; contacts::INVALID_CONTACT_KEY first on a free contact */
        int32_t body_index[2];
        /** each body's links, by side */
        Edge edges[2];
        /** a's id is at most b's: a consistent order per pair */
        BodyId body_id_a;
        BodyId body_id_b;
        /** Pairs::sweep_stamp of the last sweep that visited it */
        uint32_t sweep_stamp;
        /** Contacts::frame_stamp of the last step whose collide handled it */
        uint32_t collided_frame;
        /** the graph colour it was solved in, kept while still free for both bodies and while it has manifolds; contacts::NO_COLOUR for none */
        uint32_t colour;
        /** the island of the two dynamic bodies it makes constraints between, in its list of contacts; none when it makes none, or a body is not dynamic */
        IslandLinks island;
        /** a shape of the pair can give more than one manifold: it is solved a manifold at a time, not in the wide batches */
        bool multi_manifold;
        /** its entry in Contacts::mesh_caches, -1 for none */
        int32_t mesh_cache_index;
        /** its manifolds, the first manifold_count of the block of 1 << manifold_class records at manifold_block */
        uint32_t manifold_count;
        uint32_t manifold_class;
        uint32_t manifold_block;
        PoseCache pose_cache;
        SimplexCache simplex_cache;
    };

    /** a free list with stable indices */
    collections::Array<Contact> contacts;
    collections::Array<int32_t> free_indices;
    /** live contacts (contacts.length counts live and free) */
    uint32_t contact_count;
    /** manifold records in blocks of 1 << class, by class; a freed block waits on its class's list */
    collections::Array<ManifoldRecord> manifold_blocks[contacts::MANIFOLD_CLASS_COUNT];
    collections::Array<uint32_t> free_manifold_blocks[contacts::MANIFOLD_CLASS_COUNT];
    /** the triangles of the convex and mesh pairs; a freed one keeps its storage for the next */
    collections::Array<MeshContactCache> mesh_caches;
    collections::Array<int32_t> free_mesh_caches;
    /**
     * a removed body's manifolds, reported at the start of the next step: [body_id_a, body_id_b, sub_shape_id_a,
     * sub_shape_id_b] each
     */
    collections::Array<uint32_t> pending_contact_removed;
    /** incremented at the top of every step; a manifold is fresh this step iff last_processed_frame == frame_stamp */
    uint32_t frame_stamp;
};

namespace contacts {

Contacts create();

/** a contact index and a side (0 = body a's edge, 1 = body b's) packed into one key */
inline int32_t edge_key(int32_t contact_index, int32_t side) { return (contact_index << 1) | side; }
inline int32_t edge_contact(int32_t key) { return key >> 1; }
inline int32_t edge_side(int32_t key) { return key & 1; }

/** reports the removals queued since the last step */
void flush_pending_contact_removed(Contacts &contacts, WorldEvents &events);

/** a new contact for the pair, the bodies in id order, linked into both bodies' lists, its caches invalid and without manifolds */
int32_t create_contact(Contacts &contacts, RigidBody &body_a, RigidBody &body_b);
/** the contact of the pair, or INVALID_CONTACT_KEY */
int32_t find_contact(const Contacts &contacts, const RigidBody &body_a, const RigidBody &body_b);
/**
 * unlinks and frees the contact, out of its island too, its manifolds reported removed to `events` now, or queued for the
 * next step's flush when `queue_events` is set (body removal)
 */
void destroy_contact(Contacts &contacts, Bodies &bodies, Islands &islands, int32_t contact_index, WorldEvents &events, bool queue_events);
/** destroys the contact of the pair, if any; the removals are reported with the next step */
void remove_contact(Contacts &contacts, Bodies &bodies, Islands &islands, const RigidBody &body_a, const RigidBody &body_b, WorldEvents &events);
/** destroys every contact of the body; the removals are reported with the next step */
void purge_body_contacts(Contacts &contacts, Bodies &bodies, Islands &islands, RigidBody &body, WorldEvents &events);

inline ManifoldRecord *manifolds_of(Contacts &contacts, const Contacts::Contact &contact) {
    return contacts.manifold_blocks[contact.manifold_class].data + ((size_t)contact.manifold_block << contact.manifold_class);
}
inline const ManifoldRecord *manifolds_of(const Contacts &contacts, const Contacts::Contact &contact) {
    return contacts.manifold_blocks[contact.manifold_class].data + ((size_t)contact.manifold_block << contact.manifold_class);
}

/** whether the manifold was built into a contact constraint this step */
inline bool is_constrained(const Contacts &contacts, const ManifoldRecord &manifold) {
    return manifold.has_solved && manifold.last_processed_frame == contacts.frame_stamp;
}
/** the contact's manifold between these sub shapes, or null */
ManifoldRecord *find_manifold(Contacts &contacts, Contacts::Contact &contact, SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b);
/**
 * a new manifold after the contact's others, reset, in a larger block when its is full. the pointer holds until the
 * contact's next add_manifold
 */
ManifoldRecord *add_manifold(Contacts &contacts, Contacts::Contact &contact, SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b);
/** removes every manifold of the contact, reported to `events` now, or queued for the next step's flush when `queue_events` is set */
void clear_manifolds(Contacts &contacts, Contacts::Contact &contact, WorldEvents &events, bool queue_events);
/** removes the manifolds the current step did not process, the others keeping their order, each reported removed */
void remove_stale_manifolds(Contacts &contacts, Contacts::Contact &contact, WorldEvents &events);

/** the contact's last narrowphase pose, from the bodies now */
void set_cache(Contacts &contacts, const Bodies &bodies, int32_t contact_index, const RigidBody &body_a, const RigidBody &body_b, bool touching);
/**
 * whether the pair may keep the manifolds of the pose it cached: each body turned under 10 degrees since, and the
 * relative translation plus twice the relative turn across the larger of the moving bodies' extents within the distance
 */
bool can_recycle(const Contacts::PoseCache &cache, const Bodies &bodies, const RigidBody &body_a, const RigidBody &body_b, float recycle_distance);
/** every contact of the body runs the narrowphase next step instead of reusing its cached manifolds, and gjk from scratch: its shape changed */
void invalidate_body_cache(Contacts &contacts, const RigidBody &body);
/** the body's contacts run the narrowphase next step instead of recycling their manifolds */
void invalidate_recycling(Contacts &contacts, const RigidBody &body);
/** every contact runs the narrowphase next step instead of recycling its manifolds */
void invalidate_all_recycling(Contacts &contacts);
/** the contact's convex cache for body a's and b's shapes in that order, emptied when it was made for others */
ConvexPairCache &get_convex_cache(Contacts &contacts, int32_t contact_index, const RigidBody &body_a, const RigidBody &body_b);
/** the contact's mesh contact cache, made on first use */
MeshContactCache &get_mesh_cache(Contacts &contacts, int32_t contact_index);

}  // namespace contacts

TUMBLE_NAMESPACE_END
