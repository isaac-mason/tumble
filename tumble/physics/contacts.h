#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/constraints/contact_constraint.h"
#include "tumble/physics/events.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/pairs.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

// a world's contacts, each in its pair record's doubly linked chain, with the manifold it was last solved with for warm starting

namespace contacts {

/** the end of a pair's contact chain, and a freed contact's index */
constexpr int32_t INVALID_CONTACT_KEY = -1;
/** a contact not yet given a graph colour */
constexpr uint32_t NO_COLOUR = ~0u;

}
struct Contacts {
      // namespace contacts

    enum CachedManifoldFlags : uint32_t {
        MANIFOLD_FLAG_NONE = 0,
        /** matched and reused from the step before */
        MANIFOLD_FLAG_CONTACT_PERSISTED = 1u << 0,
        /** made by ccd */
        MANIFOLD_FLAG_CCD_CONTACT = 1u << 1,
    };

    /** a point with the normal impulse that built up on it, for warm starting */
    struct CachedContactPoint {
        /** in body a's local centre of mass space */
        Float3 position_1;
        /** in body b's local centre of mass space */
        Float3 position_2;
        /** world oriented, relative to body a's centre of mass at the last narrowphase */
        Float3 anchor_a;
        /** world oriented, relative to body b's centre of mass at the last narrowphase */
        Float3 anchor_b;
        float normal_lambda;
    };

    /** the manifold a contact was last solved with: read at the start of a step, written once it is solved */
    struct CachedManifold {
        /** in body b's local space */
        Float3 contact_normal;
        uint32_t num_contact_points;
        CachedContactPoint contact_points[manifold::MAX_CONTACT_POINTS];
        /** the manifold's friction impulses, for warm starting */
        Float3 friction_impulse;
        float angular_friction_lambda;
        /** CachedManifoldFlags */
        uint32_t flags;
    };

    struct Contact {
        /** index in Contacts::contacts when live, contacts::INVALID_CONTACT_KEY when freed */
        int32_t contact_index;
        /** a's id is at most b's: a consistent order per pair */
        BodyId body_id_a;
        BodyId body_id_b;
        uint32_t body_index_a;
        uint32_t body_index_b;
        SubShapeId sub_shape_id_a;
        SubShapeId sub_shape_id_b;
        /** Contacts::frame_stamp of the last step that processed this contact; 0 at first */
        uint32_t last_processed_frame;
        /** the graph colour its constraint was solved in, kept while still free for both bodies; NO_COLOUR for none */
        uint32_t colour;
        /** the owning pair record, INVALID_PAIR_KEY when freed */
        int32_t pair_record;
        /** the chain through the owning pair's contacts, contacts::INVALID_CONTACT_KEY at the ends */
        int32_t prev_in_pair;
        int32_t next_in_pair;
        /** the combined materials of its last narrowphase, which a recycled step solves with */
        float combined_friction;
        float combined_restitution;
        CachedManifold manifold;
        /** whether solved holds the constraint of the contact's last solve */
        bool has_solved;
        /** the constraint the contact was last solved with, which a recycled step solves again with its separations updated */
        ContactConstraint solved;
    };

    /** every contact, live or freed */
    collections::Array<Contact> contacts;
    collections::Array<int32_t> free_indices;
    /**
     * a removed body's contacts, reported at the start of the next step: [body_id_a, body_id_b, sub_shape_id_a,
     * sub_shape_id_b] each
     */
    collections::Array<uint32_t> pending_contact_removed;
    /** incremented at the top of every step; a contact is fresh this step iff last_processed_frame == frame_stamp */
    uint32_t frame_stamp;
};

namespace contacts {

Contacts create();

/** reports the removals queued since the last step */
void flush_pending_contact_removed(Contacts &contacts, WorldEvents &events);


/**
 * a contact under the pair record, linked at the head of its chain, from the pool or new. the pointer is into
 * Contacts::contacts and holds until the next create.
 */
Contacts::Contact *create_contact(Contacts &contacts, Pairs &pairs, int32_t record, const RigidBody &body_a,
                        const RigidBody &body_b, SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b);
/** unlinks the contact from its pair, frees it and reports it removed */
void destroy_contact(Contacts &contacts, Pairs &pairs, Contacts::Contact &contact, WorldEvents &events);
/** destroys every contact of the pair; `queue_events` defers the removal reports to the next step's flush */
void destroy_pair_chain(Contacts &contacts, Pairs &pairs, int32_t record, WorldEvents &events, bool queue_events);
/** destroys the pair's contacts the current step did not touch */
void destroy_stale_contacts_in_pair(Contacts &contacts, Pairs &pairs, int32_t record, WorldEvents &events);
/** the pair's contact between these sub shapes, or null */
Contacts::Contact *find_contact_in_pair(Contacts &contacts, const Pairs &pairs, int32_t record, SubShapeId sub_shape_id_a,
                              SubShapeId sub_shape_id_b);

}  // namespace contacts

TUMBLE_NAMESPACE_END
