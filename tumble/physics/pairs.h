#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/broadphase/broadphase.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/events.h"
#include "tumble/physics/layers.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct Constraints;

// the persistent overlapping pairs: the move set's discovery of them and the sweep that keeps them, over the world's contacts

struct Pairs {
    /** this step's narrowphase input: the more active body first, and the contact */
    struct CollidingPair {
        uint32_t body_index_a;
        uint32_t body_index_b;
        int32_t contact_index;
    };

    collections::Array<CollidingPair> colliding_pairs;
    /** the current sweep's; a contact it has visited has it as its sweep_stamp */
    uint32_t sweep_stamp;
    uint32_t pair_discovery_stamp;
    collections::Array<uint32_t> found_pairs;
    collections::Array<uint64_t> new_pair_keys;
    collections::Array<uint64_t> new_pair_scratch;
    /** the move set: bodies whose fat leaf changed, awaiting pair discovery; deduped by the body's in_move_set */
    collections::Array<uint32_t> moved;
    /** whether find_colliding_pairs ran this step (the step clears it): the step's later pair finding is find_woken_body_pairs */
    bool swept;
    /** how far into the active list this step's pairs are found: bodies woken past it still need theirs */
    uint32_t active_read_index;
    /** the colliding pairs before it have run the narrowphase this step */
    uint32_t narrowphase_index;
};

namespace pairs {

Pairs create();

/** adds a body to the move set once, so the next find_colliding_pairs discovers its pairs */
void mark_moved(Pairs &pairs, RigidBody &body);

/**
 * the move set queries the trees with its fat leaves expanded by the speculative distance and makes contacts for the new pairs,
 * none for bodies a constraint keeps apart; then every live contact whose bodies still overlap is emitted to colliding_pairs. the contacts it drops, and the ones it
 * keeps but does not emit, lose their manifolds
 */
void find_colliding_pairs(Pairs &pairs, Contacts &contacts, Broadphase &broadphase, const Layers &layers,
                          Bodies &bodies, const Constraints &constraints, float speculative_contact_distance, WorldEvents &events);

/**
 * after find_colliding_pairs, the pairs of the bodies a contact woke since, appended to colliding_pairs: each such body's contacts that pass the sweep's overlap tests and that it reports (the other body
 * asleep, or woken after it). a contact that no longer overlaps is left for the next sweep to destroy
 */
void find_woken_body_pairs(Pairs &pairs, const Contacts &contacts, const Layers &layers, Bodies &bodies, float speculative_contact_distance);

}  // namespace pairs

TUMBLE_NAMESPACE_END
