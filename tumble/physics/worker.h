#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/collision/pair_manifold.h"
#include "tumble/physics/constraints/contact_constraints.h"
#include "tumble/physics/events.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct NarrowphaseScratch {
    PairScratch pair;
    /** room for a convex pair's scaled polytopes */
    PolytopeScratch polytopes[2];
    /** a ccd hit's manifold, and the same turned to the order of its contact's bodies */
    ContactManifold ccd_manifold;
    ContactManifold ccd_swapped;
};

/**
 * what one worker's pairs of the collide made besides the contacts' own manifolds, each in the order made. the workers'
 * outputs concatenated in worker order are the world's, as a single worker would have made them
 */
struct CollideOutput {
    ContactOutput contacts;
    /** the contacts that made constraints against a sleeping dynamic body */
    collections::Array<int32_t> wake_contacts;
    /** the contacts between dynamic bodies that began or stopped making constraints: the index shifted left once, with the new state in bit 0 */
    collections::Array<int32_t> touch_changes;
    /** the manifolds that began and were removed, as the contact end events */
    collections::Array<ContactEndEvent> contact_ends;
    /** the contacts whose body pair the listener rejected: removed once every worker is done */
    collections::Array<int32_t> rejected_contacts;
};

/** what one worker of the collide and the ccd sweep writes besides the contacts it owns */
struct WorkerContext {
    NarrowphaseScratch narrowphase;
    CollideOutput output;
};

TUMBLE_NAMESPACE_END
