#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/ccd.h"
#include "tumble/physics/collision/pair_manifold.h"
#include "tumble/physics/constraints/contact_constraints.h"
#include "tumble/physics/events.h"
#include "tumble/physics/filter.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/pairs.h"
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

/** a body whose finish touches the broadphase: one that left its fat box, or one that became a ccd body and takes the next of the ccd_moves */
struct FinishMove {
    uint32_t body_index;
    bool ccd;
};

/** a ccd body found while finishing the positions, and the rotation it takes now, its translation left to the ccd */
struct CCDMove {
    CCD::Body body;
    Quatf rotated;
};

struct FinishOutput {
    collections::Array<FinishMove> moves;
    collections::Array<CCDMove> ccd_moves;
    /** the islands of bodies ready to sleep that may have come apart, listed once per body */
    collections::Array<uint32_t> split_candidates;
    uint32_t num_sleepy = 0;
};

/** a ccd body's earliest hit, its manifold clipped, to become a contact once every body is swept */
struct CCDHit {
    uint32_t ccd_index;
    Vec3f contact_point;
    ContactManifold manifold;
};

struct PairsOutput {
    /** the pairs found by the walk it ran last, until the keys of those that need a contact are made */
    collections::Array<uint32_t> found;
    /** the keys of the found pairs that need a contact */
    collections::Array<uint64_t> new_keys;
};

struct SweepOutput {
    /** the pairs its range of the sweep emits */
    collections::Array<Pairs::CollidingPair> emitted;
    /** the contact slots of its range that the sweep acts on, with the action above bit 29 */
    collections::Array<uint32_t> actions;
};

/** what one worker of the collide, the finish, the ccd sweep and the pair finding writes besides the bodies and contacts it owns */
struct WorkerContext {
    NarrowphaseScratch narrowphase;
    PairsOutput pairs;
    collections::Array<CCDHit> ccd_hits;
    Filter ccd_filter;
};

template <typename T>
struct BlockOutputs {
    T serial;
    collections::Array<T> blocks;
};

TUMBLE_NAMESPACE_END
