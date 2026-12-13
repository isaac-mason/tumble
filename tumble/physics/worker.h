#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/ccd.h"
#include "tumble/physics/collision/pair_manifold.h"
#include "tumble/physics/constraints/contact_constraints.h"
#include "tumble/physics/events.h"
#include "tumble/physics/filter.h"
#include "tumble/physics/island_links.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/pairs.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct NarrowphaseScratch {
    PairScratch pair;
    /** room for a convex pair's scaled polytopes */
    PolytopeScratch polytopes[2];
    ContactManifold ccd_manifold;
};

struct CollideOutput {
    ContactOutput contacts;
    /** the contacts that made constraints against a sleeping dynamic body */
    collections::Array<int32_t> wake_contacts;
    collections::Array<int32_t> touch_changes;
    /** the manifolds that began and were removed, as the contact end events */
    collections::Array<ContactEndEvent> contact_ends;
    collections::Array<uint32_t> end_slots;
    /** the contacts whose body pair the listener rejected: removed once every worker is done */
    collections::Array<int32_t> rejected_contacts;
};

struct SplitCandidate {
    uint32_t island_id = islands::NONE;
    float sleep_time = 0.0f;
};

struct FinishOutput {
    struct Move {
        uint32_t body_index;
        AABox fat_bounds;
    };
    collections::Array<Move> escaped;
    collections::Array<CCD::Body> ccd_bodies;
    SplitCandidate split_candidate;
    uint32_t num_sleepy = 0;
};

struct CCDHit {
    uint32_t ccd_index;
    uint32_t body_index;
    float fraction;
    float fraction_plus_slop;
    Vec3f normal;
    Vec3f contact_point;
    SubShapeId sub_shape_id_a;
    SubShapeId sub_shape_id_b;
    float penetration;
    uint32_t num_points;
    Float3 points_a[manifold::MAX_CONTACT_POINTS];
    Float3 points_b[manifold::MAX_CONTACT_POINTS];
};

struct PairsOutput {
    /** the keys of the found pairs that need a contact */
    collections::Array<uint64_t> new_keys;
};

struct SweepOutput {
    /** the pairs its range of the sweep emits */
    collections::Array<Pairs::CollidingPair> emitted;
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
