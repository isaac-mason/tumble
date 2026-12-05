#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/collision/pair_manifold.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/shapes/convex.h"

TUMBLE_NAMESPACE_BEGIN

struct NarrowphaseScratch {
    PairScratch pair;
    /** room for a convex pair's scaled polytopes */
    PolytopeScratch polytopes[2];
    /** a ccd hit's manifold, and the same turned to the order of its contact's bodies */
    ContactManifold ccd_manifold;
    ContactManifold ccd_swapped;
};

/** what one worker of the collide and the ccd sweep writes besides the contacts it owns */
struct WorkerContext {
    NarrowphaseScratch narrowphase;
};

TUMBLE_NAMESPACE_END
