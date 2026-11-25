#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/collision/collide_shape_vs_shape.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

/**
 * the wrapper: `collector` is the CUSTOM collide collector a query hands to the shapes (its context points back
 * here); `chained` is the collector the kept hits go to. one wrapper serves a whole query: `set` before each
 * body, `flush` after it, `reset` between queries.
 */
struct InternalEdgeRemovingCollector {
    // a collide collector that wraps another and drops the ghost contacts a convex shape gets from a mesh's or compound's
    // internal edges: face contacts go through at once, edge and vertex contacts wait for flush, where the deepest contacts
    // void the features of their faces so a shallower contact on a voided edge is dropped

    /** a vertex a deeper contact has claimed, in world space, for one sub shape of the convex side */
    struct VoidedFeature {
        Vec3f feature;
        SubShapeId sub_shape_id;
    };

    // what a collision usually needs is kept inside the wrapper, as jolt's: a wrapper on the stack touches the heap
    // only for a collision past these, and one that lives on (the world's) keeps what it grew to. a hit is ~2 KB with
    // its two faces, so the delayed hits are some 35 KB
    static constexpr uint32_t LOCAL_VOIDED_FEATURES = 128;
    static constexpr uint32_t LOCAL_DELAYED_RESULTS = 16;

    CollideShapeCollector collector;
    CollideShapeCollector *chained;
    collections::LocalArray<VoidedFeature, LOCAL_VOIDED_FEATURES> voided_features;
    collections::LocalArray<CollideShapeHit, LOCAL_DELAYED_RESULTS> delayed_results;
    /** flush's order over the delayed hits, deepest first: indices, so the hits themselves are not moved */
    collections::LocalArray<uint32_t, LOCAL_DELAYED_RESULTS> delayed_order;
    /** max squared distance to consider a vertex to be the same as another vertex, used to determine if a feature is voided */
    float vertex_tolerance_sq;
};

namespace internal_edge_removing {

/** the wrapper with no chained collector yet */
InternalEdgeRemovingCollector create();

/** points the wrapper at the collector the kept hits go to, taking its bound and body, with the vertex tolerance; drops any held state */
void set(InternalEdgeRemovingCollector &wrapper, CollideShapeCollector &chained, float vertex_tolerance_sq);
/** forwards the delayed hits that survive voiding, deepest first, then clears them for the next body */
void flush(InternalEdgeRemovingCollector &wrapper);
/** drops delayed hits and voided features, unbounds the collector and resets the chained collector */
void reset(InternalEdgeRemovingCollector &wrapper);

}  // namespace internal_edge_removing

TUMBLE_NAMESPACE_END
