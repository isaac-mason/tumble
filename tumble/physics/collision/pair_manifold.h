#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/types.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/collision/convex_manifold.h"
#include "tumble/physics/collision/collide_shape_vs_shape.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct ConvexPairCache;
struct LocalManifold;
struct LeafCache;
struct PolytopeScratch;
struct Shape;

// what the narrowphase of one body pair finds: manifolds of points on each body's surface, from the pair's base and
// oriented in the world, which the contact then commits, matches to its last step's manifolds and solves

struct PairPoint {
    Float3 on_a;
    Float3 on_b;
    /** the shape features that made the point, stable while they touch */
    uint32_t feature;
    /** the triangle or part the point lies on, UINT32_MAX for none */
    uint32_t primitive;
};

struct PairManifold {
    /** unit, world space, from a to b */
    Float3 normal;
    uint32_t first_point;
    uint32_t point_count;
    SubShapeId sub_shape_id_a;
    SubShapeId sub_shape_id_b;
    /** made of several parts of one normal: the contact matches it to its last step's by normal, not by sub shape ids */
    bool merged;
};

/** a triangle's or a hit's points before parts of one normal join into a manifold */
struct PairPart {
    Float3 normal;
    /** a second normal parts must share to join: a triangle's own */
    Float3 reference_normal;
    uint32_t first_point;
    uint32_t point_count;
    SubShapeId sub_shape_id_a;
    SubShapeId sub_shape_id_b;
    /** joins the parts of its normal when the context merges, else only those of its own sub shape ids */
    bool by_normal;
};

/** what a surface part's contact needs for internal edge removal: a triangle's or a child shape's supporting face */
struct PairFace {
    /** where the face's vertices start in the scratch's face vertices, in the pair's frame */
    uint32_t first_vertex;
    /** under three, or a face with no area, has no internal edges */
    uint32_t vertex_count;
    /** the deepest point on the surface */
    Float3 contact;
    /** the colliding side's sub shape id */
    SubShapeId convex_sub_shape_id;
    /** the deepest separation of the part's points */
    float separation;
    /** the cosine of the face's normal and the manifold's */
    float normal_cos;
};

/** a face vertex that a deeper contact has claimed, for one sub shape of the colliding side */
struct PairVoidedFeature {
    Float3 vertex;
    SubShapeId convex_sub_shape_id;
};

/** a triangle leaf of a container near a shape as the container gave it, in the container's unscaled space, with the separating axis the pair last had with it */
struct CachedTriangle {
    Float3 corners[3];
    SatCache sat;
    /** the leaf index in the low 29 bits, the active edges above them */
    uint32_t index_and_edges;
};

constexpr uint32_t CACHED_TRIANGLE_INDEX_BITS = 29;
inline uint32_t leaf_index(const CachedTriangle &leaf) { return leaf.index_and_edges & ((1u << CACHED_TRIANGLE_INDEX_BITS) - 1); }
inline uint32_t leaf_active_edges(const CachedTriangle &leaf) { return leaf.index_and_edges >> CACHED_TRIANGLE_INDEX_BITS; }

/** a quad leaf (a separating axis for each of its two triangles) or a child shape leaf, kept as a CachedTriangle is */
struct CachedWideLeaf {
    struct Placement {
        Float3 position;
        Float4 quaternion;
    };
    const Shape *shape;
    uint32_t index;
    /** a ShapeLeaf::Kind */
    uint8_t kind;
    uint8_t active_edges;
    union {
        /** a quad's four corners */
        Float3 corners[4];
        /** where a child shape sits in the container */
        Placement placement;
    };
    SatCache sat[2];
};

inline uint32_t leaf_index(const CachedWideLeaf &leaf) { return leaf.index; }

/** the leaves of a container near a shape, by index within each kind; every leaf of a container has the same `count` of leaves among which its index is a sub shape id level */
struct CachedLeaves {
    collections::Array<CachedTriangle> triangles;
    collections::Array<CachedWideLeaf> wide;
};

/** a leaf's index and the axes it had, held while its cache is rebuilt */
struct RememberedAxes {
    uint32_t index;
    SatCache sat[2];
};

/** one step's room for a pair's narrowphase, kept between pairs so a step allocates nothing once it has grown */
struct PairScratch {
    collections::Array<PairPoint> points;
    collections::Array<PairManifold> manifolds;
    collections::Array<PairPart> parts;
    /** the leaves of the containers being walked without a cache, each walk's after the walks it is inside of */
    CachedLeaves leaf_walk;
    /** a leaf cache's axes while it is rebuilt */
    collections::Array<RememberedAxes> remembered;
    /** the face of each part of a container's, by index, until `finish` makes the parts into manifolds */
    collections::Array<PairFace> faces;
    collections::Array<Float3> face_vertices;
    /** where each container pair's parts end, which merge among themselves */
    collections::Array<uint32_t> group_ends;
    collections::Array<PairVoidedFeature> voided;
    /** the parts that take part in the manifolds, by index */
    collections::Array<uint32_t> accepted;
    collections::Array<uint32_t> delayed;
    collections::Array<uint32_t> kept;
    collections::Array<uint32_t> membership;
    collections::Array<PairPart> clusters;
    collections::Array<uint32_t> cluster_sizes;
};

/** which side of a pair is a container's child shape, whose supporting face takes part in internal edge removal */
enum class PairSurface : uint8_t { NONE, A, B };

/** the state one pair's narrowphase runs in, passed down through the shapes' pair functions */
struct PairContext {
    PairScratch *scratch;
    /** body a's origin: every point is relative to it */
    Vec3f base;
    /** the pair's caches, for the pair of the bodies' own shapes: null for the pairs of a container's leaves, which keep theirs in the leaf cache */
    ConvexPairCache *convex_cache;
    LeafCache *leaf_cache;
    PolytopeScratch *polytopes;
    PairSurface surface;
    /** parts of a normal join into one manifold */
    bool merge;
    /** normals closer than this cosine are one manifold's */
    float merge_cos;
};

namespace pair {

PairContext create(PairScratch &scratch, Vec3f base);
void clear(PairScratch &scratch);

/**
 * a manifold of `points`, relative to the context's base (body a's origin) with the shapes' features as their feature ids,
 * matched to the last step's by sub shape ids and feature ids; `normal` is unit, in the world, from a to b. cut to four points
 * when there are more
 */
void add_manifold(PairContext &context, Vec3f normal, const PairPoint *points, uint32_t count, SubShapeId sub_shape_id_a,
                  SubShapeId sub_shape_id_b);

/** a manifold of the points from `first_point`, made of the pair's convex shapes: matched by its sub shape ids */
void add_manifold(PairScratch &scratch, Vec3f normal, uint32_t first_point, uint32_t point_count, SubShapeId sub_shape_id_a,
                  SubShapeId sub_shape_id_b);

/**
 * a convex pair's manifold, in a's frame, as a manifold of the pair: its points the midpoints between the surfaces,
 * `a_in_world` taking them out of a's frame
 */
void add_midpoint_manifold(PairContext &context, const LocalManifold &local, const Mat4f &a_in_world, SubShapeId sub_shape_id_a,
                           SubShapeId sub_shape_id_b);

/**
 * a convex pair's manifold as a part of a container's, the context's surface side being the container's child `surface_shape`
 * at `surface_transform`: its supporting face is the part's face, and the part joins no other
 */
void add_child_part(PairContext &context, const LocalManifold &local, const Mat4f &a_in_world, SubShapeId sub_shape_id_a,
                    SubShapeId sub_shape_id_b, const Shape *surface_shape, SubShapeId surface_sub_shape_id,
                    const Transform &surface_transform);

/**
 * the points of a manifold of a convex shape against a triangle or a plane, whose normal runs from that surface to the
 * convex shape, appended to the pair's points and returned as a part. `convex_is_a` says which side the convex shape is; the part's
 * normal then runs from a to b
 */
PairPart add_surface_part(PairContext &context, const LocalManifold &local, const Mat4f &convex_in_world, bool convex_is_a,
                          uint32_t primitive);

/**
 * the container pairs' parts made into manifolds, each pair's among themselves, after internal edge removal: contacts that
 * touch a triangle's face stand, then contacts on an edge or vertex deepest first, each dropped when the vertex or edge it
 * touches was claimed by a contact of the same convex shape's before, across all the container pairs of the body pair
 */
void finish(PairContext &context);

/** the part as a manifold of its own, matched by its sub shape ids */
void add_single_part(PairContext &context, const PairPart &part);

/**
 * the parts, by index, made into manifolds: those of one normal together when the context merges, else those of one pair of
 * sub shape ids together
 */
void add_parts(PairContext &context, const uint32_t *order, uint32_t count);

/**
 * cuts the points to at most four, as box3d's cluster reduction does: the two farthest apart in the plane of `plane_normal`, then
 * the two that add the most area, a tie going to the deeper; `normal` is the manifold's, which the separations are along
 */
void reduce_points(PairPoint *points, uint32_t &count, Vec3f normal, Vec3f plane_normal);

}  // namespace pair

typedef void (*CollidePairFn)(PairContext &context, const CollideShapeSettings &settings, const Shape *shape_a,
                              const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, const Shape *shape_b,
                              const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b);

TUMBLE_NAMESPACE_END
