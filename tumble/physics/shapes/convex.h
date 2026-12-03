#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/collision/convex_manifold.h"
#include "tumble/physics/collision/gjk.h"
#include "tumble/physics/shapes/shapes.h"

TUMBLE_NAMESPACE_BEGIN

// the narrowphase entry points every convex shape uses: spheres, capsules and sharp polytopes by their contact manifolds

/** a convex shape as what it collides as, its scale applied */
struct ConvexGeometry {
    /** in the order pairs are collided in: the later kind is shape a */
    enum class Kind : uint8_t { SPHERE = 0, CAPSULE = 1, POLYTOPE = 2 };
    Kind kind;
    /** the distance from the shape's origin to its furthest point, set by get_convex_geometry */
    float reach;
    SphereGeometry sphere;
    CapsuleGeometry capsule;
    const Polytope *polytope;
};

/** room for a scaled polytope */
struct PolytopeScratch {
    Polytope polytope;
    alignas(16) uint8_t bytes[polytope::MAX_BYTES];
};

/** an exposed face of a unit cell: its corners counter clockwise seen from outside, and which of its edges are active */
struct CellFace {
    Float3 corners[4];
    /** bit k for the edge from corner k to corner k + 1 */
    uint32_t active_edges;
    /** 0 to 5: -x, +x, -y, +y, -z, +z */
    uint32_t direction;
};

/** whether the cell at (x, y, z) of a grid of unit cells is solid */
typedef bool (*CellSolidFn)(const void *context, int x, int y, int z);

namespace convex {

/** Triangle/convex results oriented from the convex shape towards the triangle. */
inline void surface_witnesses(Vec3f &on_convex, Vec3f &on_triangle, Vec3f reference, Vec3f normal, float separation, bool on_convex_surface) {
    const float offset = on_convex_surface ? 0.0f : -0.5f * separation;
    on_convex = vec3f::scale_and_add(reference, normal, offset);
    on_triangle = vec3f::scale_and_add(reference, normal, on_convex_surface ? separation : 0.5f * separation);
}


/** the shape's geometry at `scale` through its def, a scaled polytope made in `scratch`; false for a shape that has none */
bool get_convex_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch);

// the built-ins' geometries, for their defs and for a user type that collides as one of them
bool sphere_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch);
bool capsule_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch);
bool box_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch);
bool hull_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch);

/** the manifold of b against a in a's frame, `b_in_a` placing b; `cache` the pair's, null for none */
void collide_geometries(LocalManifold &out, const ConvexGeometry &a, const ConvexGeometry &b, const Mat4f &b_in_a, float speculative_distance,
                        ConvexPairCache *cache);

/**
 * a manifold in a's frame as one hit: its points into world space by `a_in_world`, the deepest as the hit's point and
 * penetration, the shapes' supporting faces when the settings collect them. no hit for an empty manifold or one no deeper
 * than the collector's bound
 */
void add_manifold_hit(CollideShapeCollector &collector, const CollideShapeSettings &settings, const LocalManifold &manifold,
                      const Shape *shape_a, SubShapeId sub_shape_id_a, const Shape *shape_b, SubShapeId sub_shape_id_b,
                      const Mat4f &b_in_a, const Mat4f &a_in_world, Vec3f scale_a, Vec3f scale_b);

/** a convex shape is a single leaf with a single material */
int32_t get_convex_material(const Shape *shape, SubShapeId sub_shape_id);

/** cast ray implementation for convex shapes */
void cast_ray_vs_convex(CastRayCollector &collector, const CastRaySettings &settings, const Rayf &ray,
                        const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform);

/** collide point implementation for convex shapes */
void collide_point_vs_convex(CollidePointCollector &collector, const CollidePointSettings &settings,
                             Vec3f point, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                             const Transform &transform_b);

/**
 * the geometry against a triangle in the geometry's frame, vertices counter clockwise seen from the front: the normal from
 * the triangle to the geometry, nothing for a geometry behind it. a contact on an edge or vertex not in `active_edges` (bit
 * 0 v0-v1, bit 1 v1-v2, bit 2 v2-v0) is made against the triangle's face alone, so a ridge between coplanar triangles
 * does not catch
 */
void collide_geometry_and_triangle(LocalManifold &out, const ConvexGeometry &geometry, const Float3 *triangle, uint32_t active_edges,
                                   float speculative_distance, SatCache *cache);

/** a plane, (normal, offset) in the geometry's frame, against the geometry: the plane's normal */
void collide_geometry_and_plane(LocalManifold &out, const ConvexGeometry &geometry, Float4 plane, float speculative_distance);

/**
 * a manifold whose normal points from b to a, a triangle's or a plane's, as a hit of shape a against b: the normal
 * reversed, the points into world space by `a_in_world`, `face_b` (world space) as b's face when the settings collect
 * faces
 */
void add_reversed_hit(CollideShapeCollector &collector, const CollideShapeSettings &settings, const LocalManifold &manifold,
                      const Shape *shape_a, SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b, const Mat4f &a_in_world, Vec3f scale_a,
                      const SupportingFace *face_b, uint32_t primitive = 0);

/** Submit a cell face as one discrete contact while retaining the generating triangle of each witness. */
void add_cell_face_hit(CollideShapeCollector &collector, const CollideShapeSettings &settings, const LocalManifold (&manifolds)[2],
                       const Shape *shape_a, SubShapeId leaf_a, const Float3 (&triangles)[6], SubShapeId face_id,
                       const Mat4f &a_in_world, Vec3f scale_a);

/**
 * a triangle manifold from collide_geometry_and_triangle as a hit of shape a against the triangle, b: the normal reversed
 * to point from a to b, the points into world space by `a_in_world`, the triangle as b's face when the settings collect
 * faces
 */
void add_triangle_hit(CollideShapeCollector &collector, const CollideShapeSettings &settings, const LocalManifold &manifold,
                      const Shape *shape_a, SubShapeId sub_shape_id_a, const Float3 *triangle, SubShapeId sub_shape_id_b,
                      const Mat4f &a_in_world, Vec3f scale_a, uint32_t primitive = UINT32_MAX);

/**
 * the faces of the solid cell at (x, y, z), spanning [x, x + 1) on each axis, that no solid cell covers, into `out` (room
 * for 6): an edge is active only where the surface folds outward there, so the seam between coplanar faces of two cells
 * and the inside corner between a floor and a wall do not catch
 */
uint32_t exposed_cell_faces(CellFace *out, int x, int y, int z, CellSolidFn solid, const void *context);

/**
 * the geometry against a cell face, its corners in the geometry's frame, as the face's two triangles: their manifolds
 * into `out`, the second triangle's corners into `triangles` (three per triangle) for add_triangle_hit
 */
void collide_geometry_and_cell_face(LocalManifold out[2], Float3 triangles[6], const ConvexGeometry &geometry, const Float3 corners[4],
                                    uint32_t active_edges, float speculative_distance);

/** world-space entry point for convex vs convex collision: moves b into a's local space and delegates to the local function. */
void collide_convex_vs_convex(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                              const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                              const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b);

/**
 * a convex pair's manifold in a's frame, from the pair's `cache` and leaving this query in it, scaled polytopes made in
 * `scratch`: no points, untested, when the shapes' reaches are further apart than the speculative distance; false when
 * either shape has no convex geometry
 */
bool collide_convex_pair(LocalManifold &out, const Shape *shape_a, const Transform &transform_a, const Shape *shape_b,
                         const Transform &transform_b, float speculative_distance, ConvexPairCache &cache, PolytopeScratch scratch[2]);

/** convex a against convex b as a manifold of the pair, from the context's cache when it has one */
void collide_pair_convex_vs_convex(PairContext &context, const CollideShapeSettings &settings, const Shape *shape_a,
                                   const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, const Shape *shape_b,
                                   const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b);

/**
 * convex vs convex in a's local space: `transform_b_in_a` places b relative to a, both rotation + translation only. the
 * query starts from `cache` and leaves itself there when it is given.
 */
void collide_convex_vs_convex_local(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                                    const Shape *shape_a, SubShapeId sub_shape_id_a, const Shape *shape_b,
                                    SubShapeId sub_shape_id_b, const Mat4f &transform_b_in_a, const Mat4f &transform_a_in_world,
                                    Vec3f scale_a, Vec3f scale_b, ConvexPairCache *cache = nullptr);

/** world-space entry point for sweeping convex a by `displacement_a` against convex b: moves a into b's local space. */
void cast_convex_vs_convex(CastShapeCollector &collector, const CastShapeSettings &settings, const Shape *shape_a,
                           const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, Vec3f displacement_a,
                           const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b);

/** the sweep in b's local space: `cast_transform` is a's start in b's space, `target_transform` b's world transform. */
void cast_convex_vs_convex_local(CastShapeCollector &collector, const CastShapeSettings &settings,
                                 const Shape *shape_a, SubShapeId sub_shape_id_a, const Shape *shape_b,
                                 SubShapeId sub_shape_id_b, const Mat4f &cast_transform, Vec3f scale_a,
                                 Vec3f displacement_in_b, Vec3f scale_b, const Mat4f &target_transform);

}  // namespace convex

TUMBLE_NAMESPACE_END
