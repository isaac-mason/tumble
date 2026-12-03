#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/aabox.h"
#include "tumble/physics/collision/convex_manifold.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

// a static mesh, its triangles built into a Data it owns; queries come into its unscaled space for the bvh
// and scale the triangles they test

struct TriangleMeshShape : Shape {
    /** bvh split strategies */
    enum class BvhSplitStrategy : uint32_t {
        /**
         * split at midpoint of center bounds.
         * - fast: O(n) with simple min/max computation
         * - good balance for most geometries
         */
        CENTER = 0,

        /**
         * split at arithmetic mean of centers.
         * - fast: O(n) iteration to compute mean
         * - can create unbalanced splits on skewed distributions
         */
        AVERAGE = 1,

        /**
         * surface area heuristic with binning.
         * - slow: O(n) with high constant factor (binning + cost evaluation)
         * - best quality: optimal expected query cost
         * - use for static meshes queried many times
         */
        SAH = 2,
    };

    struct Triangle;
    struct Data;

    static constexpr ShapeType TYPE = ShapeType::TRIANGLE_MESH;
    Data *data;
};

/** settings for building a triangle mesh */
/** a triangle near a convex shape and the separating axis the pair last had with it */
struct TriangleCache {
    uint32_t triangle_index;
    SatCache sat;
};

/**
 * a convex shape's triangles of a mesh, kept between steps: every triangle within the query bounds, by index, so the
 * bvh is walked again only once the shape leaves the bounds
 */
struct MeshContactCache {
    const Shape *convex;
    const Shape *mesh;
    /** in the mesh's unscaled space */
    AABox query_bounds;
    bool valid;
    collections::Array<TriangleCache> triangles;
};

struct TriangleMeshShapeSettings {
    /** flat input positions xyz; read during build only */
    const float *positions = nullptr;
    /** the number of vertices, a third of the floats in positions */
    uint32_t num_positions = 0;
    /** three vertex indices per triangle, counter clockwise seen from the front */
    const uint32_t *indices = nullptr;
    uint32_t num_indices = 0;
    /** optional per-triangle material ids, one per triangle (num_indices / 3); null gives -1 (no material) for all */
    const int32_t *material_ids = nullptr;
    /** a triangle is considered degenerate if |cross product| < this value */
    float degenerate_tolerance = 1e-6f;
    TriangleMeshShape::BvhSplitStrategy bvh_split_strategy = TriangleMeshShape::BvhSplitStrategy::CENTER;
    /** maximum triangles per leaf node in the bvh */
    uint32_t bvh_max_leaf_tris = 8;
    /**
     * cosine threshold for active edge determination: a convex edge whose cos(dihedral angle) is
     * below this is active. concave edges are never active; a negative value keeps every edge active.
     */
    float active_edge_cos_threshold_angle = 0.996195f;  // cos(5 degrees)
};

namespace triangle_mesh {

/** a shape over the mesh of the triangles, which it builds */
Shape *create(const TriangleMeshShapeSettings &settings);
/** the bounds from the bvh root */
void update(Shape *shape);

/** triangle meshes are static collision geometry: zero mass, unit inertia */
void compute_mass_properties(MassProperties &out, const Shape *shape);
/** the normal of the triangle the sub shape id names */
void get_surface_normal(SurfaceNormalResult &io, const Shape *shape, SubShapeId sub_shape_id);
/** the triangle the sub shape id names, its winding reversed under an inside-out scale */
void get_supporting_face(SupportingFaceResult &io, Vec3f direction, const Shape *shape, SubShapeId sub_shape_id);
/** the triangle's */
int32_t get_material(const Shape *shape, SubShapeId sub_shape_id);

void cast_ray_vs_triangle_mesh(CastRayCollector &collector, const CastRaySettings &settings, const Rayf &ray,
                               const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform);

/** inside when a ray from the point up through the mesh crosses an odd number of triangles */
void collide_point_vs_triangle_mesh(CollidePointCollector &collector, const CollidePointSettings &settings,
                                    Vec3f point, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                                    const Transform &transform_b);

/** sweeps convex a against the mesh's triangles, front to back along the bvh */
void cast_convex_vs_triangle_mesh(CastShapeCollector &collector, const CastShapeSettings &settings,
                                  const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                  Vec3f displacement_a, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                                  const Transform &transform_b);

/** convex a against every triangle the bvh puts near it, by triangle manifolds, in a's local space */
void collide_convex_vs_triangle_mesh(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                                     const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                     const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b);

/**
 * the convex shape and the mesh as manifolds of the pair, the mesh shape a when `mesh_is_a`: each triangle near the
 * convex shape collided, the contacts a flat edge would ghost left out, and the rest joined by normal
 */
template <bool mesh_is_a>
void collide_pair_convex_vs_triangle_mesh(PairContext &context, const CollideShapeSettings &settings, const Shape *shape_a,
                                          const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, const Shape *shape_b,
                                          const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b);


/** sweeps sphere a against the triangles by direct tests: the start overlap, the face, then the edges and vertices */
void cast_sphere_vs_triangle_mesh(CastShapeCollector &collector, const CastShapeSettings &settings,
                                  const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                  Vec3f displacement_a, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                                  const Transform &transform_b);

ShapeDef def();

}  // namespace triangle_mesh

TUMBLE_NAMESPACE_END
