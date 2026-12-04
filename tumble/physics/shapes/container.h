#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/physics/collision/convex_manifold.h"
#include "tumble/physics/collision/gjk.h"
#include "tumble/physics/collision/support.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

// the narrowphase of a container shape, the shape a ShapeDef describes by its leaves: the engine collides each leaf near the
// other shape, keeps the leaves a contact touches and their separating axes between steps, removes the contacts internal
// edges would ghost and merges the rest into manifolds. meshes, compounds and user containers all collide here

/** a convex shape's leaves of a container, kept between steps: every leaf within the query bounds, by index, so the container is walked again only once the shape leaves the bounds */
struct LeafCache {
    const Shape *container;
    const Shape *other;
    /** in the container's unscaled space */
    AABox query_bounds;
    bool valid;
    /** the `count` every leaf was given */
    uint32_t leaf_count;
    CachedLeaves leaves;
};

namespace container {

/** how far past the shape's bounds a cache's query reaches, so small motion keeps its leaves */
constexpr float LEAF_CACHE_MARGIN = 0.4f;

/** the box in the container's unscaled space that a box in its scaled space covers; a negative scale component swaps that axis' ends */
AABox divide_box_by_scale(const AABox &box, Vec3f scale);

/** the convex shape's pose against the container's, for colliding the container's triangles with it */
struct LeafFrame {
    /** the container's unscaled space to the shape's, the container's scale folded in */
    Mat4f container_to_shape;
    Mat4f shape_to_world;
    /** the shape's bounds in its own space, grown by the speculative distance */
    AABox shape_bounds;
    /** the shape's bounds in the container's unscaled space, grown by the speculative distance: what its leaves are looked up by */
    AABox container_bounds;
    Vec3f shape_scale;
    /** -1 when the container's scale turns it inside out */
    float scale_sign;
};

void make_frame(LeafFrame &frame, const CollideShapeSettings &settings, const Shape *shape, const Transform &shape_transform,
                const Transform &container_transform);

/** a triangle in the shape's frame, wound as its front faces the shape or, when back faces collide, the way it is seen */
struct OrientedTriangle {
    Float3 corners[3];
    /** bit 0 for the edge from corner 0 to 1, bit 1 from 1 to 2, bit 2 from 2 to 0 */
    uint32_t active_edges;
};

/** the corners of a triangle in the container's unscaled space moved into the shape's frame; false when the triangle's bounds are out of the shape's reach */
inline bool corners_in_reach(const LeafFrame &frame, Vec3f &a, Vec3f &b, Vec3f &c) {
    a = vec3f::transform_mat4(a, frame.container_to_shape);
    b = vec3f::transform_mat4(b, frame.container_to_shape);
    c = vec3f::transform_mat4(c, frame.container_to_shape);
    return aabox::intersects(aabox::from_triangle(a, b, c), frame.shape_bounds);
}

/** the triangle (a, b, c) that `corners_in_reach` accepted, as the convex shape sees it; false when it is behind the shape with no part of the shape reaching round to its front */
bool orient_reached_triangle(OrientedTriangle &out, const LeafFrame &frame, const ConvexGeometry &geometry, Vec3f center,
                             const CollideShapeSettings &settings, Vec3f a, Vec3f b, Vec3f c, uint32_t active_edges);

/**
 * the triangle (a, b, c), in the container's unscaled space, as the convex shape sees it; false when it is out of the
 * shape's reach, or behind it with no part of the shape reaching round to its front. `center` is the shape's centre of mass
 */
bool orient_triangle(OrientedTriangle &out, const LeafFrame &frame, const ConvexGeometry &geometry, Vec3f center,
                     const CollideShapeSettings &settings, Vec3f a, Vec3f b, Vec3f c, uint32_t active_edges);

/** a container's child leaf placed in the world, as compound::child_transform places a child */
void leaf_transform(Transform &out, const Transform &container_transform, const Float3 &position, const Float4 &quaternion);

/**
 * the container's leaves against the other shape as manifolds of the pair, the container shape a when `container_is_a`: each
 * leaf near the other shape collided, internal edges removed by pair::finish, and the contacts of one normal joined
 */
template <bool container_is_a>
void collide_pair_container(PairContext &context, const CollideShapeSettings &settings, const Shape *shape_a,
                            const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, const Shape *shape_b,
                            const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b);

/** convex a against every leaf of container b near it, as hits in a's space: the container's rows in queries that name no override */
void collide_convex_vs_container(CollideShapeCollector &collector, const CollideShapeSettings &settings, const Shape *shape_a,
                                 const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, const Shape *shape_b,
                                 const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b);

/** what sweeping a convex shape against triangles of a container shares: the shape's start in the container's space and its sweep */
struct CastFrame {
    const CastShapeSettings *settings;
    const Shape *shape;
    SubShapeId sub_shape_id;
    Vec3f scale;
    Vec3f container_scale;
    float scale_sign;
    Support support;
    float radius;
    /** the shape's start in the container's space, and its inverse; the container's pose in the world */
    Mat4f shape_in_container;
    Mat4f container_in_shape;
    Mat4f container_in_world;
    /** in the container's scaled space */
    Vec3f displacement;
    Vec3f active_edge_movement_direction;
    /** the shape's swept bounds in the container's unscaled space, grown by the extra radius */
    AABox swept_bounds;
    /** a ray along the sweep from the swept bounds' centre in the container's unscaled space, and the half extents its tests grow bounds by */
    Rayf walk_ray;
    Vec3f half_extents;
    /** the shape's bounds in its own space, grown by what a hit can reach past them, and the sweep in that space */
    AABox shape_bounds;
    Vec3f displacement_in_shape;
};

void make_cast_frame(CastFrame &frame, const CastShapeSettings &settings, const Shape *shape, const SubShapeIdBuilder &sub_shape_id,
                     const Transform &shape_transform, Vec3f displacement, const Transform &container_transform);

/** sweeps the shape against the triangle (a, b, c) of the container, in its unscaled space; a hit is added with the triangle's sub shape id */
void cast_triangle(CastShapeCollector &collector, CastFrame &frame, Vec3f a, Vec3f b, Vec3f c, uint32_t active_edges,
                   SubShapeId triangle_sub_shape_id);

/** convex a swept against the leaves of container b along the sweep of its bounds: the container's rows in casts that name no override */
void cast_convex_vs_container(CastShapeCollector &collector, const CastShapeSettings &settings, const Shape *shape_a,
                              const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, Vec3f displacement_a,
                              const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b);

}  // namespace container

TUMBLE_NAMESPACE_END
