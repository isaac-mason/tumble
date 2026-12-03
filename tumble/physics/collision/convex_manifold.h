#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/collision/gjk.h"
#include "tumble/physics/collision/polytope.h"

TUMBLE_NAMESPACE_BEGIN

// contact manifolds between spheres, capsules, sharp polytopes and triangles, by closest points and separating axes, in
// shape a's frame: each point the midpoint between the surfaces, its separation negative when they overlap

namespace convex_manifold {

constexpr uint32_t MAX_POINTS = 4;
/** a triangle face clipped by a polytope face keeps up to this many points, for the caller to reduce */
constexpr uint32_t MAX_TRIANGLE_POINTS = 16;
constexpr float LINEAR_SLOP = 0.005f;

enum class Axis : uint8_t {
    INVALID = 0,
    FACE_A = 1,
    FACE_B = 2,
    EDGE_PAIR = 3,
    /** a triangle the polytope is behind */
    BACK_SIDE = 4,
};

/** which part of a triangle a manifold's normal comes from */
enum class TriangleFeature : uint8_t {
    NONE = 0,
    VERTEX_1,
    VERTEX_2,
    VERTEX_3,
    EDGE_1,
    EDGE_2,
    EDGE_3,
    FACE,
    /** the polytope's face, which may lean on any of the triangle */
    POLYTOPE_FACE,
};

}  // namespace convex_manifold

/** the last separating axis of a polytope pair, for the next query to try first */
struct SatCache {
    float separation;
    convex_manifold::Axis type;
    uint8_t hit;
    uint16_t index_a;
    uint16_t index_b;
};

/** what a body pair keeps between queries: the separating axis of polytopes, the closest points of a polytope and a sphere or capsule */
struct ConvexPairCache {
    SatCache sat;
    GjkCache gjk;
};

struct ManifoldPoint {
    Float3 point;
    float separation;
    /** the features that made the point, stable while they touch */
    uint32_t feature_id;
};

struct LocalManifold {
    /** from a to b, unit */
    Float3 normal;
    uint32_t count;
    convex_manifold::TriangleFeature triangle_feature;
    /** Triangle clipping can emit the witness on the convex shape (side B). */
    bool points_on_b = false;
    ManifoldPoint points[convex_manifold::MAX_TRIANGLE_POINTS];
};

struct SphereGeometry {
    Float3 center;
    float radius;
};

struct CapsuleGeometry {
    Float3 center1;
    Float3 center2;
    float radius;
};

namespace convex_manifold {

inline SatCache create_sat_cache() { return {0.0f, Axis::INVALID, 0, 0, 0}; }

inline ConvexPairCache create_pair_cache() { return {create_sat_cache(), gjk::create_cache()}; }

// b is placed in a's frame by `b_in_a`, rotation and translation only; no points when the shapes are further apart than
// `speculative_distance`

void collide_spheres(LocalManifold &out, const SphereGeometry &a, const SphereGeometry &b, const Mat4f &b_in_a,
                     float speculative_distance);
void collide_capsule_and_sphere(LocalManifold &out, const CapsuleGeometry &a, const SphereGeometry &b, const Mat4f &b_in_a,
                                float speculative_distance);
void collide_capsules(LocalManifold &out, const CapsuleGeometry &a, const CapsuleGeometry &b, const Mat4f &b_in_a,
                      float speculative_distance);
/** `cache` is the pair's last closest points, null for none */
void collide_polytope_and_sphere(LocalManifold &out, const Polytope &a, const SphereGeometry &b, const Mat4f &b_in_a,
                                 float speculative_distance, GjkCache *cache);
void collide_polytope_and_capsule(LocalManifold &out, const Polytope &a, const CapsuleGeometry &b, const Mat4f &b_in_a,
                                  float speculative_distance, GjkCache *cache);
void collide_polytopes(LocalManifold &out, const Polytope &a, const Polytope &b, const Mat4f &b_in_a, float speculative_distance,
                       SatCache &cache);

// a triangle against a shape in the shape's own frame, the triangle's vertices counter clockwise seen from its front; the
// normal points from the triangle to the shape, and nothing is made for a shape behind the triangle

void collide_triangle_and_sphere(LocalManifold &out, const Float3 *triangle, const SphereGeometry &sphere, float speculative_distance);
void collide_triangle_and_capsule(LocalManifold &out, const Float3 *triangle, const CapsuleGeometry &capsule,
                                  float speculative_distance);
/**
 * whether a polytope whose centre is behind a triangle's plane still reaches in front of it where the triangle is: its centre is
 * off to the side of the triangle's face, so the side it is on says nothing of the shape, and its highest point over the plane
 * is in front. `front_normal` is the unit normal of the front side.
 */
bool polytope_reaches_front_from_beside(const Polytope &polytope, const Float3 *triangle, Float3 front_normal);
void collide_triangle_and_polytope(LocalManifold &out, const Float3 *triangle, const Polytope &polytope, float speculative_distance,
                                   SatCache &cache);

// a plane, (normal, offset) in the shape's frame, against the shape: the normal is the plane's

void collide_plane_and_sphere(LocalManifold &out, Float4 plane, const SphereGeometry &sphere, float speculative_distance);
void collide_plane_and_capsule(LocalManifold &out, Float4 plane, const CapsuleGeometry &capsule, float speculative_distance);
void collide_plane_and_polytope(LocalManifold &out, Float4 plane, const Polytope &polytope, float speculative_distance);

/** the triangle's face alone against the shape: the contact when its edges and vertices are not to be touched */
void collide_triangle_face_and_sphere(LocalManifold &out, const Float3 *triangle, const SphereGeometry &sphere,
                                      float speculative_distance);
void collide_triangle_face_and_capsule(LocalManifold &out, const Float3 *triangle, const CapsuleGeometry &capsule,
                                       float speculative_distance);
void collide_triangle_face_and_polytope(LocalManifold &out, const Float3 *triangle, const Polytope &polytope,
                                        float speculative_distance);

/**
 * which of the triangle's features the deepest point of a polytope face manifold touches, the triangle being shape a: an
 * edge or vertex within LINEAR_SLOP, otherwise the face
 */
TriangleFeature touched_triangle_feature(const LocalManifold &manifold, const Float3 *triangle);

/** the manifold with a and b swapped: the normal reversed, the points moved by `a_in_b` into b's frame */
void flip(LocalManifold &manifold, const Mat4f &a_in_b);

}  // namespace convex_manifold

TUMBLE_NAMESPACE_END
