#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/simd.h"
#include "tumble/math/types.h"
#include "tumble/math/vec3f.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

// what gjk and epa evaluate: a shape's fill installs its evaluator beside its parameters. convex_radius is reported and
// never added by an evaluator (the driver passes it on); add_radius is added along the direction by the evaluator
// itself (epa's speculative separation, a cast's convex radius) and is 0 on the gjk path. whether the convex radius is
// included is baked into the parameters by the fill

namespace support {

constexpr float DEFAULT_CONVEX_RADIUS = 0.05f;

/** convex_hull::MAX_POINTS_IN_HULL, which convex_hull.h asserts; the hull builder never produces more */
constexpr uint32_t MAX_HULL_POINTS = 256;

}  // namespace support

enum class SupportFunctionMode : uint32_t {
    INCLUDE_CONVEX_RADIUS = 0,
    EXCLUDE_CONVEX_RADIUS = 1,
    DEFAULT = 2,
};

struct Support;

/** the support point of `support` in `direction`. */
typedef Vec3f (*SupportFunction)(Support &support, Vec3f direction);

struct Support {
    SupportFunction get_support;
    /** reported convex radius; 0 in include mode */
    float convex_radius;
    /** extra radius the evaluator adds along the local direction */
    float add_radius;
    bool has_transform;
    /** b-in-a transform, applied when has_transform */
    Mat4f transform;

    /** axis-aligned box: the corner picked by the direction's signs */
    struct {
        Vec3f half_extents;
    } box;
    /** sphere core: the origin rounded by `radius` (0 in exclude mode) */
    struct {
        float radius;
    } sphere;
    /** capsule core: a segment of half-length along local y, rounded by `radius` */
    struct {
        float half_height;
        float radius;
    } capsule;
    /** cylinder: radial extent in the local xz plane, axial extent along y */
    struct {
        float radius;
        float half_height;
    } cylinder;
    /** triangle operand: three vertices, copied in by the fill */
    struct {
        Vec3f vertices[3];
    } triangle;
    /** single point operand, copied in by the fill */
    Vec3f point;
    /** convex vertex set (a hull, or a borrowed polygon face): the vertex with the greatest dot against the direction */
    struct {
        /** the vertices scanned by the evaluator; a borrow valid for the current pair */
        const Vec3f *vertices;
        /** `vertices` as blocks of four, x y z lanes per block, padded with vertex 0; null to transpose per call */
        const V128 *vertex_blocks;
        uint32_t vertex_count;
        /** per-vertex output scale: the winning vertex is multiplied by it (uniform-scale fast path); 1 when `vertices` are baked */
        float output_scale;
        /** what `vertices` points at for a copied polygon face, and on the non-uniform or mirrored scale slow path */
        Vec3f scratch[support::MAX_HULL_POINTS];
        /** borrowed csr neighbour prefix offsets (shape-owned, vertex_count + 1 long); null means brute scan */
        const uint32_t *neighbors_start;
        /** borrowed csr flat neighbour indices, indexed through neighbors_start */
        const uint32_t *neighbors;
        /** warm start: the last winning vertex, carried across calls within one pair; -1 when cold */
        int32_t last_vertex;
    } hull;
    /** a user shape type's operand: what its set_support leaves for its own evaluator */
    struct {
        const void *data;
        Vec3f scale;
    } user;
};

namespace support {

// the steps of every evaluator, a user type's too: the direction into local space, the core's support point there,
// rounded by add_radius along the local direction, and back into the caller's space

/** the direction into local space (inverse rotation = transposed 3x3) */
inline Vec3f to_local_direction(const Support &support, Vec3f direction) {
    return support.has_transform ? mat4f::multiply3x3_transposed_vec(support.transform, direction) : direction;
}

/** rounds `point` by `radius` along the local direction */
inline Vec3f add_radius_along(Vec3f point, Vec3f direction, float radius) {
    if (radius > 0.0f) {
        const float length_sq = vec3f::squared_length(direction);
        if (length_sq > 0.0f) return vec3f::scale_and_add(point, direction, radius / scalar::sqrt(length_sq));
    }
    return point;
}

/** the local point back to the caller's space */
inline Vec3f to_caller_space(const Support &support, Vec3f point) {
    if (!support.has_transform) return point;
    return {vec3f::fix_w(v4f::add(mat4f::combine3(support.transform, point.v), support.transform.c[3]))};
}

/** the corner picked by the sign of the local direction on each axis */
inline Vec3f box_support(Support &support, Vec3f direction) {
    const Vec3f local = to_local_direction(support, direction);
    const Vec3f half_extents = support.box.half_extents;
    const Vec3f point = {v4f::select(half_extents.v, v4f::neg(half_extents.v), v4f::ge(local.v, v4f::zero()))};
    return to_caller_space(support, add_radius_along(point, local, support.add_radius));
}

/**
 * the index of the vertex with the greatest dot against `direction`, the first on a tie; -1 when none
 * beats -inf. four vertices per iteration, each lane keeping its own running max and index, then
 * the lanes reduced and a scalar tail.
 */
inline int32_t hull_brute_scan(const Vec3f *vertices, const V128 *vertex_blocks, uint32_t vertex_count, Vec3f direction) {
    const float dx = vec3f::x(direction), dy = vec3f::y(direction), dz = vec3f::z(direction);
    const float neg_inf = -scalar::INF;
    float best_dot = neg_inf;
    int32_t best_index = -1;
    uint32_t i = 0;
    if (vertex_count >= 4 || vertex_blocks != nullptr) {
        const V128 direction_x = v4f::splat(dx);
        const V128 direction_y = v4f::splat(dy);
        const V128 direction_z = v4f::splat(dz);
        const float no_index = (float)support::MAX_HULL_POINTS;
        V128 lane_best_dot = v4f::splat(neg_inf);
        V128 lane_best_index = v4f::splat(no_index);
        V128 lane_index = v4f::make(0.0f, 1.0f, 2.0f, 3.0f);
        const V128 four = v4f::splat(4.0f);
        const auto take = [&](V128 x, V128 y, V128 z) {
            // x·dx + y·dy + z·dz in the scalar order, so lanes and tail agree bit for bit
            const V128 dot = v4f::add(v4f::add(v4f::mul(x, direction_x), v4f::mul(y, direction_y)), v4f::mul(z, direction_z));
            const V128 better = v4f::gt(dot, lane_best_dot);
            lane_best_dot = v4f::select(dot, lane_best_dot, better);
            lane_best_index = v4f::select(lane_index, lane_best_index, better);
            lane_index = v4f::add(lane_index, four);
        };
        if (vertex_blocks != nullptr) {
            for (; i < vertex_count; i += 4, vertex_blocks += 3) take(vertex_blocks[0], vertex_blocks[1], vertex_blocks[2]);
        } else {
            for (; i + 4 <= vertex_count; i += 4) {
                V128 x, y, z;
                v4f::transpose3x4(vertices[i].v, vertices[i + 1].v, vertices[i + 2].v, vertices[i + 3].v, x, y, z);
                take(x, y, z);
            }
        }
        V128 max_dot = v4f::max(lane_best_dot, v4f::shuffle<1, 0, 3, 2>(lane_best_dot));
        max_dot = v4f::max(max_dot, v4f::shuffle<2, 3, 0, 1>(max_dot));
        V128 first_index = v4f::select(lane_best_index, v4f::splat(no_index), v4f::eq(lane_best_dot, max_dot));
        first_index = v4f::min(first_index, v4f::shuffle<1, 0, 3, 2>(first_index));
        first_index = v4f::min(first_index, v4f::shuffle<2, 3, 0, 1>(first_index));
        const float index = v4f::lane<0>(first_index);
        if (index != no_index) {
            best_dot = v4f::lane<0>(max_dot);
            best_index = (int32_t)index;
        }
    }
    for (; i < vertex_count; i++) {
        const float dot = vec3f::x(vertices[i]) * dx + vec3f::y(vertices[i]) * dy + vec3f::z(vertices[i]) * dz;
        if (dot > best_dot) {
            best_dot = dot;
            best_index = (int32_t)i;
        }
    }
    return best_index;
}

/**
 * a hull or a polygon face. brute scan when no adjacency is baked or the pair is cold; otherwise a
 * warm hill-climb over the baked 1-ring.
 */
inline Vec3f hull_support(Support &support, Vec3f direction) {
    const Vec3f local = to_local_direction(support, direction);
    const float lx = vec3f::x(local), ly = vec3f::y(local), lz = vec3f::z(local);
    auto &hull = support.hull;
    const Vec3f *vertices = hull.vertices;
    const uint32_t *neighbors_start = hull.neighbors_start;
    Vec3f point = vec3f::zero();

    if (neighbors_start == nullptr || hull.last_vertex == -1) {
        // brute scan: no adjacency baked, or cold pair-fill. when accelerated, this first call seeds
        // the warm-start hint with the exact argmax.
        const int32_t best = hull_brute_scan(vertices, hull.vertex_blocks, hull.vertex_count, local);
        if (best >= 0) point = vertices[best];
        if (neighbors_start != nullptr) hull.last_vertex = best < 0 ? 0 : best;
    } else {
        // warm hill-climb over the baked 1-ring: take the best neighbour of the current vertex,
        // repeat until none improves. a local max over a convex hull's vertex graph is the global
        // max, so this returns a true support vertex. steps cap guards non-termination.
        const uint32_t *neighbors = hull.neighbors;
        const uint32_t vertex_count = hull.vertex_count;
        uint32_t current = (uint32_t)hull.last_vertex;
        float best_dot = vec3f::x(vertices[current]) * lx + vec3f::y(vertices[current]) * ly + vec3f::z(vertices[current]) * lz;
        uint32_t steps = 0;
        uint32_t previous;
        do {
            previous = current;
            const uint32_t end = neighbors_start[current + 1];
            for (uint32_t k = neighbors_start[current]; k < end; k++) {
                const uint32_t neighbor = neighbors[k];
                const Vec3f neighbor_vertex = vertices[neighbor];
                const float dot = vec3f::x(neighbor_vertex) * lx + vec3f::y(neighbor_vertex) * ly + vec3f::z(neighbor_vertex) * lz;
                if (dot > best_dot) {
                    best_dot = dot;
                    current = neighbor;
                }
            }
        } while (current != previous && ++steps <= vertex_count);
        hull.last_vertex = (int32_t)current;
        point = vertices[current];
    }

    // uniform-scale fast path: scale the winning local vertex (must precede add_radius + transform-back)
    return to_caller_space(support, add_radius_along(vec3f::scale(point, hull.output_scale), local, support.add_radius));
}

/** the support point, with the common evaluators inlined */
inline Vec3f evaluate(Support &support, Vec3f direction) {
    if (support.get_support == hull_support) return hull_support(support, direction);
    if (support.get_support == box_support) return box_support(support, direction);
    return support.get_support(support, direction);
}

/** a support as a zero-radius sphere at the origin. */
Support create();

// the evaluators, installed by the shape fills (support.cpp)
Vec3f sphere_support(Support &support, Vec3f direction);
Vec3f capsule_support(Support &support, Vec3f direction);
Vec3f cylinder_support(Support &support, Vec3f direction);
Vec3f triangle_support(Support &support, Vec3f direction);
Vec3f point_support(Support &support, Vec3f direction);

// the fills for operands that are not shapes (support.cpp); shape fills live with their shapes
void set_triangle_support(Support &out, Vec3f a, Vec3f b, Vec3f c, float convex_radius);
void set_point_support(Support &out, Vec3f point);
void set_polygon_support(Support &out, const Vec3f *vertices, uint32_t vertex_count, float convex_radius);

// the hull geometry convex_hull's create and fill read (support.cpp). per point, `point_num_faces`
// (1..3) neighbouring faces listed 3 per point in `point_faces` (-1 unused), indexing `planes`.

/** the convex-radius-shrunk vertices, unscaled, into `dst` (grown to fit). */
void compute_shrunk_hull_points(collections::Array<Vec3f> &dst, uint32_t num_points, const Vec3f *points, const uint32_t *point_num_faces,
                                const int32_t *point_faces, const Plane *planes, float convex_radius);
/** the shrunk vertices at a non-uniform or mirrored `scale` into `dst` (num_points long): the hull fill's slow path into `hull.scratch`. */
void compute_scaled_shrunk_hull_points(Vec3f *dst, uint32_t num_points, const Vec3f *points, const uint32_t *point_num_faces,
                                       const int32_t *point_faces, const Plane *planes, float convex_radius, Vec3f scale);
/** `vertices` into `dst` as blocks of four, x y z lanes per block, the last padded with vertex 0 */
void compute_vertex_blocks(collections::Array<V128> &dst, uint32_t num_vertices, const Vec3f *vertices);
/** a convex radius at `scale`: scaled by the smallest absolute component. */
float scale_convex_radius(float radius, Vec3f scale);

}  // namespace support

TUMBLE_NAMESPACE_END
