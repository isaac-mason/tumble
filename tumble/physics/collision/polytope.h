#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"

TUMBLE_NAMESPACE_BEGIN

// a sharp convex polytope as half edges, the form boxes and hulls collide in: half edge i and i ^ 1 are twins, the face
// on an edge's left, each face's ring counter clockwise seen from outside

namespace polytope {

constexpr uint32_t MAX_VERTICES = 128;
constexpr uint32_t MAX_FACES = 128;
/** full edges; twice as many half edges */
constexpr uint32_t MAX_EDGES = 128;
constexpr uint32_t MAX_HALF_EDGES = 2 * MAX_EDGES;

}  // namespace polytope

struct Polytope {
    struct HalfEdge {
        uint8_t next;
        uint8_t twin;
        uint8_t origin;
        uint8_t face;
    };

    Float3 *points;
    /** outward unit normal and offset: dot(normal, p) - offset is a point's height over the face */
    Float4 *planes;
    HalfEdge *edges;
    /** a half edge leaving each vertex */
    uint8_t *vertex_edge;
    /** a half edge of each face's ring */
    uint8_t *face_edge;
    /** per full edge, the cosine between its two faces' normals */
    float *edge_cosines;
    /** x, y and z blocks of point_stride floats each, padded with point 0 */
    float *soa_points;
    /** x, y and z blocks of face_stride floats each, padded with zeros */
    float *soa_normals;
    uint32_t vertex_count;
    uint32_t face_count;
    uint32_t half_edge_count;
    uint32_t point_stride;
    uint32_t face_stride;
    /** the point the inner radius is measured from */
    Float3 center;
    Float3 aabb_center;
    Float3 aabb_extents;
    /** the distance from the centre to the nearest face, at least 0 */
    float inner_radius;
    /** the one block every array lives in, owned when bytes is not 0 */
    void *block;
    uint32_t bytes;
};

namespace polytope {

/** the bytes a polytope of these counts takes */
uint32_t required_bytes(uint32_t vertex_count, uint32_t face_count, uint32_t half_edge_count);

/**
 * the polytope of `points` from its face rings (`face_vertex_counts` per face, `face_vertex_indices` concatenated, counter
 * clockwise seen from outside) and outward unit planes as (normal, offset), its arrays in a block it allocates; false,
 * with nothing allocated, when it exceeds the limits or a ring edge has no twin
 */
bool create(Polytope &out, const Float3 *points, uint32_t vertex_count, const uint32_t *face_vertex_counts,
            const uint32_t *face_vertex_indices, uint32_t face_count, const Float4 *planes, Float3 center);

/** the box of half extents about the origin */
void create_box(Polytope &out, Float3 half_extents);

/** frees the block of a polytope create made */
void destroy(Polytope &polytope);

/**
 * `source` scaled per axis into `out`, whose arrays use `block` (at least required_bytes of the source's counts): the
 * same topology, the points scaled and the planes refit; a scale that turns it inside out reverses the rings
 */
void scale(Polytope &out, const Polytope &source, Float3 scale, void *block);

/** the box of half extents into `out` on `block`, at least required_bytes(8, 6, 24) */
void make_box(Polytope &out, Float3 half_extents, void *block);

/** the vertex furthest along `direction` */
uint32_t find_support_vertex(const Polytope &polytope, Float3 direction);

/** the face whose normal is most along `direction` */
uint32_t find_support_face(const Polytope &polytope, Float3 direction);

}  // namespace polytope

TUMBLE_NAMESPACE_END
