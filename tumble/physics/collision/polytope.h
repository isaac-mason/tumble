#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"

TUMBLE_NAMESPACE_BEGIN

// a sharp convex polytope as half edges, the form boxes and hulls collide in: half edge i and i ^ 1 are twins, the face
// on an edge's left, each face's ring counter clockwise seen from outside

namespace polytope {

constexpr uint32_t MAX_VERTICES = 256;
constexpr uint32_t MAX_FACES = 2 * MAX_VERTICES - 4;
/** full edges, as many as a hull of MAX_VERTICES triangles has; twice as many half edges */
constexpr uint32_t MAX_EDGES = 3 * MAX_VERTICES - 6;
constexpr uint32_t MAX_HALF_EDGES = 2 * MAX_EDGES;

}  // namespace polytope

struct Polytope {
    struct HalfEdge {
        uint16_t next;
        uint16_t twin;
        uint16_t origin;
        uint16_t face;
    };

    Float3 *points;
    /** outward unit normal and offset: dot(normal, p) - offset is a point's height over the face */
    Float4 *planes;
    HalfEdge *edges;
    /** a half edge leaving each vertex */
    uint16_t *vertex_edge;
    /** a half edge of each face's ring */
    uint16_t *face_edge;
    /** per half edge, the unit direction from its origin to its twin's origin, or null when the polytope has none */
    Float3 *edge_tangents;
    /** per vertex, where its outgoing half edges start in vertex_fan_edges, with a closing entry */
    uint16_t *vertex_fan_start;
    /** the half edges leaving each vertex in the order following twin then next from vertex_edge leads to them */
    uint16_t *vertex_fan_edges;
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
    /** the distance from the origin to the furthest point */
    float reach;
    /** the one block every array lives in, owned when bytes is not 0 */
    void *block;
    uint32_t bytes;
};

namespace polytope {

constexpr uint32_t align_16(uint32_t n) { return (n + 15u) & ~15u; }
constexpr uint32_t round_up_4(uint32_t n) { return (n + 3u) & ~3u; }

/** the bytes a polytope of these counts takes */
constexpr uint32_t required_bytes(uint32_t vertex_count, uint32_t face_count, uint32_t half_edge_count) {
    return align_16(3 * round_up_4(vertex_count) * 4) + align_16(3 * round_up_4(face_count) * 4) + align_16(face_count * 16) +
           align_16(vertex_count * 12) + align_16(half_edge_count / 2 * 4) + align_16(half_edge_count * 8) + align_16(vertex_count * 2) +
           align_16(face_count * 2) + align_16(half_edge_count * 12) + align_16((vertex_count + 1) * 2) + align_16(half_edge_count * 2);
}

constexpr uint32_t MAX_BYTES = required_bytes(MAX_VERTICES, MAX_FACES, MAX_HALF_EDGES);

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

/** the box of half extents into `out`, its points and planes on `block`, at least required_bytes(8, 6, 24); the rest shared by every box */
void make_box(Polytope &out, Float3 half_extents, void *block);

/** whether `polytope` is one make_box laid out: a box about the origin whose faces lie on its axes */
bool is_box(const Polytope &polytope);

/** the vertex furthest along `direction` */
uint32_t find_support_vertex(const Polytope &polytope, Float3 direction);

/** the face whose normal is most along `direction` */
uint32_t find_support_face(const Polytope &polytope, Float3 direction);

}  // namespace polytope

TUMBLE_NAMESPACE_END
