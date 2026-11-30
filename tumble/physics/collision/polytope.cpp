#include "tumble/physics/collision/polytope.h"

#include <float.h>

#include "tumble/math/scalar.h"
#include "tumble/util/alloc.h"
#include "tumble/util/assert.h"
#include "tumble/util/mem.h"

TUMBLE_NAMESPACE_BEGIN

namespace polytope {

static constexpr size_t ALIGNMENT = 16;

static inline uint32_t round_up_4(uint32_t n) { return (n + 3u) & ~3u; }

static inline float dot3(const Float3 &a, const Float3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline float dot3(const Float4 &a, const Float3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

uint32_t required_bytes(uint32_t vertex_count, uint32_t face_count, uint32_t half_edge_count) {
    size_t bytes = 0;
    bytes += util::align_up(3 * round_up_4(vertex_count) * sizeof(float), ALIGNMENT);
    bytes += util::align_up(3 * round_up_4(face_count) * sizeof(float), ALIGNMENT);
    bytes += util::align_up(face_count * sizeof(Float4), ALIGNMENT);
    bytes += util::align_up(vertex_count * sizeof(Float3), ALIGNMENT);
    bytes += util::align_up(half_edge_count / 2 * sizeof(float), ALIGNMENT);
    bytes += util::align_up(half_edge_count * sizeof(Polytope::HalfEdge), ALIGNMENT);
    bytes += util::align_up(vertex_count, ALIGNMENT);
    bytes += util::align_up(face_count, ALIGNMENT);
    return (uint32_t)bytes;
}

/** points the arrays into `block` for the counts */
static void lay_out(Polytope &out, void *block, uint32_t vertex_count, uint32_t face_count, uint32_t half_edge_count) {
    out.vertex_count = vertex_count;
    out.face_count = face_count;
    out.half_edge_count = half_edge_count;
    out.point_stride = round_up_4(vertex_count);
    out.face_stride = round_up_4(face_count);
    uint8_t *cursor = (uint8_t *)block;
    out.soa_points = (float *)cursor;
    cursor += util::align_up(3 * out.point_stride * sizeof(float), ALIGNMENT);
    out.soa_normals = (float *)cursor;
    cursor += util::align_up(3 * out.face_stride * sizeof(float), ALIGNMENT);
    out.planes = (Float4 *)cursor;
    cursor += util::align_up(face_count * sizeof(Float4), ALIGNMENT);
    out.points = (Float3 *)cursor;
    cursor += util::align_up(vertex_count * sizeof(Float3), ALIGNMENT);
    out.edge_cosines = (float *)cursor;
    cursor += util::align_up(half_edge_count / 2 * sizeof(float), ALIGNMENT);
    out.edges = (Polytope::HalfEdge *)cursor;
    cursor += util::align_up(half_edge_count * sizeof(Polytope::HalfEdge), ALIGNMENT);
    out.vertex_edge = cursor;
    cursor += util::align_up(vertex_count, ALIGNMENT);
    out.face_edge = cursor;
    out.block = block;
    out.bytes = 0;
}

/** the arrays that follow from the points, planes and edges: the wide copies, the edge cosines and the bounds */
static void finish(Polytope &out) {
    for (uint32_t i = 0; i < out.point_stride; i++) {
        const Float3 &p = out.points[i < out.vertex_count ? i : 0];
        out.soa_points[i] = p.x;
        out.soa_points[out.point_stride + i] = p.y;
        out.soa_points[2 * out.point_stride + i] = p.z;
    }
    for (uint32_t f = 0; f < out.face_stride; f++) {
        const bool real = f < out.face_count;
        out.soa_normals[f] = real ? out.planes[f].x : 0.0f;
        out.soa_normals[out.face_stride + f] = real ? out.planes[f].y : 0.0f;
        out.soa_normals[2 * out.face_stride + f] = real ? out.planes[f].z : 0.0f;
    }
    for (uint32_t i = 0; i < out.half_edge_count / 2; i++) {
        const Float4 &a = out.planes[out.edges[2 * i].face];
        const Float4 &b = out.planes[out.edges[2 * i + 1].face];
        out.edge_cosines[i] = a.x * b.x + a.y * b.y + a.z * b.z;
    }

    Float3 lo = {FLT_MAX, FLT_MAX, FLT_MAX}, hi = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    for (uint32_t i = 0; i < out.vertex_count; i++) {
        const Float3 &p = out.points[i];
        lo = {scalar::min(lo.x, p.x), scalar::min(lo.y, p.y), scalar::min(lo.z, p.z)};
        hi = {scalar::max(hi.x, p.x), scalar::max(hi.y, p.y), scalar::max(hi.z, p.z)};
    }
    out.aabb_center = {0.5f * (lo.x + hi.x), 0.5f * (lo.y + hi.y), 0.5f * (lo.z + hi.z)};
    out.aabb_extents = {0.5f * (hi.x - lo.x), 0.5f * (hi.y - lo.y), 0.5f * (hi.z - lo.z)};

    float inner = FLT_MAX;
    for (uint32_t f = 0; f < out.face_count; f++) inner = scalar::min(inner, out.planes[f].w - dot3(out.planes[f], out.center));
    out.inner_radius = scalar::max(inner, 0.0f);
}

bool create(Polytope &out, const Float3 *points, uint32_t vertex_count, const uint32_t *face_vertex_counts,
            const uint32_t *face_vertex_indices, uint32_t face_count, const Float4 *planes, Float3 center) {
    if (vertex_count > MAX_VERTICES || face_count > MAX_FACES || vertex_count < 4 || face_count < 4) return false;
    uint32_t half_edge_count = 0;
    for (uint32_t f = 0; f < face_count; f++) half_edge_count += face_vertex_counts[f];
    if (half_edge_count > MAX_HALF_EDGES || (half_edge_count & 1u) != 0) return false;

    // each ring edge's slot: a new pair for the first direction seen, the twin of the reverse for the second
    uint16_t slot_of[MAX_HALF_EDGES];
    uint8_t slot_from[MAX_HALF_EDGES], slot_to[MAX_HALF_EDGES];
    uint32_t pairs = 0;
    uint32_t cursor = 0;
    for (uint32_t f = 0; f < face_count; f++) {
        const uint32_t count = face_vertex_counts[f];
        for (uint32_t k = 0; k < count; k++) {
            const uint32_t from = face_vertex_indices[cursor + k];
            const uint32_t to = face_vertex_indices[cursor + (k + 1) % count];
            if (from >= vertex_count || to >= vertex_count || from == to) return false;
            int32_t slot = -1;
            for (uint32_t s = 0; s < 2 * pairs; s++) {
                if (slot_from[s] == to && slot_to[s] == from) {
                    if (slot_from[s ^ 1u] != 0xff) return false;
                    slot = (int32_t)(s ^ 1u);
                    break;
                }
                if (slot_from[s] == from && slot_to[s] == to) return false;
            }
            if (slot < 0) {
                if (2 * pairs + 2 > half_edge_count) return false;
                slot = (int32_t)(2 * pairs);
                slot_from[2 * pairs + 1] = 0xff;
                slot_to[2 * pairs + 1] = 0xff;
                pairs++;
            }
            slot_from[slot] = (uint8_t)from;
            slot_to[slot] = (uint8_t)to;
            slot_of[cursor + k] = (uint16_t)slot;
        }
        cursor += count;
    }
    if (2 * pairs != half_edge_count) return false;
    for (uint32_t s = 0; s < half_edge_count; s++) {
        if (slot_from[s] == 0xff) return false;
    }

    const uint32_t bytes = required_bytes(vertex_count, face_count, half_edge_count);
    void *block = util::alloc_bytes(bytes, ALIGNMENT);
    lay_out(out, block, vertex_count, face_count, half_edge_count);
    out.bytes = bytes;

    for (uint32_t i = 0; i < vertex_count; i++) {
        out.points[i] = points[i];
        out.vertex_edge[i] = 0xff;
    }
    for (uint32_t f = 0; f < face_count; f++) out.planes[f] = planes[f];

    cursor = 0;
    for (uint32_t f = 0; f < face_count; f++) {
        const uint32_t count = face_vertex_counts[f];
        for (uint32_t k = 0; k < count; k++) {
            const uint32_t slot = slot_of[cursor + k];
            Polytope::HalfEdge &edge = out.edges[slot];
            edge.origin = (uint8_t)face_vertex_indices[cursor + k];
            edge.face = (uint8_t)f;
            edge.next = (uint8_t)slot_of[cursor + (k + 1) % count];
            edge.twin = (uint8_t)(slot ^ 1u);
            if (out.vertex_edge[edge.origin] == 0xff) out.vertex_edge[edge.origin] = (uint8_t)slot;
        }
        out.face_edge[f] = (uint8_t)slot_of[cursor];
        cursor += count;
    }
    for (uint32_t i = 0; i < vertex_count; i++) {
        if (out.vertex_edge[i] == 0xff) {
            destroy(out);
            return false;
        }
    }

    out.center = center;
    finish(out);
    return true;
}

static const uint32_t BOX_RINGS[24] = {
    1, 3, 7, 5,  // +x
    0, 4, 6, 2,  // -x
    2, 6, 7, 3,  // +y
    0, 1, 5, 4,  // -y
    4, 5, 7, 6,  // +z
    0, 2, 3, 1,  // -z
};

static void box_geometry(Float3 *points, Float4 *planes, Float3 h) {
    for (uint32_t i = 0; i < 8; i++) points[i] = {i & 1 ? h.x : -h.x, i & 2 ? h.y : -h.y, i & 4 ? h.z : -h.z};
    planes[0] = {1, 0, 0, h.x};
    planes[1] = {-1, 0, 0, h.x};
    planes[2] = {0, 1, 0, h.y};
    planes[3] = {0, -1, 0, h.y};
    planes[4] = {0, 0, 1, h.z};
    planes[5] = {0, 0, -1, h.z};
}

void create_box(Polytope &out, Float3 half_extents) {
    Float3 points[8];
    Float4 planes[6];
    box_geometry(points, planes, half_extents);
    const uint32_t counts[6] = {4, 4, 4, 4, 4, 4};
    const bool built = create(out, points, 8, counts, BOX_RINGS, 6, planes, {0.0f, 0.0f, 0.0f});
    TUMBLE_ASSERT(built);
    (void)built;
}

void destroy(Polytope &polytope) {
    if (polytope.bytes != 0) util::free_bytes(polytope.block, polytope.bytes);
    polytope.block = nullptr;
    polytope.bytes = 0;
}

void scale(Polytope &out, const Polytope &source, Float3 s, void *block) {
    lay_out(out, block, source.vertex_count, source.face_count, source.half_edge_count);
    for (uint32_t i = 0; i < source.vertex_count; i++) {
        const Float3 &p = source.points[i];
        out.points[i] = {p.x * s.x, p.y * s.y, p.z * s.z};
    }
    const bool inside_out = s.x * s.y * s.z < 0.0f;
    if (!inside_out) {
        util::copy(out.edges, source.edges, source.half_edge_count * sizeof(Polytope::HalfEdge));
        util::copy(out.face_edge, source.face_edge, source.face_count);
    } else {
        // mirrored, each face's ring runs the other way: an edge takes its twin's face, and follows its twin's predecessor
        uint8_t previous[MAX_HALF_EDGES];
        for (uint32_t f = 0; f < source.face_count; f++) {
            uint32_t edge = source.face_edge[f];
            do {
                previous[source.edges[edge].next] = (uint8_t)edge;
                edge = source.edges[edge].next;
            } while (edge != source.face_edge[f]);
        }
        for (uint32_t e = 0; e < source.half_edge_count; e++) {
            Polytope::HalfEdge &edge = out.edges[e];
            edge.origin = source.edges[e].origin;
            edge.twin = source.edges[e].twin;
            edge.face = source.edges[e ^ 1u].face;
            edge.next = (uint8_t)(previous[e ^ 1u] ^ 1u);
        }
        for (uint32_t f = 0; f < source.face_count; f++) out.face_edge[f] = (uint8_t)(source.face_edge[f] ^ 1u);
    }
    util::copy(out.vertex_edge, source.vertex_edge, source.vertex_count);
    for (uint32_t f = 0; f < source.face_count; f++) {
        const Float4 &plane = source.planes[f];
        Float3 n = {plane.x / s.x, plane.y / s.y, plane.z / s.z};
        const float length = scalar::sqrt(dot3(n, n));
        n = {n.x / length, n.y / length, n.z / length};
        const Float3 &on_face = out.points[out.edges[out.face_edge[f]].origin];
        out.planes[f] = {n.x, n.y, n.z, dot3(n, on_face)};
    }
    out.center = {source.center.x * s.x, source.center.y * s.y, source.center.z * s.z};
    finish(out);
}

void make_box(Polytope &out, Float3 half_extents, void *block) {
    lay_out(out, block, 8, 6, 24);
    Float4 planes[6];
    box_geometry(out.points, planes, half_extents);
    for (uint32_t f = 0; f < 6; f++) out.planes[f] = planes[f];
    // the rings' edges in the order create pairs them
    static Polytope::HalfEdge edges[24];
    static uint8_t vertex_edge[8];
    static uint8_t face_edge[6];
    static bool made = false;
    if (!made) {
        Polytope unit;
        create_box(unit, {1.0f, 1.0f, 1.0f});
        util::copy(edges, unit.edges, sizeof(edges));
        util::copy(vertex_edge, unit.vertex_edge, sizeof(vertex_edge));
        util::copy(face_edge, unit.face_edge, sizeof(face_edge));
        destroy(unit);
        made = true;
    }
    util::copy(out.edges, edges, sizeof(edges));
    util::copy(out.vertex_edge, vertex_edge, sizeof(vertex_edge));
    util::copy(out.face_edge, face_edge, sizeof(face_edge));
    out.center = {0.0f, 0.0f, 0.0f};
    finish(out);
}

uint32_t find_support_vertex(const Polytope &polytope, Float3 direction) {
    uint32_t best = 0;
    float best_dot = -FLT_MAX;
    for (uint32_t i = 0; i < polytope.vertex_count; i++) {
        const float d = dot3(polytope.points[i], direction);
        if (d > best_dot) {
            best_dot = d;
            best = i;
        }
    }
    return best;
}

uint32_t find_support_face(const Polytope &polytope, Float3 direction) {
    uint32_t best = 0;
    float best_dot = -FLT_MAX;
    for (uint32_t i = 0; i < polytope.face_count; i++) {
        const float d = dot3(polytope.planes[i], direction);
        if (d > best_dot) {
            best_dot = d;
            best = i;
        }
    }
    return best;
}

}  // namespace polytope

TUMBLE_NAMESPACE_END
