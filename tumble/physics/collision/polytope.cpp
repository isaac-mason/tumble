#include "tumble/physics/collision/polytope.h"

#include <float.h>

#include "tumble/math/scalar.h"
#include "tumble/math/simd.h"
#include "tumble/util/alloc.h"
#include "tumble/util/assert.h"
#include "tumble/util/mem.h"

TUMBLE_NAMESPACE_BEGIN

namespace polytope {

static constexpr size_t ALIGNMENT = 16;


static inline float dot3(const Float3 &a, const Float3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline float dot3(const Float4 &a, const Float3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }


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
    out.vertex_edge = (uint16_t *)cursor;
    cursor += util::align_up(vertex_count * sizeof(uint16_t), ALIGNMENT);
    out.face_edge = (uint16_t *)cursor;
    cursor += util::align_up(face_count * sizeof(uint16_t), ALIGNMENT);
    out.edge_tangents = (Float3 *)cursor;
    cursor += util::align_up(half_edge_count * sizeof(Float3), ALIGNMENT);
    out.vertex_fan_start = (uint16_t *)cursor;
    cursor += util::align_up((vertex_count + 1) * sizeof(uint16_t), ALIGNMENT);
    out.vertex_fan_edges = (uint16_t *)cursor;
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
    float reach_squared = 0.0f;
    for (uint32_t i = 0; i < out.vertex_count; i++) {
        const Float3 &p = out.points[i];
        reach_squared = scalar::max(reach_squared, dot3(p, p));
        lo = {scalar::min(lo.x, p.x), scalar::min(lo.y, p.y), scalar::min(lo.z, p.z)};
        hi = {scalar::max(hi.x, p.x), scalar::max(hi.y, p.y), scalar::max(hi.z, p.z)};
    }
    out.aabb_center = {0.5f * (lo.x + hi.x), 0.5f * (lo.y + hi.y), 0.5f * (lo.z + hi.z)};
    out.aabb_extents = {0.5f * (hi.x - lo.x), 0.5f * (hi.y - lo.y), 0.5f * (hi.z - lo.z)};
    out.reach = scalar::sqrt(reach_squared);

    float inner = FLT_MAX;
    for (uint32_t f = 0; f < out.face_count; f++) inner = scalar::min(inner, out.planes[f].w - dot3(out.planes[f], out.center));
    out.inner_radius = scalar::max(inner, 0.0f);
}

static void fill_vertex_fans(Polytope &out) {
    uint32_t cursor = 0;
    for (uint32_t v = 0; v < out.vertex_count; v++) {
        out.vertex_fan_start[v] = (uint16_t)cursor;
        const uint32_t first = out.vertex_edge[v];
        uint32_t e = first;
        do {
            out.vertex_fan_edges[cursor++] = (uint16_t)e;
            e = out.edges[out.edges[e].twin].next;
        } while (e != first);
    }
    out.vertex_fan_start[out.vertex_count] = (uint16_t)cursor;
}

static void fill_edge_tangents(Polytope &out) {
    for (uint32_t e = 0; e < out.half_edge_count; e++) {
        const Float3 &a = out.points[out.edges[e].origin];
        const Float3 &b = out.points[out.edges[out.edges[e].twin].origin];
        const Float3 d = {b.x - a.x, b.y - a.y, b.z - a.z};
        const float length = scalar::sqrt(dot3(d, d));
        if (length < FLT_EPSILON) {
            out.edge_tangents[e] = {0.0f, 0.0f, 0.0f};
        } else {
            const float inverse = 1.0f / length;
            out.edge_tangents[e] = {inverse * d.x, inverse * d.y, inverse * d.z};
        }
    }
}

bool create(Polytope &out, const Float3 *points, uint32_t vertex_count, const uint32_t *face_vertex_counts,
            const uint32_t *face_vertex_indices, uint32_t face_count, const Float4 *planes, Float3 center) {
    if (vertex_count > MAX_VERTICES || face_count > MAX_FACES || vertex_count < 3 || face_count < 2) return false;
    uint32_t half_edge_count = 0;
    for (uint32_t f = 0; f < face_count; f++) half_edge_count += face_vertex_counts[f];
    if (half_edge_count > MAX_HALF_EDGES || (half_edge_count & 1u) != 0) return false;

    // each ring edge's slot: a new pair for the first direction seen, the twin of the reverse for the second
    constexpr uint16_t UNSET = 0xffff;
    uint16_t slot_of[MAX_HALF_EDGES];
    uint16_t slot_from[MAX_HALF_EDGES], slot_to[MAX_HALF_EDGES];
    uint16_t first_slot_from[MAX_VERTICES], next_slot_from[MAX_HALF_EDGES];
    for (uint32_t i = 0; i < vertex_count; i++) first_slot_from[i] = UNSET;
    uint32_t pairs = 0;
    uint32_t cursor = 0;
    for (uint32_t f = 0; f < face_count; f++) {
        const uint32_t count = face_vertex_counts[f];
        for (uint32_t k = 0; k < count; k++) {
            const uint32_t from = face_vertex_indices[cursor + k];
            const uint32_t to = face_vertex_indices[cursor + (k + 1) % count];
            if (from >= vertex_count || to >= vertex_count || from == to) return false;
            uint32_t reverse = UNSET;
            for (uint32_t s = first_slot_from[to]; s != UNSET; s = next_slot_from[s]) {
                if (slot_to[s] == from && s < reverse) reverse = s;
            }
            uint32_t same = UNSET;
            for (uint32_t s = first_slot_from[from]; s != UNSET; s = next_slot_from[s]) {
                if (slot_to[s] == to && s < same) same = s;
            }
            if (same < reverse) return false;
            int32_t slot = -1;
            if (reverse != UNSET) {
                if (slot_from[reverse ^ 1u] != UNSET) return false;
                slot = (int32_t)(reverse ^ 1u);
            } else {
                if (2 * pairs + 2 > half_edge_count) return false;
                slot = (int32_t)(2 * pairs);
                slot_from[2 * pairs + 1] = UNSET;
                slot_to[2 * pairs + 1] = UNSET;
                pairs++;
            }
            slot_from[slot] = (uint16_t)from;
            slot_to[slot] = (uint16_t)to;
            next_slot_from[slot] = first_slot_from[from];
            first_slot_from[from] = (uint16_t)slot;
            slot_of[cursor + k] = (uint16_t)slot;
        }
        cursor += count;
    }
    if (2 * pairs != half_edge_count) return false;
    for (uint32_t s = 0; s < half_edge_count; s++) {
        if (slot_from[s] == UNSET) return false;
    }

    const uint32_t bytes = required_bytes(vertex_count, face_count, half_edge_count);
    void *block = util::alloc_bytes(bytes, ALIGNMENT);
    lay_out(out, block, vertex_count, face_count, half_edge_count);
    out.bytes = bytes;

    for (uint32_t i = 0; i < vertex_count; i++) {
        out.points[i] = points[i];
        out.vertex_edge[i] = UNSET;
    }
    for (uint32_t f = 0; f < face_count; f++) out.planes[f] = planes[f];

    cursor = 0;
    for (uint32_t f = 0; f < face_count; f++) {
        const uint32_t count = face_vertex_counts[f];
        for (uint32_t k = 0; k < count; k++) {
            const uint32_t slot = slot_of[cursor + k];
            Polytope::HalfEdge &edge = out.edges[slot];
            edge.origin = (uint16_t)face_vertex_indices[cursor + k];
            edge.face = (uint16_t)f;
            edge.next = slot_of[cursor + (k + 1) % count];
            edge.twin = (uint16_t)(slot ^ 1u);
            if (out.vertex_edge[edge.origin] == UNSET) out.vertex_edge[edge.origin] = (uint16_t)slot;
        }
        out.face_edge[f] = slot_of[cursor];
        cursor += count;
    }
    for (uint32_t i = 0; i < vertex_count; i++) {
        if (out.vertex_edge[i] == UNSET) {
            destroy(out);
            return false;
        }
    }

    out.center = center;
    finish(out);
    fill_edge_tangents(out);
    fill_vertex_fans(out);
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
    out.edge_tangents = nullptr;
    out.vertex_fan_start = nullptr;
    out.vertex_fan_edges = nullptr;
    for (uint32_t i = 0; i < source.vertex_count; i++) {
        const Float3 &p = source.points[i];
        out.points[i] = {p.x * s.x, p.y * s.y, p.z * s.z};
    }
    const bool inside_out = s.x * s.y * s.z < 0.0f;
    if (!inside_out) {
        util::copy(out.edges, source.edges, source.half_edge_count * sizeof(Polytope::HalfEdge));
        util::copy(out.face_edge, source.face_edge, source.face_count * sizeof(uint16_t));
    } else {
        // mirrored, each face's ring runs the other way: an edge takes its twin's face, and follows its twin's predecessor
        uint16_t previous[MAX_HALF_EDGES];
        for (uint32_t f = 0; f < source.face_count; f++) {
            uint32_t edge = source.face_edge[f];
            do {
                previous[source.edges[edge].next] = (uint16_t)edge;
                edge = source.edges[edge].next;
            } while (edge != source.face_edge[f]);
        }
        for (uint32_t e = 0; e < source.half_edge_count; e++) {
            Polytope::HalfEdge &edge = out.edges[e];
            edge.origin = source.edges[e].origin;
            edge.twin = source.edges[e].twin;
            edge.face = source.edges[e ^ 1u].face;
            edge.next = (uint16_t)(previous[e ^ 1u] ^ 1u);
        }
        for (uint32_t f = 0; f < source.face_count; f++) out.face_edge[f] = (uint16_t)(source.face_edge[f] ^ 1u);
    }
    util::copy(out.vertex_edge, source.vertex_edge, source.vertex_count * sizeof(uint16_t));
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

namespace {

/** what every box shares: its rings, its faces' normals and the cosines between them */
struct BoxTopology {
    Polytope::HalfEdge edges[24];
    uint16_t vertex_edge[8];
    uint16_t face_edge[6];
    float edge_cosines[12];
    alignas(16) float soa_normals[24];
};

const BoxTopology &box_topology() {
    static const BoxTopology topology = [] {
        BoxTopology t;
        Polytope unit;
        create_box(unit, {1.0f, 1.0f, 1.0f});
        util::copy(t.edges, unit.edges, sizeof(t.edges));
        util::copy(t.vertex_edge, unit.vertex_edge, sizeof(t.vertex_edge));
        util::copy(t.face_edge, unit.face_edge, sizeof(t.face_edge));
        util::copy(t.edge_cosines, unit.edge_cosines, sizeof(t.edge_cosines));
        util::copy(t.soa_normals, unit.soa_normals, sizeof(t.soa_normals));
        destroy(unit);
        return t;
    }();
    return topology;
}

}  // namespace

void make_box(Polytope &out, Float3 half_extents, void *block) {
    const BoxTopology &topology = box_topology();
    out.vertex_count = 8;
    out.face_count = 6;
    out.half_edge_count = 24;
    out.point_stride = 8;
    out.face_stride = 8;
    uint8_t *cursor = (uint8_t *)block;
    out.soa_points = (float *)cursor;
    out.planes = (Float4 *)(cursor + 24 * sizeof(float));
    out.points = (Float3 *)(cursor + 24 * sizeof(float) + 6 * sizeof(Float4));
    out.edges = const_cast<Polytope::HalfEdge *>(topology.edges);
    out.vertex_edge = const_cast<uint16_t *>(topology.vertex_edge);
    out.face_edge = const_cast<uint16_t *>(topology.face_edge);
    out.edge_cosines = const_cast<float *>(topology.edge_cosines);
    out.soa_normals = const_cast<float *>(topology.soa_normals);
    out.edge_tangents = nullptr;
    out.vertex_fan_start = nullptr;
    out.vertex_fan_edges = nullptr;
    box_geometry(out.points, out.planes, half_extents);
    for (uint32_t i = 0; i < 8; i++) {
        out.soa_points[i] = out.points[i].x;
        out.soa_points[8 + i] = out.points[i].y;
        out.soa_points[16 + i] = out.points[i].z;
    }
    out.center = {0.0f, 0.0f, 0.0f};
    out.aabb_center = {0.0f, 0.0f, 0.0f};
    out.aabb_extents = half_extents;
    out.inner_radius = scalar::min(half_extents.x, scalar::min(half_extents.y, half_extents.z));
    out.reach = scalar::sqrt(dot3(half_extents, half_extents));
    out.block = block;
    out.bytes = 0;
}

bool is_box(const Polytope &polytope) { return polytope.edges == box_topology().edges; }

uint32_t find_support_vertex(const Polytope &polytope, Float3 direction) {
    const uint32_t stride = polytope.point_stride;
    const float *x = polytope.soa_points;
    const float *y = x + stride;
    const float *z = y + stride;
    const V128 dx = v4f::splat(direction.x), dy = v4f::splat(direction.y), dz = v4f::splat(direction.z);
    alignas(16) float dots[MAX_VERTICES];
    V128 best = v4f::splat(-FLT_MAX);
    for (uint32_t i = 0; i < stride; i += 4) {
        const V128 values = v4f::add(v4f::add(v4f::mul(dx, v4f::load4(x + i)), v4f::mul(dy, v4f::load4(y + i))), v4f::mul(dz, v4f::load4(z + i)));
        v4f::store4(dots + i, values);
        best = v4f::max(best, values);
    }
    best = v4f::max(best, v4f::shuffle<2, 3, 0, 1>(best));
    best = v4f::max(best, v4f::shuffle<1, 0, 3, 2>(best));
    const V128 target = v4f::splat(v4f::lane<0>(best));
    for (uint32_t i = 0; i < stride; i += 4) {
        const uint32_t mask = v4f::bitmask(v4f::eq(v4f::load4(dots + i), target));
        if (mask != 0) return i + (uint32_t)__builtin_ctz(mask);
    }
    return 0;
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
