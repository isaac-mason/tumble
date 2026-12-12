#include "tumble/physics/collision/convex_manifold.h"

#include <float.h>

#include "tumble/math/mat4f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/simd.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/support.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace convex_manifold {

namespace {

constexpr float PARALLEL_EDGE_TOLERANCE = 0.005f;
constexpr float PARALLEL_TOLERANCE = 1e-4f;
constexpr float CROSSING_TOLERANCE = 0.1f;
constexpr int EDGE_PROBE_MIN_TESTS = 10;
constexpr uint32_t MAX_CLIP_POINTS = 64;
constexpr int NULL_INDEX = -1;
/** polytopes with at least this many vertices search their axes four lanes at a time */
constexpr uint32_t WIDE_MIN_VERTICES = 8;

struct V3 {
    float x, y, z;
};

inline V3 v3(Float3 a) { return {a.x, a.y, a.z}; }
inline Float3 f3(V3 a) { return {a.x, a.y, a.z}; }
inline V3 add(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 sub(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 neg(V3 a) { return {-a.x, -a.y, -a.z}; }
inline V3 mul(float s, V3 a) { return {s * a.x, s * a.y, s * a.z}; }
inline V3 mul_add(V3 a, float s, V3 b) { return {a.x + s * b.x, a.y + s * b.y, a.z + s * b.z}; }
inline V3 mul_sub(V3 a, float s, V3 b) { return {a.x - s * b.x, a.y - s * b.y, a.z - s * b.z}; }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float length_squared(V3 a) { return dot(a, a); }
inline float length(V3 a) { return scalar::sqrt(dot(a, a)); }
inline V3 normalize(V3 a) {
    const float l = length(a);
    if (l < FLT_EPSILON) return {0.0f, 0.0f, 0.0f};
    return mul(1.0f / l, a);
}
inline V3 lerp(V3 a, V3 b, float t) { return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z)}; }
inline float distance(V3 a, V3 b) { return length(sub(b, a)); }

struct PlaneV {
    V3 normal;
    float offset;
};

inline float plane_separation(PlaneV plane, V3 point) { return dot(plane.normal, point) - plane.offset; }
inline PlaneV plane_from_normal_and_point(V3 normal, V3 point) { return {normal, dot(normal, point)}; }
inline PlaneV plane_from_points(V3 a, V3 b, V3 c) {
    const V3 normal = normalize(cross(sub(b, a), sub(c, a)));
    return {normal, dot(normal, a)};
}
inline PlaneV plane_at(const Polytope &p, int i) {
    const Float4 &plane = p.planes[i];
    return {{plane.x, plane.y, plane.z}, plane.w};
}
inline V3 point_at(const Polytope &p, int i) { return v3(p.points[i]); }
inline V3 edge_tangent(const Polytope &p, int edge_index) {
    if (p.edge_tangents != nullptr) return v3(p.edge_tangents[edge_index]);
    const Polytope::HalfEdge &edge = p.edges[edge_index];
    return normalize(sub(point_at(p, p.edges[edge.twin].origin), point_at(p, edge.origin)));
}

struct Rot {
    V3 cx, cy, cz;
};
inline V3 rotate(const Rot &r, V3 v) { return add(add(mul(v.x, r.cx), mul(v.y, r.cy)), mul(v.z, r.cz)); }
inline V3 inv_rotate(const Rot &r, V3 v) { return {dot(r.cx, v), dot(r.cy, v), dot(r.cz, v)}; }
inline Rot transpose(const Rot &r) { return {{r.cx.x, r.cy.x, r.cz.x}, {r.cx.y, r.cy.y, r.cz.y}, {r.cx.z, r.cy.z, r.cz.z}}; }

struct Xf {
    Rot q;
    V3 p;
};
inline V3 transform_point(const Xf &xf, V3 v) { return add(rotate(xf.q, v), xf.p); }
inline V3 inv_transform_point(const Xf &xf, V3 v) { return inv_rotate(xf.q, sub(v, xf.p)); }
inline Xf invert(const Xf &xf) { return {transpose(xf.q), neg(inv_rotate(xf.q, xf.p))}; }

inline V3 column(V128 c) {
    alignas(16) float lanes[4];
    v4f::store4(lanes, c);
    return {lanes[0], lanes[1], lanes[2]};
}
inline Xf xf_of(const Mat4f &m) { return {{column(m.c[0]), column(m.c[1]), column(m.c[2])}, column(m.c[3])}; }

struct FeaturePair {
    uint16_t index1, index2;
    uint8_t owner1, owner2;
};

enum : uint8_t { OWNER_A = 0, OWNER_B = 1 };

inline FeaturePair make_pair(uint8_t owner1, int index1, uint8_t owner2, int index2) {
    return {(uint16_t)index1, (uint16_t)index2, owner1, owner2};
}

inline FeaturePair flip_pair(FeaturePair pair) {
    return {pair.index2, pair.index1, (uint8_t)(1 - pair.owner2), (uint8_t)(1 - pair.owner1)};
}

// Keep the original owner bit at bit 8. Large hulls use the remaining seven bits for the upper index.
static_assert(polytope::MAX_HALF_EDGES <= 32768);
inline uint32_t pack_feature(uint16_t index, uint8_t owner) {
    return (index & 255u) | ((uint32_t)owner << 8) | ((index & 0x7f00u) << 1);
}

inline uint32_t feature_id(FeaturePair pair) {
    return (pack_feature(pair.index1, pair.owner1) << 16) | pack_feature(pair.index2, pair.owner2);
}

inline uint32_t flip_feature_id(uint32_t id) {
    return ((id << 16) | (id >> 16)) ^ 0x01000100u;
}

constexpr uint32_t SINGLE_FEATURE = 0;

struct ClipVertex {
    V3 position;
    FeaturePair pair;
};

struct SeparatingAxis {
    V3 normal;
    float separation;
    int index_a;
    int index_b;
    Axis type;
};

struct AxisQuery {
    SeparatingAxis face_a;
    SeparatingAxis face_b;
    SeparatingAxis edge;
    Axis separated_feature;
};

struct ClipPoint {
    V3 point;
    float separation;
    FeaturePair pair;
};

struct SegmentDistance {
    V3 point1, point2;
    float fraction1, fraction2;
};

inline void clear(LocalManifold &m) {
    m.count = 0;
    m.points_on_b = false;
    m.triangle_feature = TriangleFeature::NONE;
}

inline void set_point(LocalManifold &m, uint32_t i, V3 point, float separation, uint32_t id) {
    m.points[i].point = f3(point);
    m.points[i].separation = separation;
    m.points[i].feature_id = id;
}

V3 point_to_segment(V3 a, V3 b, V3 q) {
    const V3 ab = sub(b, a);
    float alpha = dot(ab, sub(q, a));
    if (alpha <= 0.0f) return a;
    const float denominator = dot(ab, ab);
    if (alpha > denominator) return b;
    alpha /= denominator;
    return mul_add(a, alpha, ab);
}

SegmentDistance line_distance(V3 p1, V3 d1, V3 p2, V3 d2) {
    SegmentDistance result;
    const float a11 = dot(d1, d1);
    const float a12 = -dot(d1, d2);
    const float a21 = dot(d2, d1);
    const float a22 = -dot(d2, d2);
    const V3 w = sub(p1, p2);
    const float b1 = -dot(d1, w);
    const float b2 = -dot(d2, w);
    const float det = a11 * a22 - a12 * a21;
    if (det * det < 1000.0f * FLT_MIN) {
        const float s1 = dot(sub(p2, p1), d1) / dot(d1, d1);
        result.point1 = mul_add(p1, s1, d1);
        result.fraction1 = s1;
        result.point2 = p2;
        result.fraction2 = 0.0f;
        return result;
    }
    const float s1 = (a22 * b1 - a12 * b2) / det;
    const float s2 = (a11 * b2 - a21 * b1) / det;
    result.point1 = mul_add(p1, s1, d1);
    result.fraction1 = s1;
    result.point2 = mul_add(p2, s2, d2);
    result.fraction2 = s2;
    return result;
}

SegmentDistance segment_distance(V3 p1, V3 q1, V3 p2, V3 q2) {
    SegmentDistance result;
    const V3 d1 = sub(q1, p1);
    const V3 d2 = sub(q2, p2);
    const V3 r = sub(p1, p2);
    const float a = dot(d1, d1);
    const float b = dot(d1, d2);
    const float c = dot(d1, r);
    const float e = dot(d2, d2);
    const float f = dot(d2, r);

    if (a < 100.0f * FLT_EPSILON && e < 100.0f * FLT_EPSILON) {
        result = {p1, p2, 0.0f, 0.0f};
        return result;
    }
    if (a < 100.0f * FLT_EPSILON) {
        const float s2 = scalar::clamp(f / e, 0.0f, 1.0f);
        result = {p1, mul_add(p2, s2, d2), 0.0f, s2};
        return result;
    }
    if (e < 100.0f * FLT_EPSILON) {
        const float s1 = scalar::clamp(-c / a, 0.0f, 1.0f);
        result = {mul_add(p1, s1, d1), p2, s1, 0.0f};
        return result;
    }

    const float denom = a * e - b * b;
    float s1 = denom > 1000.0f * FLT_MIN ? scalar::clamp((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
    float s2 = (b * s1 + f) / e;
    if (s2 < 0.0f) {
        s1 = scalar::clamp(-c / a, 0.0f, 1.0f);
        s2 = 0.0f;
    } else if (s2 > 1.0f) {
        s1 = scalar::clamp((b - c) / a, 0.0f, 1.0f);
        s2 = 1.0f;
    }
    result = {mul_add(p1, s1, d1), mul_add(p2, s2, d2), s1, s2};
    return result;
}

inline bool is_within_segments(const SegmentDistance &result) {
    return 0.0f <= result.fraction1 && result.fraction1 <= 1.0f && 0.0f <= result.fraction2 && result.fraction2 <= 1.0f;
}

V3 arbitrary_perpendicular(V3 v) {
    if (v.x < -0.5f || 0.5f < v.x) {
        const float a = 0.67f, b = -0.42f;
        return normalize({a * v.y + b * v.z, -a * v.x, -b * v.x});
    }
    if (v.y < -0.5f || 0.5f < v.y) {
        const float a = 0.67f, c = -0.42f;
        return normalize({a * v.y, -a * v.x + c * v.z, -c * v.y});
    }
    const float a = 0.67f, b = -0.42f;
    return normalize({a * v.z, b * v.z, -a * v.x - b * v.y});
}

int point_support(const V3 *points, int count, V3 axis) {
    int best = 0;
    float best_dot = dot(points[0], axis);
    for (int i = 1; i < count; i++) {
        const float d = dot(points[i], axis);
        if (d > best_dot) {
            best_dot = d;
            best = i;
        }
    }
    return best;
}

int find_support_vertex(const Polytope &p, V3 direction) { return (int)polytope::find_support_vertex(p, f3(direction)); }
int find_support_face(const Polytope &p, V3 direction) { return (int)polytope::find_support_face(p, f3(direction)); }

/* closest points between a polytope and a point or segment */

Vec3f polytope_support(Support &support, Vec3f direction) {
    const Polytope &p = *static_cast<const Polytope *>(support.user.data);
    Float3 d;
    vec3f::store(d, direction);
    return vec3f::load(p.points[polytope::find_support_vertex(p, d)]);
}

struct Distance {
    V3 point_a;
    V3 point_b;
    V3 normal;
    float distance;
};

/** the closest points of a polytope and the core of b, a point or a segment of b's frame, beyond `max_distance` as FLT_MAX */
Distance polytope_distance(const Polytope &a, const V3 *core_b, int count_b, const Mat4f &b_in_a, float max_distance,
                           GjkCache *cache) {
    Support support_a;
    support_a.get_support = polytope_support;
    support_a.has_transform = false;
    support_a.add_radius = 0.0f;
    support_a.radius = 0.0f;
    support_a.user.data = &a;

    Support support_b;
    if (count_b == 1) {
        support::set_point_support(support_b, vec3f::make(core_b[0].x, core_b[0].y, core_b[0].z));
    } else {
        const Vec3f segment[2] = {vec3f::make(core_b[0].x, core_b[0].y, core_b[0].z), vec3f::make(core_b[1].x, core_b[1].y, core_b[1].z)};
        support::set_polygon_support(support_b, segment, 2);
    }
    support_b.has_transform = true;
    support_b.transform = b_in_a;

    Simplex start;
    start.size = 0;
    if (cache != nullptr) gjk::restore_cache(start, *cache, b_in_a);

    Vec3f direction = vec3f::subtract(mat4f::get_translation(b_in_a), vec3f::load(a.center));
    if (vec3f::squared_length(direction) < 1e-12f) direction = vec3f::make(1.0f, 0.0f, 0.0f);

    GjkClosestPoints closest = gjk::create_gjk_closest_points();
    gjk::closest_points(closest, support_a, support_b, 100.0f * FLT_EPSILON, direction, max_distance * max_distance,
                        start.size > 0 ? &start : nullptr);
    if (cache != nullptr) gjk::store_cache(*cache, closest.simplex, b_in_a);

    Distance out;
    Float3 pa, pb;
    vec3f::store(pa, closest.point_a);
    vec3f::store(pb, closest.point_b);
    out.point_a = v3(pa);
    out.point_b = v3(pb);
    if (closest.squared_distance == scalar::FLOAT_MAX) {
        out.distance = FLT_MAX;
        out.normal = {0.0f, 0.0f, 0.0f};
        return out;
    }
    out.distance = scalar::sqrt(closest.squared_distance);
    out.normal = out.distance > 0.0f ? mul(1.0f / out.distance, sub(out.point_b, out.point_a)) : V3{0.0f, 0.0f, 0.0f};
    return out;
}

/* polytope clipping */

int clip_segment(ClipVertex segment[2], PlaneV plane) {
    int count = 0;
    const ClipVertex vertex1 = segment[0];
    const ClipVertex vertex2 = segment[1];
    const float distance1 = plane_separation(plane, vertex1.position);
    const float distance2 = plane_separation(plane, vertex2.position);
    if (distance1 <= 0.0f) segment[count++] = vertex1;
    if (distance2 <= 0.0f) segment[count++] = vertex2;
    if (distance1 * distance2 < 0.0f) {
        const float t = distance1 / (distance1 - distance2);
        segment[count].position = add(mul(1.0f - t, vertex1.position), mul(t, vertex2.position));
        segment[count].pair = distance1 > 0.0f ? vertex1.pair : vertex2.pair;
        count++;
    }
    return count;
}

int clip_segment_to_polytope_face(ClipVertex segment[2], const Polytope &p, int face) {
    const PlaneV ref_plane = plane_at(p, face);
    const int first = p.face_edge[face];
    int edge_index = first;
    do {
        const Polytope::HalfEdge &edge = p.edges[edge_index];
        const int next_index = edge.next;
        const V3 vertex1 = point_at(p, edge.origin);
        const V3 binormal = cross(edge_tangent(p, edge_index), ref_plane.normal);
        if (clip_segment(segment, plane_from_normal_and_point(binormal, vertex1)) < 2) return 0;
        edge_index = next_index;
    } while (edge_index != first);
    return 2;
}

int find_incident_face(const Polytope &p, V3 ref_normal, int vertex_index) {
    int min_edge_index = -1;
    float min_edge_projection = FLT_MAX;
    if (p.vertex_fan_start != nullptr) {
        const uint16_t *fan = p.vertex_fan_edges + p.vertex_fan_start[vertex_index];
        const uint16_t *end = p.vertex_fan_edges + p.vertex_fan_start[vertex_index + 1];
        for (; fan != end; ++fan) {
            const float projection = scalar::abs(dot(v3(p.edge_tangents[*fan]), ref_normal));
            if (projection < min_edge_projection) {
                min_edge_index = *fan;
                min_edge_projection = projection;
            }
        }
    } else {
        int edge_index = p.vertex_edge[vertex_index];
        const int first = edge_index;
        do {
            const Polytope::HalfEdge &twin = p.edges[p.edges[edge_index].twin];
            const float projection = scalar::abs(dot(edge_tangent(p, edge_index), ref_normal));
            if (projection < min_edge_projection) {
                min_edge_index = edge_index;
                min_edge_projection = projection;
            }
            edge_index = twin.next;
        } while (edge_index != first);
    }

    const Polytope::HalfEdge &min_edge = p.edges[min_edge_index];
    const int face1 = min_edge.face;
    const int face2 = p.edges[min_edge.twin].face;
    return dot(plane_at(p, face1).normal, ref_normal) < dot(plane_at(p, face2).normal, ref_normal) ? face1 : face2;
}

int clip_polygon(ClipVertex *out, int capacity, const ClipVertex *polygon, int count, PlaneV clip_plane, int edge) {
    const ClipVertex *vertex1 = &polygon[count - 1];
    float distance1 = plane_separation(clip_plane, vertex1->position);
    int out_count = 0;
    for (int index = 0; index < count && out_count <= capacity - 2; ++index) {
        const ClipVertex *vertex2 = &polygon[index];
        const float distance2 = plane_separation(clip_plane, vertex2->position);
        if (distance2 <= 0.0f) {
            if (distance1 > 0.0f) {
                const float fraction = distance1 / (distance1 - distance2);
                ClipVertex vertex;
                vertex.position = mul_add(vertex1->position, fraction, sub(vertex2->position, vertex1->position));
                vertex.pair = vertex1->pair;
                vertex.pair.owner1 = OWNER_A;
                vertex.pair.index1 = (uint16_t)edge;
                out[out_count++] = vertex;
            }
            out[out_count++] = *vertex2;
        } else if (distance1 <= 0.0f) {
            const float fraction = distance1 / (distance1 - distance2);
            ClipVertex vertex;
            vertex.position = mul_add(vertex1->position, fraction, sub(vertex2->position, vertex1->position));
            vertex.pair = vertex2->pair;
            vertex.pair.owner2 = OWNER_A;
            vertex.pair.index2 = (uint16_t)edge;
            out[out_count++] = vertex;
        }
        vertex1 = vertex2;
        distance1 = distance2;
    }
    return out_count;
}

void reduce_points(LocalManifold &manifold, ClipPoint *points, int count, float speculative_distance) {
    if (count <= 4) {
        for (int i = 0; i < count; ++i) set_point(manifold, (uint32_t)i, points[i].point, points[i].separation, feature_id(points[i].pair));
        manifold.count = (uint32_t)count;
        return;
    }

    const V3 normal = v3(manifold.normal);
    const float tol_sqr = speculative_distance * speculative_distance;
    const float bias = 0.95f;
    ClipPoint kept[4];

    int best_index = NULL_INDEX;
    float best_score = -FLT_MAX;
    const V3 search_direction = arbitrary_perpendicular(normal);
    for (int index = 0; index < count; ++index) {
        const ClipPoint &pt = points[index];
        if (pt.separation > speculative_distance) continue;
        const float score = -pt.separation + dot(search_direction, pt.point);
        if (bias * score > best_score) {
            best_index = index;
            best_score = score;
        }
    }

    manifold.count = 0;
    if (best_index == NULL_INDEX) return;

    kept[0] = points[best_index];
    int kept_count = 1;
    points[best_index] = points[count - 1];
    count -= 1;

    const V3 a = kept[0].point;
    best_score = 0.0f;
    best_index = NULL_INDEX;
    for (int index = 0; index < count; ++index) {
        const V3 d = sub(points[index].point, a);
        const V3 v = mul_sub(d, dot(d, normal), normal);
        const float separation = scalar::max(0.0f, -points[index].separation);
        const float score = length_squared(v) + 4.0f * separation * separation;
        if (bias * score > best_score) {
            best_score = score;
            best_index = index;
        }
    }

    if (best_score >= tol_sqr) {
        kept[kept_count++] = points[best_index];
        points[best_index] = points[count - 1];
        count -= 1;

        const V3 b = kept[1].point;
        best_score = tol_sqr;
        best_index = NULL_INDEX;
        float best_signed_area = 0.0f;
        const V3 ba = sub(b, a);
        for (int index = 0; index < count; ++index) {
            const float signed_area = dot(normal, cross(ba, sub(points[index].point, a)));
            const float score = scalar::abs(signed_area);
            if (bias * score >= best_score) {
                best_score = score;
                best_index = index;
                best_signed_area = signed_area;
            }
        }

        if (best_index != NULL_INDEX) {
            kept[kept_count++] = points[best_index];
            points[best_index] = points[count - 1];
            count -= 1;

            const V3 c = kept[2].point;
            best_score = tol_sqr;
            best_index = NULL_INDEX;
            const float sign = best_signed_area < 0.0f ? -1.0f : 1.0f;
            for (int index = 0; index < count; ++index) {
                const V3 p = points[index].point;
                const float u1 = sign * dot(normal, cross(sub(p, a), ba));
                const float u2 = sign * dot(normal, cross(sub(p, b), sub(c, b)));
                const float u3 = sign * dot(normal, cross(sub(p, c), sub(a, c)));
                const float score = scalar::max(u1, scalar::max(u2, u3));
                if (bias * score > best_score) {
                    best_score = score;
                    best_index = index;
                }
            }
            if (best_index != NULL_INDEX) kept[kept_count++] = points[best_index];
        }
    }

    for (int i = 0; i < kept_count; i++) set_point(manifold, (uint32_t)i, kept[i].point, kept[i].separation, feature_id(kept[i].pair));
    manifold.count = (uint32_t)kept_count;
}

int build_polygon(ClipVertex *out, const Xf &transform, const Polytope &p, int face) {
    const int first = p.face_edge[face];
    int edge_index = first;
    int count = 0;
    do {
        const int next_index = p.edges[edge_index].next;
        ClipVertex vertex;
        vertex.position = transform_point(transform, point_at(p, p.edges[next_index].origin));
        vertex.pair = make_pair(OWNER_B, edge_index, OWNER_B, next_index);
        out[count++] = vertex;
        edge_index = next_index;
    } while (edge_index != first && count < (int)MAX_CLIP_POINTS);
    return count;
}

bool build_face_a_contact(LocalManifold &manifold, const Polytope &a, const Polytope &b, const Xf &b_to_a, SeparatingAxis query,
                          SatCache &cache, float speculative_distance) {
    const int ref_face = query.index_a;
    const PlaneV ref_plane = plane_at(a, ref_face);
    const int inc_face = find_incident_face(b, inv_rotate(b_to_a.q, ref_plane.normal), query.index_b);

    ClipVertex buffer1[MAX_CLIP_POINTS], buffer2[MAX_CLIP_POINTS];
    int point_count = build_polygon(buffer1, b_to_a, b, inc_face);
    ClipVertex *input = buffer1;
    ClipVertex *output = buffer2;

    const int first = a.face_edge[ref_face];
    int edge_index = first;
    do {
        const int next_index = a.edges[edge_index].next;
        const V3 vertex1 = point_at(a, a.edges[edge_index].origin);
        const V3 binormal = cross(edge_tangent(a, edge_index), ref_plane.normal);
        point_count = clip_polygon(output, (int)MAX_CLIP_POINTS, input, point_count, plane_from_normal_and_point(binormal, vertex1), edge_index);
        ClipVertex *swap = output;
        output = input;
        input = swap;
        if (point_count < 3) {
            cache = create_sat_cache();
            return false;
        }
        edge_index = next_index;
    } while (edge_index != first);

    if (point_count > (int)MAX_CLIP_POINTS) point_count = (int)MAX_CLIP_POINTS;

    ClipPoint points[MAX_CLIP_POINTS];
    float min_separation = FLT_MAX;
    manifold.normal = f3(ref_plane.normal);
    for (int i = 0; i < point_count; ++i) {
        const float separation = plane_separation(ref_plane, input[i].position);
        points[i].point = mul_sub(input[i].position, 0.5f * separation, ref_plane.normal);
        points[i].separation = separation;
        points[i].pair = input[i].pair;
        min_separation = scalar::min(min_separation, separation);
    }

    if (min_separation >= speculative_distance) {
        cache = create_sat_cache();
        return false;
    }

    reduce_points(manifold, points, point_count, speculative_distance);

    cache.separation = min_separation;
    cache.type = Axis::FACE_A;
    cache.index_a = (uint16_t)query.index_a;
    cache.index_b = (uint16_t)query.index_b;
    return true;
}

bool build_face_b_contact(LocalManifold &manifold, const Polytope &a, const Polytope &b, const Xf &b_to_a, SeparatingAxis query,
                          SatCache &cache, float speculative_distance) {
    const SeparatingAxis flipped = {neg(query.normal), query.separation, query.index_b, query.index_a, Axis::FACE_A};
    if (!build_face_a_contact(manifold, b, a, invert(b_to_a), flipped, cache, speculative_distance)) {
        cache = create_sat_cache();
        return false;
    }

    manifold.normal = f3(neg(rotate(b_to_a.q, v3(manifold.normal))));
    for (uint32_t i = 0; i < manifold.count; ++i) {
        ManifoldPoint &pt = manifold.points[i];
        pt.point = f3(transform_point(b_to_a, v3(pt.point)));
        const uint32_t id = pt.feature_id;
        pt.feature_id = flip_feature_id(id);
    }

    cache.type = Axis::FACE_B;
    cache.index_a = (uint16_t)query.index_a;
    cache.index_b = (uint16_t)query.index_b;
    return true;
}

bool build_edge_contact(LocalManifold &manifold, const Polytope &a, const Polytope &b, const Xf &b_to_a, SeparatingAxis query,
                        SatCache &cache) {
    const Polytope::HalfEdge &edge_a = a.edges[query.index_a];
    const V3 pa = point_at(a, edge_a.origin);
    const V3 ea = sub(point_at(a, a.edges[edge_a.twin].origin), pa);

    const Polytope::HalfEdge &edge_b = b.edges[query.index_b];
    const V3 pb = transform_point(b_to_a, point_at(b, edge_b.origin));
    const V3 eb = sub(transform_point(b_to_a, point_at(b, b.edges[edge_b.twin].origin)), pb);

    const SegmentDistance result = line_distance(pa, ea, pb, eb);
    if (!is_within_segments(result)) {
        cache = create_sat_cache();
        return false;
    }

    const float separation = dot(query.normal, sub(result.point2, result.point1));
    manifold.normal = f3(query.normal);
    manifold.count = 1;
    set_point(manifold, 0, mul(0.5f, add(result.point1, result.point2)), separation,
              feature_id(make_pair(OWNER_A, query.index_a, OWNER_B, query.index_b)));

    cache.separation = separation;
    cache.type = Axis::EDGE_PAIR;
    cache.index_a = (uint16_t)query.index_a;
    cache.index_b = (uint16_t)query.index_b;
    return true;
}

/* separating axis search */

inline float face_separation(V3 direction, float plane_separation_value, const Polytope &p, int *vertex_index) {
    int best = 0;
    float best_dot = -FLT_MAX;
    for (uint32_t i = 0; i < p.vertex_count; i++) {
        const float d = direction.x * p.points[i].x + direction.y * p.points[i].y + direction.z * p.points[i].z;
        if (d > best_dot) {
            best_dot = d;
            best = (int)i;
        }
    }
    *vertex_index = best;
    return plane_separation_value - best_dot;
}

inline void face_dots(const Polytope &p, V3 d, float *dots) {
    for (uint32_t i = 0; i < p.face_count; i++) dots[i] = p.planes[i].x * d.x + p.planes[i].y * d.y + p.planes[i].z * d.z;
}

inline int test_edge_candidate(float a1, float a2, float c, float bound) {
    const float hi = scalar::max(a1, a2);
    const float lo = scalar::min(a1, a2);
    const int exterior = hi >= bound;
    const float u = lo - c * hi;
    const int max_is_interior = u >= 0.0f;
    const float s = 1.0f - c * c;
    const float bound_term = (bound - hi) * (bound + hi);
    const int max_beats_bound = u * u >= bound_term * s;
    const int nearly_parallel = s < PARALLEL_TOLERANCE;
    const int interior = max_is_interior & (max_beats_bound | nearly_parallel);
    return exterior | interior;
}

inline void face_plane_separations(const Polytope &p, V3 other_center, float *separations) {
    for (uint32_t i = 0; i < p.face_count; i++) separations[i] = plane_separation(plane_at(p, (int)i), other_center);
}

int filter_edge_candidates(const Polytope &p, const float *plane_separations, float bound, int *edge_indices, int count) {
    int kept = 0;
    for (int k = 0; k < count; ++k) {
        const int i = edge_indices[k];
        edge_indices[kept] = i;
        kept += test_edge_candidate(plane_separations[p.edges[i].face], plane_separations[p.edges[i + 1].face], p.edge_cosines[i >> 1],
                                    bound);
    }
    return kept;
}

AxisQuery compute_separating_axis(const Polytope &a, const Polytope &b, const Xf &xf_b, float speculative_distance) {
    const Rot &r = xf_b.q;
    const Rot inv_r = transpose(r);

    AxisQuery res;
    res.face_a = {{0, 0, 0}, -scalar::INF, NULL_INDEX, NULL_INDEX, Axis::FACE_A};
    res.face_b = {{0, 0, 0}, -scalar::INF, NULL_INDEX, NULL_INDEX, Axis::FACE_B};
    res.edge = {{0, 0, 0}, -scalar::INF, NULL_INDEX, NULL_INDEX, Axis::EDGE_PAIR};
    res.separated_feature = Axis::INVALID;

    const int face_count_a = (int)a.face_count;
    const V3 delta_center = sub(add(rotate(r, v3(b.center)), xf_b.p), v3(a.center));
    const float center_distance = length(delta_center);
    const float radius = a.inner_radius + b.inner_radius;
    const float radius_bound = radius - (LINEAR_SLOP + 0.001f * (center_distance + radius));

    float dot_a[polytope::MAX_FACES];
    face_dots(a, delta_center, dot_a);
    int seed_index_a = 0;
    for (int i = 1; i < face_count_a; ++i) {
        if (dot_a[i] > dot_a[seed_index_a]) seed_index_a = i;
    }

    int seed_vertex_b = 0;
    float seed_separation_a;
    {
        const PlaneV plane = plane_at(a, seed_index_a);
        seed_separation_a = face_separation(neg(rotate(inv_r, plane.normal)), dot(plane.normal, xf_b.p) - plane.offset, b, &seed_vertex_b);
    }
    const float floor_a = scalar::min(seed_separation_a, speculative_distance);

    for (int i = 0; i < face_count_a; ++i) {
        if (dot_a[i] - radius_bound < scalar::max(floor_a, res.face_a.separation)) continue;
        const PlaneV plane = plane_at(a, i);
        int vertex_index = seed_vertex_b;
        float separation = seed_separation_a;
        if (i != seed_index_a) {
            separation = face_separation(neg(rotate(inv_r, plane.normal)), dot(plane.normal, xf_b.p) - plane.offset, b, &vertex_index);
        }
        if (separation > res.face_a.separation) {
            res.face_a.normal = plane.normal;
            res.face_a.separation = separation;
            res.face_a.index_a = i;
            res.face_a.index_b = vertex_index;
            if (separation > speculative_distance) {
                res.separated_feature = Axis::FACE_A;
                return res;
            }
        }
    }

    const int face_count_b = (int)b.face_count;
    float dot_b[polytope::MAX_FACES];
    face_dots(b, neg(rotate(inv_r, delta_center)), dot_b);
    int seed_index_b = 0;
    for (int i = 1; i < face_count_b; ++i) {
        if (dot_b[i] > dot_b[seed_index_b]) seed_index_b = i;
    }

    int seed_vertex_a = 0;
    float seed_separation_b;
    {
        const PlaneV plane = plane_at(b, seed_index_b);
        const V3 direction = neg(rotate(r, plane.normal));
        seed_separation_b = face_separation(direction, dot(direction, xf_b.p) - plane.offset, a, &seed_vertex_a);
    }
    const float floor_b = scalar::min(scalar::max(seed_separation_b, res.face_a.separation), speculative_distance);

    for (int i = 0; i < face_count_b; ++i) {
        if (dot_b[i] - radius_bound < scalar::max(floor_b, res.face_b.separation)) continue;
        const PlaneV plane = plane_at(b, i);
        const V3 direction = neg(rotate(r, plane.normal));
        int vertex_index = seed_vertex_a;
        float separation = seed_separation_b;
        if (i != seed_index_b) separation = face_separation(direction, dot(direction, xf_b.p) - plane.offset, a, &vertex_index);
        if (separation > res.face_b.separation) {
            res.face_b.normal = direction;
            res.face_b.separation = separation;
            res.face_b.index_a = vertex_index;
            res.face_b.index_b = i;
            if (separation > speculative_distance) {
                res.separated_feature = Axis::FACE_B;
                return res;
            }
        }
    }

    int edge_indices_a[polytope::MAX_EDGES];
    int edge_indices_b[polytope::MAX_EDGES];
    int na = 0, nb = 0;

    const float max_face_separation = scalar::max(res.face_a.separation, res.face_b.separation);
    const float bound_slack = radius - radius_bound;
    const float threshold_a = max_face_separation + b.inner_radius - bound_slack;
    const float threshold_b = max_face_separation + a.inner_radius - bound_slack;

    const V3 center_b_in_a = add(rotate(r, v3(b.center)), xf_b.p);
    const V3 center_a_in_b = rotate(inv_r, sub(v3(a.center), xf_b.p));

    float plane_dot_a[polytope::MAX_FACES];
    float plane_dot_b[polytope::MAX_FACES];
    face_plane_separations(a, center_b_in_a, plane_dot_a);
    face_plane_separations(b, center_a_in_b, plane_dot_b);

    for (int i = 0; i < (int)a.half_edge_count; i += 2) {
        edge_indices_a[na] = i;
        na += test_edge_candidate(plane_dot_a[a.edges[i].face], plane_dot_a[a.edges[i + 1].face], a.edge_cosines[i >> 1], threshold_a);
    }
    for (int i = 0; i < (int)b.half_edge_count; i += 2) {
        edge_indices_b[nb] = i;
        nb += test_edge_candidate(plane_dot_b[b.edges[i].face], plane_dot_b[b.edges[i + 1].face], b.edge_cosines[i >> 1], threshold_b);
    }

    if (nb * ((na + 3) >> 2) >= EDGE_PROBE_MIN_TESTS) {
        const float probe_bound = max_face_separation - (0.1f * LINEAR_SLOP + 0.001f * scalar::abs(center_distance + radius));
        const int vertex_b = res.face_a.index_b != NULL_INDEX ? res.face_a.index_b : seed_vertex_b;
        face_plane_separations(a, add(rotate(r, point_at(b, vertex_b)), xf_b.p), plane_dot_a);
        na = filter_edge_candidates(a, plane_dot_a, probe_bound, edge_indices_a, na);
        const int vertex_a = res.face_b.index_a != NULL_INDEX ? res.face_b.index_a : seed_vertex_a;
        face_plane_separations(b, rotate(inv_r, sub(point_at(a, vertex_a), xf_b.p)), plane_dot_b);
        nb = filter_edge_candidates(b, plane_dot_b, probe_bound, edge_indices_b, nb);
    }

    if (na == 0 || nb == 0) return res;

    const float squared_tolerance = PARALLEL_EDGE_TOLERANCE * PARALLEL_EDGE_TOLERANCE;
    const float eps = -LINEAR_SLOP * LINEAR_SLOP;

    for (int j = 0; j < nb; ++j) {
        const Polytope::HalfEdge &edge = b.edges[edge_indices_b[j]];
        const Polytope::HalfEdge &twin = b.edges[edge_indices_b[j] + 1];
        const V3 c_n = neg(rotate(r, plane_at(b, edge.face).normal));
        const V3 d_n = neg(rotate(r, plane_at(b, twin.face).normal));
        const V3 bv0 = neg(transform_point(xf_b, point_at(b, edge.origin)));
        const V3 bv1 = neg(transform_point(xf_b, point_at(b, twin.origin)));
        const V3 dc = sub(bv1, bv0);

        for (int i = 0; i < na; ++i) {
            const Polytope::HalfEdge &edge_a = a.edges[edge_indices_a[i]];
            const Polytope::HalfEdge &twin_a = a.edges[edge_indices_a[i] + 1];
            const V3 av0 = point_at(a, edge_a.origin);
            const V3 d = sub(point_at(a, twin_a.origin), av0);

            const float cba = dot(c_n, d);
            const float dba = dot(d_n, d);
            if (cba * dba >= eps) continue;

            const float adc = dot(plane_at(a, edge_a.face).normal, dc);
            const float bdc = dot(plane_at(a, twin_a.face).normal, dc);
            if (adc * bdc >= eps || cba * bdc >= eps) continue;

            if (scalar::max(cba * cba, dba * dba) <= squared_tolerance * length_squared(d)) continue;

            const float t = -cba / (dba - cba);
            V3 n = mul_add(c_n, t, sub(d_n, c_n));
            n = mul(1.0f / length(n), n);

            const float separation = -dot(add(av0, bv0), n);
            if (separation > res.edge.separation) {
                res.edge.normal = n;
                res.edge.separation = separation;
                res.edge.index_a = edge_indices_a[i];
                res.edge.index_b = edge_indices_b[j];
                if (separation > speculative_distance) {
                    res.separated_feature = Axis::EDGE_PAIR;
                    return res;
                }
            }
        }
    }

    return res;
}

/* the same search four lanes at a time, for polytopes with many features */

struct V3W {
    V128 x, y, z;
};

inline V3W splat_w(V3 v) { return {v4f::splat(v.x), v4f::splat(v.y), v4f::splat(v.z)}; }
inline V3W load_w(const float *x, const float *y, const float *z) { return {v4f::load4(x), v4f::load4(y), v4f::load4(z)}; }
inline V128 dot_w(const V3W &a, const V3W &b) { return v4f::add(v4f::add(v4f::mul(a.x, b.x), v4f::mul(a.y, b.y)), v4f::mul(a.z, b.z)); }

inline float horizontal_max(V128 v) {
    V128 m = v4f::max(v, v4f::shuffle<2, 3, 0, 1>(v));
    m = v4f::max(m, v4f::shuffle<1, 0, 3, 2>(m));
    return v4f::lane<0>(m);
}

inline int first_index_equal(const float *values, uint32_t stride, float target) {
    const V128 target_w = v4f::splat(target);
    for (uint32_t i = 0; i < stride; i += 4) {
        const uint32_t mask = v4f::bitmask(v4f::eq(v4f::load4(values + i), target_w));
        if (mask != 0) return (int)(i + (uint32_t)__builtin_ctz(mask));
    }
    return 0;
}

inline float face_separation_wide(V3 direction, float plane_separation_value, const Polytope &p, int *vertex_index) {
    const float *vx = p.soa_points;
    const float *vy = vx + p.point_stride;
    const float *vz = vy + p.point_stride;
    const V3W d = splat_w(direction);
    alignas(16) float dots[polytope::MAX_VERTICES];
    V128 best = v4f::splat(-FLT_MAX);
    for (uint32_t i = 0; i < p.point_stride; i += 4) {
        const V128 values = dot_w(d, load_w(vx + i, vy + i, vz + i));
        v4f::store4(dots + i, values);
        best = v4f::max(best, values);
    }
    const float best_dot = horizontal_max(best);
    *vertex_index = first_index_equal(dots, p.point_stride, best_dot);
    return plane_separation_value - best_dot;
}

inline float support_dots_wide(V3 direction, const Polytope &p, float *dots) {
    const float *vx = p.soa_points;
    const float *vy = vx + p.point_stride;
    const float *vz = vy + p.point_stride;
    const V3W d = splat_w(direction);
    V128 best = v4f::splat(-FLT_MAX);
    for (uint32_t i = 0; i < p.point_stride; i += 4) {
        const V128 values = dot_w(d, load_w(vx + i, vy + i, vz + i));
        v4f::store4(dots + i, values);
        best = v4f::max(best, values);
    }
    return horizontal_max(best);
}

inline V128 edge_candidate_w(V128 a1, V128 a2, V128 c, V128 bound) {
    const V128 hi = v4f::max(a1, a2);
    const V128 lo = v4f::min(a1, a2);
    const V128 exterior = v4f::ge(hi, bound);
    const V128 u = v4f::sub(lo, v4f::mul(c, hi));
    const V128 max_is_interior = v4f::ge(u, v4f::zero());
    const V128 s = v4f::sub(v4f::splat(1.0f), v4f::mul(c, c));
    const V128 bound_term = v4f::mul(v4f::sub(bound, hi), v4f::add(bound, hi));
    const V128 max_beats_bound = v4f::ge(v4f::mul(u, u), v4f::mul(bound_term, s));
    const V128 nearly_parallel = v4f::lt(s, v4f::splat(PARALLEL_TOLERANCE));
    return v4f::bit_or(exterior, v4f::bit_and(max_is_interior, v4f::bit_or(max_beats_bound, nearly_parallel)));
}

inline int cull_edges_wide(const Polytope &p, const float *plane_separations, float bound, int *edge_indices) {
    const int edge_count = (int)(p.half_edge_count >> 1);
    const V128 bound_w = v4f::splat(bound);
    int kept = 0;
    int e = 0;
    for (; e + 4 <= edge_count; e += 4) {
        const Polytope::HalfEdge *h = p.edges + 2 * e;
        const V128 a1 = v4f::make(plane_separations[h[0].face], plane_separations[h[2].face], plane_separations[h[4].face], plane_separations[h[6].face]);
        const V128 a2 = v4f::make(plane_separations[h[1].face], plane_separations[h[3].face], plane_separations[h[5].face], plane_separations[h[7].face]);
        const V128 c = v4f::load4(p.edge_cosines + e);
        const uint32_t bits = v4f::bitmask(edge_candidate_w(a1, a2, c, bound_w));
        for (int lane = 0; lane < 4; ++lane) {
            edge_indices[kept] = 2 * (e + lane);
            kept += (int)((bits >> lane) & 1u);
        }
    }
    for (; e < edge_count; ++e) {
        const int i = 2 * e;
        edge_indices[kept] = i;
        kept += test_edge_candidate(plane_separations[p.edges[i].face], plane_separations[p.edges[i + 1].face], p.edge_cosines[e], bound);
    }
    return kept;
}

inline void face_plane_separations_wide(const Polytope &p, V3 other_center, float *separations) {
    const V128 cx = v4f::splat(other_center.x), cy = v4f::splat(other_center.y), cz = v4f::splat(other_center.z);
    const float *planes = &p.planes[0].x;
    uint32_t i = 0;
    for (; i + 4 <= p.face_count; i += 4) {
        V128 x, y, z, w;
        v4f::load4x4(planes + 4 * i, x, y, z, w);
        v4f::store4(separations + i, v4f::sub(v4f::add(v4f::add(v4f::mul(x, cx), v4f::mul(y, cy)), v4f::mul(z, cz)), w));
    }
    for (; i < p.face_count; ++i) {
        const Float4 &plane = p.planes[i];
        separations[i] = plane.x * other_center.x + plane.y * other_center.y + plane.z * other_center.z - plane.w;
    }
}

inline int plane_separations_seed_wide(const Polytope &p, V3 other_center, float *separations) {
    const V128 cx = v4f::splat(other_center.x), cy = v4f::splat(other_center.y), cz = v4f::splat(other_center.z);
    const float *planes = &p.planes[0].x;
    V128 best = v4f::splat(-FLT_MAX);
    uint32_t i = 0;
    for (; i + 4 <= p.face_count; i += 4) {
        V128 x, y, z, w;
        v4f::load4x4(planes + 4 * i, x, y, z, w);
        const V128 values = v4f::sub(v4f::add(v4f::add(v4f::mul(x, cx), v4f::mul(y, cy)), v4f::mul(z, cz)), w);
        v4f::store4(separations + i, values);
        best = v4f::max(best, values);
    }
    float best_value = horizontal_max(best);
    for (; i < p.face_count; ++i) {
        const Float4 &plane = p.planes[i];
        separations[i] = plane.x * other_center.x + plane.y * other_center.y + plane.z * other_center.z - plane.w;
        best_value = scalar::max(best_value, separations[i]);
    }
    const V128 target = v4f::splat(best_value);
    const uint32_t last = p.face_count - 1;
    for (uint32_t j = 0; j < last; j += 4) {
        uint32_t mask = v4f::bitmask(v4f::eq(v4f::load4(separations + j), target));
        if (last - j < 4) mask &= (1u << (last - j)) - 1u;
        if (mask != 0) return (int)(j + (uint32_t)__builtin_ctz(mask));
    }
    return (int)last;
}

AxisQuery compute_separating_axis_wide(const Polytope &a, const Polytope &b, const Xf &xf_b, float speculative_distance) {
    const Rot &r = xf_b.q;
    const Rot inv_r = transpose(r);

    AxisQuery res;
    res.face_a = {{0, 0, 0}, -scalar::INF, NULL_INDEX, NULL_INDEX, Axis::FACE_A};
    res.face_b = {{0, 0, 0}, -scalar::INF, NULL_INDEX, NULL_INDEX, Axis::FACE_B};
    res.edge = {{0, 0, 0}, -scalar::INF, NULL_INDEX, NULL_INDEX, Axis::EDGE_PAIR};
    res.separated_feature = Axis::INVALID;

    const int face_count_a = (int)a.face_count;
    const V3 delta_center = sub(add(rotate(r, v3(b.center)), xf_b.p), v3(a.center));
    const float center_distance = length(delta_center);
    const float radius = a.inner_radius + b.inner_radius;
    const float radius_bound = radius - (LINEAR_SLOP + 0.001f * (center_distance + radius));

    const V3 center_b_in_a = add(rotate(r, v3(b.center)), xf_b.p);
    const V3 center_a_in_b = rotate(inv_r, sub(v3(a.center), xf_b.p));
    alignas(16) float plane_dot_a[polytope::MAX_FACES + 4];
    alignas(16) float plane_dot_b[polytope::MAX_FACES + 4];
    const int seed_index_a = plane_separations_seed_wide(a, center_b_in_a, plane_dot_a);
    const int seed_index_b = plane_separations_seed_wide(b, center_a_in_b, plane_dot_b);
    const float bound_slack = radius - radius_bound;

    int seed_vertex_b = 0;
    float seed_separation_a;
    {
        const PlaneV plane = plane_at(a, seed_index_a);
        seed_separation_a =
            face_separation_wide(neg(rotate(inv_r, plane.normal)), dot(plane.normal, xf_b.p) - plane.offset, b, &seed_vertex_b);
    }
    const float floor_a = scalar::min(seed_separation_a, speculative_distance);

    const V128 inner_b = v4f::splat(b.inner_radius);
    const V128 slack = v4f::splat(bound_slack);
    for (int base = 0; base < face_count_a; base += 4) {
        const V128 bound = v4f::add(v4f::sub(v4f::load4(plane_dot_a + base), inner_b), slack);
        uint32_t live = ~v4f::bitmask(v4f::lt(bound, v4f::splat(scalar::max(floor_a, res.face_a.separation)))) & 0xFu;
        if (face_count_a - base < 4) live &= (1u << (face_count_a - base)) - 1u;
        for (; live != 0; live &= live - 1) {
            const int i = base + __builtin_ctz(live);
            if (plane_dot_a[i] - b.inner_radius + bound_slack < scalar::max(floor_a, res.face_a.separation)) continue;
            const PlaneV plane = plane_at(a, i);
            int vertex_index = seed_vertex_b;
            float separation = seed_separation_a;
            alignas(16) float dots[polytope::MAX_VERTICES];
            float best_dot = 0.0f;
            if (i != seed_index_a) {
                best_dot = support_dots_wide(neg(rotate(inv_r, plane.normal)), b, dots);
                separation = dot(plane.normal, xf_b.p) - plane.offset - best_dot;
            }
            if (separation > res.face_a.separation) {
                if (i != seed_index_a) vertex_index = first_index_equal(dots, b.point_stride, best_dot);
                res.face_a.normal = plane.normal;
                res.face_a.separation = separation;
                res.face_a.index_a = i;
                res.face_a.index_b = vertex_index;
                if (separation > speculative_distance) {
                    res.separated_feature = Axis::FACE_A;
                    return res;
                }
            }
        }
    }

    const int face_count_b = (int)b.face_count;

    int seed_vertex_a = 0;
    float seed_separation_b;
    {
        const PlaneV plane = plane_at(b, seed_index_b);
        const V3 direction = neg(rotate(r, plane.normal));
        seed_separation_b = face_separation_wide(direction, dot(direction, xf_b.p) - plane.offset, a, &seed_vertex_a);
    }
    const float floor_b = scalar::min(scalar::max(seed_separation_b, res.face_a.separation), speculative_distance);

    const V128 inner_a = v4f::splat(a.inner_radius);
    for (int base = 0; base < face_count_b; base += 4) {
        const V128 bound = v4f::add(v4f::sub(v4f::load4(plane_dot_b + base), inner_a), slack);
        uint32_t live = ~v4f::bitmask(v4f::lt(bound, v4f::splat(scalar::max(floor_b, res.face_b.separation)))) & 0xFu;
        if (face_count_b - base < 4) live &= (1u << (face_count_b - base)) - 1u;
        for (; live != 0; live &= live - 1) {
            const int i = base + __builtin_ctz(live);
            if (plane_dot_b[i] - a.inner_radius + bound_slack < scalar::max(floor_b, res.face_b.separation)) continue;
            const PlaneV plane = plane_at(b, i);
            const V3 direction = neg(rotate(r, plane.normal));
            int vertex_index = seed_vertex_a;
            float separation = seed_separation_b;
            alignas(16) float dots[polytope::MAX_VERTICES];
            float best_dot = 0.0f;
            if (i != seed_index_b) {
                best_dot = support_dots_wide(direction, a, dots);
                separation = dot(direction, xf_b.p) - plane.offset - best_dot;
            }
            if (separation > res.face_b.separation) {
                if (i != seed_index_b) vertex_index = first_index_equal(dots, a.point_stride, best_dot);
                res.face_b.normal = direction;
                res.face_b.separation = separation;
                res.face_b.index_a = vertex_index;
                res.face_b.index_b = i;
                if (separation > speculative_distance) {
                    res.separated_feature = Axis::FACE_B;
                    return res;
                }
            }
        }
    }

    int edge_indices_a[polytope::MAX_EDGES + 4];
    int edge_indices_b[polytope::MAX_EDGES + 4];
    int na = 0, nb = 0;

    const float max_face_separation = scalar::max(res.face_a.separation, res.face_b.separation);
    const float threshold_a = max_face_separation + b.inner_radius - bound_slack;
    const float threshold_b = max_face_separation + a.inner_radius - bound_slack;

    na = cull_edges_wide(a, plane_dot_a, threshold_a, edge_indices_a);
    nb = cull_edges_wide(b, plane_dot_b, threshold_b, edge_indices_b);

    if (nb * ((na + 3) >> 2) >= EDGE_PROBE_MIN_TESTS) {
        const float probe_bound = max_face_separation - (0.1f * LINEAR_SLOP + 0.001f * scalar::abs(center_distance + radius));
        const int vertex_b = res.face_a.index_b != NULL_INDEX ? res.face_a.index_b : seed_vertex_b;
        face_plane_separations_wide(a, add(rotate(r, point_at(b, vertex_b)), xf_b.p), plane_dot_a);
        na = filter_edge_candidates(a, plane_dot_a, probe_bound, edge_indices_a, na);
        const int vertex_a = res.face_b.index_a != NULL_INDEX ? res.face_b.index_a : seed_vertex_a;
        face_plane_separations_wide(b, rotate(inv_r, sub(point_at(a, vertex_a), xf_b.p)), plane_dot_b);
        nb = filter_edge_candidates(b, plane_dot_b, probe_bound, edge_indices_b, nb);
    }

    if (na == 0 || nb == 0) return res;

    constexpr int NE = (int)polytope::MAX_EDGES + 4;
    alignas(16) float a_n0x[NE], a_n0y[NE], a_n0z[NE], a_n1x[NE], a_n1y[NE], a_n1z[NE];
    alignas(16) float a_dx[NE], a_dy[NE], a_dz[NE], a_v0x[NE], a_v0y[NE], a_v0z[NE], a_tol[NE];

    const float squared_tolerance = PARALLEL_EDGE_TOLERANCE * PARALLEL_EDGE_TOLERANCE;
    for (int k = 0; k < na; ++k) {
        const Polytope::HalfEdge &edge = a.edges[edge_indices_a[k]];
        const Polytope::HalfEdge &twin = a.edges[edge_indices_a[k] + 1];
        const V3 n0 = plane_at(a, edge.face).normal;
        const V3 n1 = plane_at(a, twin.face).normal;
        const V3 v0 = point_at(a, edge.origin);
        const V3 v1 = point_at(a, twin.origin);
        a_n0x[k] = n0.x;
        a_n0y[k] = n0.y;
        a_n0z[k] = n0.z;
        a_n1x[k] = n1.x;
        a_n1y[k] = n1.y;
        a_n1z[k] = n1.z;
        a_dx[k] = v1.x - v0.x;
        a_dy[k] = v1.y - v0.y;
        a_dz[k] = v1.z - v0.z;
        a_v0x[k] = v0.x;
        a_v0y[k] = v0.y;
        a_v0z[k] = v0.z;
        a_tol[k] = squared_tolerance * (a_dx[k] * a_dx[k] + a_dy[k] * a_dy[k] + a_dz[k] * a_dz[k]);
    }
    for (int k = na; k < ((na + 3) & ~3); ++k) {
        a_n0x[k] = a_n0y[k] = a_n0z[k] = a_n1x[k] = a_n1y[k] = a_n1z[k] = 0.0f;
        a_dx[k] = a_dy[k] = a_dz[k] = a_v0x[k] = a_v0y[k] = a_v0z[k] = 0.0f;
        a_tol[k] = 0.0f;
    }

    const V128 eps = v4f::splat(-LINEAR_SLOP * LINEAR_SLOP);
    const V128 inf = v4f::splat(scalar::INF);
    const V128 one = v4f::splat(1.0f);

    for (int j = 0; j < nb; ++j) {
        const Polytope::HalfEdge &edge = b.edges[edge_indices_b[j]];
        const Polytope::HalfEdge &twin = b.edges[edge_indices_b[j] + 1];
        const V3 nc = neg(rotate(r, plane_at(b, edge.face).normal));
        const V3 nd = neg(rotate(r, plane_at(b, twin.face).normal));
        const V3 pb = neg(transform_point(xf_b, point_at(b, edge.origin)));
        const V3 qb = neg(transform_point(xf_b, point_at(b, twin.origin)));

        const V3W c_w = splat_w(nc);
        const V3W d_w = splat_w(nd);
        const V3W dc_w = splat_w(sub(qb, pb));
        const V3W bv0_w = splat_w(pb);
        const V3W dmc_w = splat_w(sub(nd, nc));

        for (int i = 0; i < na; i += 4) {
            const V3W n0 = load_w(a_n0x + i, a_n0y + i, a_n0z + i);
            const V3W n1 = load_w(a_n1x + i, a_n1y + i, a_n1z + i);
            const V3W d = load_w(a_dx + i, a_dy + i, a_dz + i);
            const V3W av0 = load_w(a_v0x + i, a_v0y + i, a_v0z + i);
            const V128 tol = v4f::load4(a_tol + i);

            const V128 cba = dot_w(c_w, d);
            const V128 dba = dot_w(d_w, d);
            const V128 adc = dot_w(n0, dc_w);
            const V128 bdc = dot_w(n1, dc_w);

            const V128 m1 = v4f::lt(v4f::mul(cba, dba), eps);
            const V128 m2 = v4f::lt(v4f::mul(adc, bdc), eps);
            const V128 m3 = v4f::lt(v4f::mul(cba, bdc), eps);
            const V128 not_parallel = v4f::gt(v4f::max(v4f::mul(cba, cba), v4f::mul(dba, dba)), tol);
            const V128 mask = v4f::bit_and(v4f::bit_and(m1, m2), v4f::bit_and(m3, not_parallel));
            if (!v4f::any_true(mask)) continue;

            const V128 t = v4f::div(v4f::neg(cba), v4f::sub(dba, cba));
            V3W n = {v4f::add(c_w.x, v4f::mul(t, dmc_w.x)), v4f::add(c_w.y, v4f::mul(t, dmc_w.y)), v4f::add(c_w.z, v4f::mul(t, dmc_w.z))};
            const V128 inv = v4f::div(one, v4f::sqrt(dot_w(n, n)));
            n = {v4f::mul(inv, n.x), v4f::mul(inv, n.y), v4f::mul(inv, n.z)};

            const V3W sum = {v4f::add(av0.x, bv0_w.x), v4f::add(av0.y, bv0_w.y), v4f::add(av0.z, bv0_w.z)};
            const V128 separation = v4f::neg(v4f::select(dot_w(sum, n), inf, mask));
            if (!v4f::any_true(v4f::gt(separation, v4f::splat(res.edge.separation)))) continue;

            alignas(16) float s_a[4], nx_a[4], ny_a[4], nz_a[4];
            v4f::store4(s_a, separation);
            v4f::store4(nx_a, n.x);
            v4f::store4(ny_a, n.y);
            v4f::store4(nz_a, n.z);
            for (int lane = 0; lane < 4; lane++) {
                if (s_a[lane] > res.edge.separation) {
                    res.edge.normal = {nx_a[lane], ny_a[lane], nz_a[lane]};
                    res.edge.separation = s_a[lane];
                    res.edge.index_a = edge_indices_a[i + lane];
                    res.edge.index_b = edge_indices_b[j];
                    if (s_a[lane] > speculative_distance) {
                        res.separated_feature = Axis::EDGE_PAIR;
                        return res;
                    }
                }
            }
        }
    }

    return res;
}

struct RebuiltContact {
    bool valid = false;
    SatCache cache;
    LocalManifold manifold;
};

inline void keep_contact(RebuiltContact &kept, const LocalManifold &manifold, const SatCache &cache) {
    kept.valid = true;
    kept.cache = cache;
    kept.manifold.normal = manifold.normal;
    kept.manifold.count = manifold.count;
    for (uint32_t i = 0; i < manifold.count; ++i) kept.manifold.points[i] = manifold.points[i];
}

void collide_polytopes_xf(LocalManifold &manifold, const Polytope &a, const Polytope &b, const Xf &b_to_a, SatCache &cache,
                          float speculative_distance) {
    clear(manifold);
    cache.hit = 0;
    RebuiltContact rebuilt;

    switch (cache.type) {
        case Axis::FACE_A: {
            TUMBLE_ASSERT(cache.index_a < a.face_count);
            const PlaneV plane = plane_at(a, cache.index_a);
            const int vertex_index = find_support_vertex(b, neg(inv_rotate(b_to_a.q, plane.normal)));
            const float separation = plane_separation(plane, transform_point(b_to_a, point_at(b, vertex_index)));
            if (separation >= speculative_distance) {
                cache.hit = 1;
                return;
            }
            const SeparatingAxis query = {plane.normal, 0.0f, cache.index_a, vertex_index, Axis::FACE_A};
            SatCache local = create_sat_cache();
            if (build_face_a_contact(manifold, a, b, b_to_a, query, local, speculative_distance) &&
                scalar::abs(cache.separation - local.separation) < LINEAR_SLOP) {
                cache.hit = 1;
                return;
            }
            if (local.type == Axis::FACE_A) keep_contact(rebuilt, manifold, local);
        } break;
        case Axis::FACE_B: {
            TUMBLE_ASSERT(cache.index_b < b.face_count);
            const PlaneV plane = plane_at(b, cache.index_b);
            const int vertex_index = find_support_vertex(a, neg(rotate(b_to_a.q, plane.normal)));
            const float separation = plane_separation(plane, inv_transform_point(b_to_a, point_at(a, vertex_index)));
            if (separation >= speculative_distance) {
                cache.hit = 1;
                return;
            }
            const SeparatingAxis query = {neg(plane.normal), 0.0f, vertex_index, cache.index_b, Axis::FACE_B};
            SatCache local = create_sat_cache();
            if (build_face_b_contact(manifold, a, b, b_to_a, query, local, speculative_distance) &&
                scalar::abs(cache.separation - local.separation) < LINEAR_SLOP) {
                cache.hit = 1;
                return;
            }
            if (local.type == Axis::FACE_B) keep_contact(rebuilt, manifold, local);
        } break;
        case Axis::EDGE_PAIR: {
            TUMBLE_ASSERT(cache.index_a + 1u < a.half_edge_count);
            const Polytope::HalfEdge &edge1 = a.edges[cache.index_a];
            const Polytope::HalfEdge &twin1 = a.edges[cache.index_a + 1];
            const V3 qa = point_at(a, twin1.origin);
            const V3 ea = sub(qa, point_at(a, edge1.origin));
            const V3 ua = plane_at(a, edge1.face).normal;
            const V3 va = plane_at(a, twin1.face).normal;

            TUMBLE_ASSERT(cache.index_b + 1u < b.half_edge_count);
            const Polytope::HalfEdge &edge2 = b.edges[cache.index_b];
            const Polytope::HalfEdge &twin2 = b.edges[cache.index_b + 1];
            const V3 qb = transform_point(b_to_a, point_at(b, twin2.origin));
            const V3 eb = sub(qb, transform_point(b_to_a, point_at(b, edge2.origin)));
            const V3 ub = rotate(b_to_a.q, plane_at(b, edge2.face).normal);
            const V3 vb = rotate(b_to_a.q, plane_at(b, twin2.face).normal);

            const float cba = dot(ub, ea);
            const float dba = dot(vb, ea);
            const float adc = -dot(ua, eb);
            const float bdc = -dot(va, eb);

            if (cba * dba < 0.0f && adc * bdc < 0.0f && cba * bdc > 0.0f &&
                scalar::max(cba * cba, dba * dba) >= PARALLEL_EDGE_TOLERANCE * PARALLEL_EDGE_TOLERANCE * length_squared(ea)) {
                const V3 axis = normalize(lerp(ub, vb, cba / (cba - dba)));
                const float separation = dot(axis, sub(qa, qb));
                if (separation > speculative_distance) {
                    cache.hit = 1;
                    return;
                }
                const SeparatingAxis query = {neg(axis), 0.0f, cache.index_a, cache.index_b, Axis::EDGE_PAIR};
                SatCache local = create_sat_cache();
                if (build_edge_contact(manifold, a, b, b_to_a, query, local) && scalar::abs(cache.separation - local.separation) < LINEAR_SLOP) {
                    cache.hit = 1;
                    return;
                }
            }
        } break;
        default:
            break;
    }

    clear(manifold);
    cache = create_sat_cache();

    const bool wide = a.vertex_count >= WIDE_MIN_VERTICES || b.vertex_count >= WIDE_MIN_VERTICES;
    const AxisQuery query =
        wide ? compute_separating_axis_wide(a, b, b_to_a, speculative_distance) : compute_separating_axis(a, b, b_to_a, speculative_distance);

    if (query.separated_feature != Axis::INVALID) {
        const SeparatingAxis &axis = query.separated_feature == Axis::FACE_A   ? query.face_a
                                     : query.separated_feature == Axis::FACE_B ? query.face_b
                                                                               : query.edge;
        cache.type = query.separated_feature;
        cache.separation = axis.separation;
        cache.index_a = (uint16_t)axis.index_a;
        cache.index_b = (uint16_t)axis.index_b;
        return;
    }

    const bool face_a_wins = query.face_a.separation > query.face_b.separation;
    const SeparatingAxis &chosen = face_a_wins ? query.face_a : query.face_b;
    if (rebuilt.valid && rebuilt.cache.type == chosen.type && rebuilt.cache.index_a == chosen.index_a && rebuilt.cache.index_b == chosen.index_b) {
        manifold.normal = rebuilt.manifold.normal;
        manifold.count = rebuilt.manifold.count;
        for (uint32_t i = 0; i < manifold.count; ++i) manifold.points[i] = rebuilt.manifold.points[i];
        cache = rebuilt.cache;
    } else if (face_a_wins) {
        build_face_a_contact(manifold, a, b, b_to_a, query.face_a, cache, speculative_distance);
    } else {
        build_face_b_contact(manifold, a, b, b_to_a, query.face_b, cache, speculative_distance);
    }

    if (query.edge.index_a == NULL_INDEX) return;

    const float face_separation_value = scalar::max(query.face_a.separation, query.face_b.separation);
    if ((manifold.count == 0 && query.edge.separation > face_separation_value) || query.edge.separation > cache.separation + LINEAR_SLOP) {
        LocalManifold edge_manifold;
        clear(edge_manifold);
        SatCache edge_cache = create_sat_cache();
        build_edge_contact(edge_manifold, a, b, b_to_a, query.edge, edge_cache);
        if (edge_manifold.count == 1) {
            manifold.normal = edge_manifold.normal;
            manifold.count = 1;
            manifold.points[0] = edge_manifold.points[0];
            cache = edge_cache;
        }
    }
}

/* polytope against capsule */

SeparatingAxis query_face_direction_polytope_and_capsule(const Polytope &p, const V3 capsule_points[2]) {
    int max_face = -1;
    int max_vertex = -1;
    float max_separation = -FLT_MAX;
    for (int face = 0; face < (int)p.face_count; ++face) {
        const PlaneV plane = plane_at(p, face);
        const int vertex = point_support(capsule_points, 2, neg(plane.normal));
        const float separation = plane_separation(plane, capsule_points[vertex]);
        if (separation > max_separation) {
            max_vertex = vertex;
            max_face = face;
            max_separation = separation;
        }
    }
    return {plane_at(p, max_face).normal, max_separation, max_face, max_vertex, Axis::FACE_A};
}

SeparatingAxis query_edge_direction_polytope_and_capsule(const Polytope &p, const V3 capsule_points[2]) {
    V3 max_normal = {0.0f, 0.0f, 0.0f};
    float max_separation = -FLT_MAX;
    int max_index_a = NULL_INDEX;
    int max_index_b = NULL_INDEX;
    const V3 qa = capsule_points[1];
    const V3 ea = sub(capsule_points[1], capsule_points[0]);
    const float squared_tolerance = PARALLEL_EDGE_TOLERANCE * PARALLEL_EDGE_TOLERANCE;

    for (int index = 0; index < (int)p.half_edge_count; index += 2) {
        const Polytope::HalfEdge &edge = p.edges[index];
        const Polytope::HalfEdge &twin = p.edges[index + 1];
        const V3 qb = point_at(p, twin.origin);
        const V3 ub = plane_at(p, edge.face).normal;
        const V3 vb = plane_at(p, twin.face).normal;
        const float cba = dot(ub, ea);
        const float dba = dot(vb, ea);
        if (cba * dba < 0.0f) {
            if (scalar::max(cba * cba, dba * dba) < squared_tolerance * length_squared(ea)) continue;
            const V3 axis = normalize(lerp(ub, vb, cba / (cba - dba)));
            const float separation = dot(axis, sub(qa, qb));
            if (separation > max_separation) {
                max_normal = axis;
                max_separation = separation;
                max_index_a = 0;
                max_index_b = index;
            }
        }
    }
    return {max_normal, max_separation, max_index_a, max_index_b, Axis::EDGE_PAIR};
}

bool build_polytope_face_and_capsule_contact(LocalManifold &manifold, const Polytope &p, const V3 capsule_points[2], float radius,
                                             SeparatingAxis query, float speculative_distance) {
    const PlaneV ref_plane = plane_at(p, query.index_a);
    ClipVertex segment[2];
    segment[0] = {capsule_points[0], make_pair(OWNER_A, 0, OWNER_A, 0)};
    segment[1] = {capsule_points[1], make_pair(OWNER_A, 1, OWNER_A, 1)};
    if (clip_segment_to_polytope_face(segment, p, query.index_a) < 2) return false;

    const float distance1 = plane_separation(ref_plane, segment[0].position);
    const float distance2 = plane_separation(ref_plane, segment[1].position);
    if (distance1 <= speculative_distance || distance2 <= speculative_distance) {
        const V3 normal = ref_plane.normal;
        manifold.normal = f3(normal);
        manifold.count = 2;
        set_point(manifold, 0, mul_sub(segment[0].position, 0.5f * (distance1 + radius), normal), distance1 - radius, feature_id(segment[0].pair));
        set_point(manifold, 1, mul_sub(segment[1].position, 0.5f * (distance2 + radius), normal), distance2 - radius, feature_id(segment[1].pair));
        return true;
    }
    return false;
}

bool build_polytope_and_capsule_edge_contact(LocalManifold &manifold, const Polytope &p, const V3 capsule_points[2], float radius,
                                             SeparatingAxis query) {
    const V3 pc = capsule_points[0];
    const V3 ec = sub(capsule_points[1], pc);
    const Polytope::HalfEdge &edge = p.edges[query.index_b];
    const V3 ph = point_at(p, edge.origin);
    const V3 eh = sub(point_at(p, p.edges[edge.twin].origin), ph);
    const V3 normal = query.normal;

    const SegmentDistance result = line_distance(ph, eh, pc, ec);
    if (!is_within_segments(result)) return false;

    const float separation = dot(normal, sub(result.point2, result.point1));
    manifold.normal = f3(normal);
    manifold.count = 1;
    set_point(manifold, 0, mul(0.5f, add(mul_sub(result.point1, radius, normal), result.point2)), separation - radius,
              feature_id(make_pair(OWNER_A, query.index_a, OWNER_B, query.index_b)));
    return true;
}

/* triangles */

struct TriangleData {
    V3 v[3];
    V3 e[3];
    PlaneV plane;
};

TriangleData triangle_data(const Float3 *triangle) {
    TriangleData t;
    t.v[0] = v3(triangle[0]);
    t.v[1] = v3(triangle[1]);
    t.v[2] = v3(triangle[2]);
    t.e[0] = sub(t.v[1], t.v[0]);
    t.e[1] = sub(t.v[2], t.v[1]);
    t.e[2] = sub(t.v[0], t.v[2]);
    t.plane = plane_from_points(t.v[0], t.v[1], t.v[2]);
    return t;
}


constexpr TriangleFeature EDGE_FEATURES[3] = {TriangleFeature::EDGE_1, TriangleFeature::EDGE_2, TriangleFeature::EDGE_3};

struct TrianglePoint {
    V3 point;
    TriangleFeature feature;
};

TrianglePoint closest_point_on_triangle(V3 a, V3 b, V3 c, V3 p) {
    const V3 ab = sub(b, a);
    const V3 ac = sub(c, a);
    const V3 ap = sub(p, a);
    const float d1 = dot(ab, ap);
    const float d2 = dot(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) return {a, TriangleFeature::VERTEX_1};

    const V3 bp = sub(p, b);
    const float d3 = dot(ab, bp);
    const float d4 = dot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) return {b, TriangleFeature::VERTEX_2};

    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) return {mul_add(a, d1 / (d1 - d3), ab), TriangleFeature::EDGE_1};

    const V3 cp = sub(p, c);
    const float d5 = dot(ab, cp);
    const float d6 = dot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) return {c, TriangleFeature::VERTEX_3};

    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) return {mul_add(a, d2 / (d2 - d6), ac), TriangleFeature::EDGE_3};

    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        return {mul_add(b, (d4 - d3) / ((d4 - d3) + (d5 - d6)), sub(c, b)), TriangleFeature::EDGE_2};
    }

    const float denominator = 1.0f / (va + vb + vc);
    return {add(a, add(mul(vb * denominator, ab), mul(vc * denominator, ac))), TriangleFeature::FACE};
}

bool clip_segment_to_triangle_face(ClipVertex segment[2], const V3 *points, PlaneV plane) {
    V3 vertex1 = points[2];
    for (int i = 0; i < 3; ++i) {
        const V3 vertex2 = points[i];
        const V3 binormal = cross(normalize(sub(vertex2, vertex1)), plane.normal);
        const PlaneV clip_plane = plane_from_normal_and_point(binormal, vertex1);

        int count = 0;
        const ClipVertex p1 = segment[0];
        const ClipVertex p2 = segment[1];
        const float distance1 = plane_separation(clip_plane, p1.position);
        const float distance2 = plane_separation(clip_plane, p2.position);
        if (distance1 <= 0.0f) segment[count++] = p1;
        if (distance2 <= 0.0f) segment[count++] = p2;
        if ((distance1 > 0.0f) != (distance2 > 0.0f)) {
            segment[count].position = lerp(p1.position, p2.position, distance1 / (distance1 - distance2));
            segment[count].pair = distance1 > 0.0f ? p1.pair : p2.pair;
            count++;
        }
        if (count != 2) return false;
        vertex1 = vertex2;
    }
    return true;
}

SeparatingAxis query_triangle_face_and_capsule(PlaneV plane, const V3 capsule_points[2]) {
    const float separation1 = plane_separation(plane, capsule_points[0]);
    const float separation2 = plane_separation(plane, capsule_points[1]);
    if (separation1 < separation2) return {plane.normal, separation1, 0, 0, Axis::FACE_A};
    return {plane.normal, separation2, 0, 1, Axis::FACE_A};
}

SeparatingAxis query_triangle_and_capsule_edges(const V3 *vertices, PlaneV plane, const V3 capsule_points[2]) {
    const V3 p1 = capsule_points[0];
    const V3 capsule_edge = sub(capsule_points[1], p1);
    V3 max_normal = {0.0f, 0.0f, 0.0f};
    float max_separation = -FLT_MAX;
    int max_index1 = NULL_INDEX;
    int max_index2 = NULL_INDEX;
    const float squared_tolerance = 0.005f * 0.005f;

    int edge_index = 2;
    const float a = dot(capsule_edge, plane.normal);
    V3 v1 = vertices[2];
    for (int index = 0; index < 3; ++index) {
        const V3 v2 = vertices[index];
        const V3 side_normal = normalize(cross(sub(v2, v1), plane.normal));
        const float b = dot(capsule_edge, side_normal);
        if (a * a + b * b < squared_tolerance * length_squared(capsule_edge)) {
            v1 = v2;
            edge_index = index;
            continue;
        }
        V3 axis;
        if (a * b <= 0.0f) {
            axis = lerp(side_normal, plane.normal, b / (b - a));
        } else {
            axis = lerp(side_normal, neg(plane.normal), b / (a + b));
        }
        axis = normalize(axis);
        const float separation = dot(axis, sub(p1, v1));
        if (separation > max_separation) {
            max_normal = axis;
            max_separation = separation;
            max_index1 = edge_index;
            max_index2 = 0;
        }
        v1 = v2;
        edge_index = index;
    }
    return {max_normal, max_separation, max_index1, max_index2, Axis::EDGE_PAIR};
}

void build_triangle_and_capsule_face_contact(LocalManifold &manifold, const V3 *triangle, PlaneV plane, const V3 capsule_points[2],
                                             float radius, float speculative_distance) {
    ClipVertex segment[2];
    segment[0] = {capsule_points[0], make_pair(OWNER_A, 0, OWNER_A, 0)};
    segment[1] = {capsule_points[1], make_pair(OWNER_A, 1, OWNER_A, 1)};
    if (!clip_segment_to_triangle_face(segment, triangle, plane)) return;

    const float distance1 = plane_separation(plane, segment[0].position);
    const float distance2 = plane_separation(plane, segment[1].position);
    if (distance1 > speculative_distance + radius && distance2 > speculative_distance + radius) return;

    manifold.normal = f3(plane.normal);
    manifold.triangle_feature = TriangleFeature::FACE;
    manifold.count = 2;
    set_point(manifold, 0, mul_sub(segment[0].position, 0.5f * (distance1 + radius), plane.normal), distance1 - radius, feature_id(segment[0].pair));
    set_point(manifold, 1, mul_sub(segment[1].position, 0.5f * (distance2 + radius), plane.normal), distance2 - radius, feature_id(segment[1].pair));
}

void build_triangle_and_capsule_edge_contact(LocalManifold &manifold, const V3 *triangle, PlaneV plane, const V3 capsule_points[2],
                                             float radius, SeparatingAxis query) {
    const V3 p1 = capsule_points[0];
    const V3 capsule_edge = sub(capsule_points[1], p1);
    const V3 v1 = triangle[query.index_a];
    const V3 triangle_edge = sub(triangle[(query.index_a + 1) % 3], v1);
    const V3 side_normal = normalize(cross(triangle_edge, plane.normal));
    const float a = dot(capsule_edge, plane.normal);
    const float b = dot(capsule_edge, side_normal);
    if (a * a + b * b < 0.005f * 0.005f * length_squared(capsule_edge)) return;

    const V3 normal = query.normal;
    const SegmentDistance result = line_distance(v1, triangle_edge, p1, capsule_edge);
    if (!is_within_segments(result)) return;

    manifold.normal = f3(normal);
    manifold.count = 1;
    manifold.triangle_feature = EDGE_FEATURES[query.index_a];
    set_point(manifold, 0, lerp(result.point1, mul_sub(result.point2, radius, normal), 0.5f), dot(normal, sub(p1, v1)) - radius,
              feature_id(make_pair(OWNER_A, query.index_a, OWNER_B, query.index_b)));
}

/** the closest points of a triangle and a segment, and which of the triangle's features holds the triangle's point */
struct TriangleDistance {
    V3 point_a;
    V3 point_b;
    float distance;
    TriangleFeature feature;
};

TriangleFeature edge_feature(int edge, float fraction) {
    if (fraction <= 0.0f) return (TriangleFeature)((int)TriangleFeature::VERTEX_1 + edge);
    if (fraction >= 1.0f) return (TriangleFeature)((int)TriangleFeature::VERTEX_1 + (edge + 1) % 3);
    return EDGE_FEATURES[edge];
}

#ifndef TUMBLE_SIMD_NONE
/** Three segment_distance queries against the same axis, with each triangle edge in its own lane. */
bool closest_triangle_edge_wide(TriangleDistance &best, const V3 *t, const V3 segment[2]) {
    const V3 axis = sub(segment[1], segment[0]);
    const float axis_squared = length_squared(axis);
    if (axis_squared < 100.0f * FLT_EPSILON) return false;

    // Lane three repeats edge zero.
    const V3W start = {v4f::make(t[0].x, t[1].x, t[2].x, t[0].x), v4f::make(t[0].y, t[1].y, t[2].y, t[0].y),
                       v4f::make(t[0].z, t[1].z, t[2].z, t[0].z)};
    const auto edge_component = [](V128 v) { return v4f::sub(v4f::shuffle<1, 2, 0, 1>(v), v); };
    const V3W edge = {edge_component(start.x), edge_component(start.y), edge_component(start.z)};
    const V128 a = dot_w(edge, edge);
    if (v4f::bitmask(v4f::lt(a, v4f::splat(100.0f * FLT_EPSILON)))) return false;

    const V3W base = splat_w(segment[0]);
    const V3W offset = {v4f::sub(start.x, base.x), v4f::sub(start.y, base.y), v4f::sub(start.z, base.z)};
    const V3W direction = splat_w(axis);
    const V128 b = dot_w(edge, direction);
    const V128 c = dot_w(edge, offset);
    const V128 e = v4f::splat(axis_squared);
    const V128 f = dot_w(direction, offset);
    const V128 zero = v4f::splat(0.0f), one = v4f::splat(1.0f);
    const auto clamp_fraction = [&](V128 v) {
        // Match scalar::clamp at signed zero; unordered values pass through.
        v = v4f::select(zero, v, v4f::le(v, zero));
        return v4f::select(one, v, v4f::gt(v, one));
    };

    const V128 denom = v4f::sub(v4f::mul(a, e), v4f::mul(b, b));
    const V128 nonparallel = v4f::gt(denom, v4f::splat(1000.0f * FLT_MIN));
    const V128 numerator = v4f::sub(v4f::mul(b, f), v4f::mul(c, e));
    V128 s = v4f::select(clamp_fraction(v4f::div(numerator, v4f::select(denom, one, nonparallel))), zero, nonparallel);
    V128 u = v4f::div(v4f::add(v4f::mul(b, s), f), e);
    const V128 low = v4f::lt(u, zero), high = v4f::gt(u, one);
    if (v4f::bitmask(low)) s = v4f::select(clamp_fraction(v4f::div(v4f::neg(c), a)), s, low);
    if (v4f::bitmask(high)) s = v4f::select(clamp_fraction(v4f::div(v4f::sub(b, c), a)), s, high);
    u = v4f::select(one, v4f::select(zero, u, low), high);

    const auto difference = [&](V128 origin, V128 side, V128 axis_origin, V128 axis_direction) {
        return v4f::sub(v4f::add(origin, v4f::mul(s, side)), v4f::add(axis_origin, v4f::mul(u, axis_direction)));
    };
    const V3W delta = {difference(start.x, edge.x, base.x, direction.x), difference(start.y, edge.y, base.y, direction.y),
                       difference(start.z, edge.z, base.z, direction.z)};
    float distances[4];
    v4f::store4(distances, v4f::sqrt(dot_w(delta, delta)));
    int closest = -1;
    for (int i = 0; i < 3; ++i) {
        if (distances[i] < best.distance) {
            best.distance = distances[i];
            closest = i;
        }
    }
    if (closest >= 0) {
        float edge_fractions[4], axis_fractions[4];
        v4f::store4(edge_fractions, s);
        v4f::store4(axis_fractions, u);
        best.point_a = mul_add(t[closest], edge_fractions[closest], sub(t[(closest + 1) % 3], t[closest]));
        best.point_b = mul_add(segment[0], axis_fractions[closest], axis);
        best.feature = edge_feature(closest, edge_fractions[closest]);
    }
    return true;
}
#endif

void closest_triangle_edge(TriangleDistance &best, const V3 *t, const V3 segment[2]) {
#ifndef TUMBLE_SIMD_NONE
    if (closest_triangle_edge_wide(best, t, segment)) return;
#endif
    for (int i = 0; i < 3; ++i) {
        const SegmentDistance d = segment_distance(t[i], t[(i + 1) % 3], segment[0], segment[1]);
        const float dist = distance(d.point1, d.point2);
        if (dist < best.distance) best = {d.point1, d.point2, dist, edge_feature(i, d.fraction1)};
    }
}

TriangleDistance triangle_segment_distance(const V3 *t, const V3 segment[2], PlaneV plane) {
    TriangleDistance best;
    best.distance = FLT_MAX;
    closest_triangle_edge(best, t, segment);
    for (int k = 0; k < 2; ++k) {
        const TrianglePoint closest = closest_point_on_triangle(t[0], t[1], t[2], segment[k]);
        if (closest.feature != TriangleFeature::FACE) continue;
        const float dist = distance(closest.point, segment[k]);
        if (dist < best.distance) best = {closest.point, segment[k], dist, TriangleFeature::FACE};
    }
    const float s0 = plane_separation(plane, segment[0]);
    const float s1 = plane_separation(plane, segment[1]);
    if (s0 * s1 < 0.0f) {
        const V3 crossing = lerp(segment[0], segment[1], s0 / (s0 - s1));
        const TrianglePoint closest = closest_point_on_triangle(t[0], t[1], t[2], crossing);
        if (closest.feature == TriangleFeature::FACE) best = {crossing, crossing, 0.0f, TriangleFeature::FACE};
    }
    return best;
}

int triangle_support(const V3 *points, V3 direction) {
    int index = 0;
    float best = dot(points[0], direction);
    const float d1 = dot(points[1], direction);
    if (d1 > best) {
        best = d1;
        index = 1;
    }
    if (dot(points[2], direction) > best) return 2;
    return index;
}

SeparatingAxis query_triangle_face(const TriangleData &t, const Polytope &p) {
    const int vertex = find_support_vertex(p, neg(t.plane.normal));
    return {t.plane.normal, plane_separation(t.plane, point_at(p, vertex)), 0, vertex, Axis::FACE_A};
}

SeparatingAxis query_polytope_face(const TriangleData &t, const Polytope &p) {
    V3 max_normal = {0.0f, 0.0f, 0.0f};
    float max_separation = -scalar::INF;
    int max_face = NULL_INDEX;
    int max_vertex = NULL_INDEX;
    for (int face = 0; face < (int)p.face_count; ++face) {
        const PlaneV plane = plane_at(p, face);
        const int vertex = triangle_support(t.v, neg(plane.normal));
        const float separation = plane_separation(plane, t.v[vertex]);
        if (separation > max_separation) {
            max_normal = plane.normal;
            max_separation = separation;
            max_face = face;
            max_vertex = vertex;
        }
    }
    return {neg(max_normal), max_separation, max_vertex, max_face, Axis::FACE_B};
}

SeparatingAxis query_triangle_and_polytope_edges(const TriangleData &t, const Polytope &p) {
    SeparatingAxis result = {{0.0f, 0.0f, 0.0f}, -scalar::INF, NULL_INDEX, NULL_INDEX, Axis::EDGE_PAIR};
    const float squared_tolerance = 0.005f * 0.005f;
    for (int i = 0; i < (int)p.half_edge_count; i += 2) {
        const Polytope::HalfEdge &edge = p.edges[i];
        const Polytope::HalfEdge &twin = p.edges[i + 1];
        const V3 hull_point = point_at(p, edge.origin);
        const V3 hull_edge = sub(point_at(p, twin.origin), hull_point);
        const V3 normal1 = plane_at(p, edge.face).normal;
        const V3 normal2 = plane_at(p, twin.face).normal;
        for (int j = 0; j < 3; ++j) {
            const V3 tri_edge = t.e[j];
            const float cab = dot(normal1, tri_edge);
            const float dab = dot(normal2, tri_edge);
            const float bcd = dot(t.plane.normal, hull_edge);
            if (cab * dab >= 0.0f || cab * bcd <= 0.0f) continue;
            if (scalar::max(cab * cab, dab * dab) < squared_tolerance * length_squared(tri_edge)) continue;
            const V3 axis = normalize(lerp(normal1, normal2, cab / (cab - dab)));
            const float separation = dot(axis, sub(t.v[j], hull_point));
            if (separation > result.separation) {
                result.normal = neg(axis);
                result.separation = separation;
                result.index_a = j;
                result.index_b = i;
            }
        }
    }
    return result;
}

float collide_polytope_face(LocalManifold &manifold, const TriangleData &t, const Polytope &p, SeparatingAxis query, SatCache &cache,
                            float speculative_distance) {
    clear(manifold);
    const PlaneV ref_plane = plane_at(p, query.index_b);

    ClipVertex buffer1[MAX_CLIP_POINTS], buffer2[MAX_CLIP_POINTS];
    buffer1[0] = {t.v[0], make_pair(OWNER_B, 2, OWNER_B, 0)};
    buffer1[1] = {t.v[1], make_pair(OWNER_B, 0, OWNER_B, 1)};
    buffer1[2] = {t.v[2], make_pair(OWNER_B, 1, OWNER_B, 2)};
    int point_count = 3;
    ClipVertex *input = buffer1;
    ClipVertex *output = buffer2;

    const int first = p.face_edge[query.index_b];
    int edge_index = first;
    do {
        const int next_index = p.edges[edge_index].next;
        const V3 vertex1 = point_at(p, p.edges[edge_index].origin);
        const V3 binormal = cross(edge_tangent(p, edge_index), ref_plane.normal);
        point_count = clip_polygon(output, (int)MAX_CLIP_POINTS, input, point_count, plane_from_normal_and_point(binormal, vertex1), edge_index);
        if (point_count < 3) {
            cache = create_sat_cache();
            return query.separation;
        }
        ClipVertex *swap = output;
        output = input;
        input = swap;
        edge_index = next_index;
    } while (edge_index != first);

    if (point_count > (int)MAX_TRIANGLE_POINTS) point_count = (int)MAX_TRIANGLE_POINTS;
    float min_separation = FLT_MAX;
    for (int i = 0; i < point_count; ++i) {
        const float separation = plane_separation(ref_plane, input[i].position);
        min_separation = scalar::min(min_separation, separation);
        set_point(manifold, (uint32_t)i, mul_sub(input[i].position, separation, ref_plane.normal), separation,
                  feature_id(flip_pair(input[i].pair)));
    }

    if (min_separation > speculative_distance) {
        clear(manifold);
        cache = create_sat_cache();
        return min_separation;
    }

    manifold.count = (uint32_t)point_count;
    manifold.normal = f3(neg(ref_plane.normal));
    manifold.points_on_b = true;
    manifold.triangle_feature = TriangleFeature::POLYTOPE_FACE;
    cache.separation = min_separation;
    cache.type = Axis::FACE_B;
    cache.index_a = (uint16_t)query.index_a;
    cache.index_b = (uint16_t)query.index_b;
    return min_separation;
}

float collide_triangle_face(LocalManifold &manifold, const TriangleData &t, const Polytope &p, SeparatingAxis query, SatCache &cache,
                            float speculative_distance) {
    clear(manifold);
    const PlaneV ref_plane = t.plane;
    const int inc_face = find_incident_face(p, ref_plane.normal, query.index_b);

    ClipVertex buffer1[2 * MAX_CLIP_POINTS], buffer2[2 * MAX_CLIP_POINTS];
    int point_count = 0;
    const int first = p.face_edge[inc_face];
    int edge_index = first;
    do {
        const int next_index = p.edges[edge_index].next;
        const V3 point = point_at(p, p.edges[next_index].origin);
        buffer1[point_count] = {point, make_pair(OWNER_B, edge_index, OWNER_B, next_index)};
        point_count++;
        edge_index = next_index;
    } while (edge_index != first && point_count < 2 * (int)MAX_CLIP_POINTS);

    ClipVertex *input = buffer1;
    ClipVertex *output = buffer2;
    for (int i = 0; i < 3 && point_count > 0; ++i) {
        const V3 side_normal = normalize(cross(t.e[i], ref_plane.normal));
        point_count = clip_polygon(output, 2 * (int)MAX_CLIP_POINTS, input, point_count, plane_from_normal_and_point(side_normal, t.v[i]), i);
        ClipVertex *swap = output;
        output = input;
        input = swap;
    }

    if (point_count == 0) {
        cache = create_sat_cache();
        return FLT_MAX;
    }

    if (point_count > (int)MAX_TRIANGLE_POINTS) point_count = (int)MAX_TRIANGLE_POINTS;
    float min_separation = FLT_MAX;
    for (int i = 0; i < point_count; ++i) {
        const float separation = plane_separation(ref_plane, input[i].position);
        min_separation = scalar::min(min_separation, separation);
        set_point(manifold, (uint32_t)i, input[i].position, separation, feature_id(input[i].pair));
    }

    if (min_separation >= speculative_distance) {
        clear(manifold);
        cache = create_sat_cache();
        return min_separation;
    }

    manifold.count = (uint32_t)point_count;
    manifold.normal = f3(ref_plane.normal);
    manifold.points_on_b = true;
    manifold.triangle_feature = TriangleFeature::FACE;
    cache.separation = min_separation;
    cache.type = Axis::FACE_A;
    cache.index_a = (uint16_t)query.index_a;
    cache.index_b = (uint16_t)query.index_b;
    return min_separation;
}

void collide_triangle_and_polytope_edges(LocalManifold &manifold, V3 triangle_point, V3 triangle_edge, const Polytope &p,
                                         SeparatingAxis query, SatCache &cache) {
    const V3 pa = triangle_point;
    const V3 ea = triangle_edge;
    const Polytope::HalfEdge &edge_b = p.edges[query.index_b];
    const V3 pb = point_at(p, edge_b.origin);
    const V3 eb = sub(point_at(p, p.edges[edge_b.twin].origin), pb);

    const SegmentDistance result = line_distance(pa, ea, pb, eb);
    if (!is_within_segments(result)) {
        cache = create_sat_cache();
        return;
    }

    const float separation = dot(query.normal, sub(pb, pa));
    set_point(manifold, 0, mul(0.5f, add(result.point1, result.point2)), separation,
              feature_id(make_pair(OWNER_A, query.index_a, OWNER_B, query.index_b)));
    cache.separation = separation;
    cache.type = Axis::EDGE_PAIR;
    cache.index_a = (uint16_t)query.index_a;
    cache.index_b = (uint16_t)query.index_b;
    manifold.normal = f3(query.normal);
    manifold.count = 1;
    manifold.triangle_feature = EDGE_FEATURES[query.index_a];
}

/** the closest points of a triangle and a polytope; the triangle's feature from the face the closest point is on */
TriangleDistance triangle_polytope_distance(const TriangleData &t, const Polytope &p) {
    Support support_a;
    support::set_triangle_support(support_a, vec3f::make(t.v[0].x, t.v[0].y, t.v[0].z), vec3f::make(t.v[1].x, t.v[1].y, t.v[1].z),
                                  vec3f::make(t.v[2].x, t.v[2].y, t.v[2].z));
    Support support_b;
    support_b.get_support = polytope_support;
    support_b.has_transform = false;
    support_b.add_radius = 0.0f;
    support_b.radius = 0.0f;
    support_b.user.data = &p;

    GjkClosestPoints closest = gjk::create_gjk_closest_points();
    gjk::closest_points(closest, support_a, support_b, 100.0f * FLT_EPSILON, vec3f::make(0.0f, 1.0f, 0.0f), scalar::FLOAT_MAX);
    TriangleDistance out;
    Float3 pa, pb;
    vec3f::store(pa, closest.point_a);
    vec3f::store(pb, closest.point_b);
    out.point_a = v3(pa);
    out.point_b = v3(pb);
    out.distance = closest.squared_distance == scalar::FLOAT_MAX ? FLT_MAX : scalar::sqrt(closest.squared_distance);
    out.feature = closest_point_on_triangle(t.v[0], t.v[1], t.v[2], out.point_a).feature;
    return out;
}

}  // namespace

void collide_spheres(LocalManifold &out, const SphereGeometry &a, const SphereGeometry &b, const Mat4f &b_in_a, float speculative_distance) {
    clear(out);
    const V3 center1 = v3(a.center);
    const V3 center2 = transform_point(xf_of(b_in_a), v3(b.center));
    const float total_radius = a.radius + b.radius;
    const float max_distance = total_radius + speculative_distance;
    const V3 offset = sub(center2, center1);
    const float distance_sq = length_squared(offset);
    if (distance_sq > max_distance * max_distance) return;

    V3 normal = {0.0f, 1.0f, 0.0f};
    const float dist = scalar::sqrt(distance_sq);
    if (dist * dist > 1000.0f * FLT_MIN) normal = mul(1.0f / dist, offset);

    out.normal = f3(normal);
    out.count = 1;
    set_point(out, 0, mul(0.5f, mul_sub(add(mul_add(center1, a.radius, normal), center2), b.radius, normal)), dist - total_radius, SINGLE_FEATURE);
}

void collide_capsule_and_sphere(LocalManifold &out, const CapsuleGeometry &a, const SphereGeometry &b, const Mat4f &b_in_a,
                                float speculative_distance) {
    clear(out);
    const V3 center = transform_point(xf_of(b_in_a), v3(b.center));
    const float total_radius = b.radius + a.radius;
    const float max_distance = total_radius + speculative_distance;
    const V3 closest = point_to_segment(v3(a.center1), v3(a.center2), center);
    const V3 offset = sub(center, closest);
    const float distance_sq = length_squared(offset);
    if (distance_sq > max_distance * max_distance) return;

    V3 normal = {0.0f, 1.0f, 0.0f};
    const float dist = scalar::sqrt(distance_sq);
    if (dist * dist > 1000.0f * FLT_MIN) normal = mul(1.0f / dist, offset);

    out.normal = f3(normal);
    out.count = 1;
    set_point(out, 0, mul(0.5f, mul_add(add(mul_sub(center, b.radius, normal), closest), a.radius, normal)), dist - total_radius, SINGLE_FEATURE);
}

void collide_capsules(LocalManifold &out, const CapsuleGeometry &a, const CapsuleGeometry &b, const Mat4f &b_in_a,
                      float speculative_distance) {
    clear(out);
    const Xf xf = xf_of(b_in_a);
    const V3 a1 = v3(a.center1);
    const V3 a2 = v3(a.center2);
    const V3 b1 = transform_point(xf, v3(b.center1));
    const V3 b2 = transform_point(xf, v3(b.center2));

    const float radius = a.radius + b.radius;
    const float max_distance = radius + speculative_distance;
    const SegmentDistance result = segment_distance(a1, a2, b1, b2);
    const V3 offset = sub(result.point2, result.point1);
    const float distance_squared = length_squared(offset);
    const float min_distance = 0.01f * LINEAR_SLOP;
    if (distance_squared > max_distance * max_distance || distance_squared < min_distance * min_distance) return;

    const V3 segment_a = sub(a2, a1);
    const float length_a = length(segment_a);
    if (length_a < LINEAR_SLOP) return;
    const V3 edge_a = mul(1.0f / length_a, segment_a);
    const V3 segment_b = sub(b2, b1);
    const float length_b = length(segment_b);
    if (length_b < LINEAR_SLOP) return;
    const V3 edge_b = mul(1.0f / length_b, segment_b);

    const float alpha_tolerance = 0.05f;
    if (length_squared(cross(edge_a, edge_b)) < alpha_tolerance * alpha_tolerance) {
        const PlaneV plane0 = {neg(edge_a), -dot(edge_a, a1)};
        const PlaneV plane1 = {edge_a, dot(edge_a, a2)};
        ClipVertex vertices[2];
        vertices[0] = {b1, make_pair(OWNER_A, 0, OWNER_A, 0)};
        vertices[1] = {b2, make_pair(OWNER_A, 1, OWNER_A, 1)};
        int point_count = clip_segment(vertices, plane0);
        if (point_count == 2) point_count = clip_segment(vertices, plane1);
        if (point_count == 2) {
            const V3 closest1 = point_to_segment(a1, a2, vertices[0].position);
            const V3 closest2 = point_to_segment(a1, a2, vertices[1].position);
            const float distance1 = distance(closest1, vertices[0].position);
            const float distance2 = distance(closest2, vertices[1].position);
            if (distance1 <= radius && distance2 <= radius) {
                if (distance1 < min_distance || distance2 < min_distance) return;
                const V3 normal1 = mul(1.0f / distance1, sub(vertices[0].position, closest1));
                const V3 normal2 = mul(1.0f / distance2, sub(vertices[1].position, closest2));
                const V3 normal = normalize(add(normal1, normal2));
                out.normal = f3(normal);
                out.count = 2;
                set_point(out, 0, mul(0.5f, mul_sub(add(mul_add(vertices[0].position, a.radius, normal1), closest1), b.radius, normal)),
                          distance1 - radius, feature_id(vertices[0].pair));
                set_point(out, 1, mul(0.5f, mul_sub(add(mul_add(vertices[1].position, a.radius, normal2), closest2), b.radius, normal)),
                          distance2 - radius, feature_id(vertices[1].pair));
                return;
            }
        }
    }

    const float dist = length(offset);
    const V3 normal = mul(1.0f / dist, offset);
    out.normal = f3(normal);
    out.count = 1;
    set_point(out, 0, mul(0.5f, mul_sub(add(mul_add(result.point1, a.radius, normal), result.point2), b.radius, normal)), dist - radius,
              SINGLE_FEATURE);
}

namespace {

void push_sphere_out_through_nearest_face(LocalManifold &out, const Polytope &a, V3 center, float radius) {
    int best_index = 0;
    float best_distance = -FLT_MAX;
    for (int index = 0; index < (int)a.face_count; ++index) {
        const float dist = plane_separation(plane_at(a, index), center);
        if (dist > best_distance) {
            best_index = index;
            best_distance = dist;
        }
    }
    const V3 normal = plane_at(a, best_index).normal;
    const V3 ca = mul_sub(center, best_distance, normal);
    const V3 cb = mul_sub(center, radius, normal);
    out.normal = f3(normal);
    out.count = 1;
    set_point(out, 0, lerp(ca, cb, 0.5f), best_distance - radius, SINGLE_FEATURE);
}

}  // namespace

void collide_polytope_and_sphere(LocalManifold &out, const Polytope &a, const SphereGeometry &b, const Mat4f &b_in_a,
                                 float speculative_distance, GjkCache *cache) {
    clear(out);
    const V3 local_center = v3(b.center);
    const V3 center = transform_point(xf_of(b_in_a), local_center);
    const float radius = b.radius;

    if (polytope::is_box(a)) {
        const V3 half_extents = v3(a.aabb_extents);
        const V3 closest = {scalar::clamp(center.x, -half_extents.x, half_extents.x), scalar::clamp(center.y, -half_extents.y, half_extents.y),
                            scalar::clamp(center.z, -half_extents.z, half_extents.z)};
        const V3 offset = sub(center, closest);
        const float squared_distance = length_squared(offset);
        const float reach = radius + speculative_distance;
        if (squared_distance > reach * reach) return;
        const float minimum_distance = 100.0f * FLT_EPSILON;
        if (squared_distance > minimum_distance * minimum_distance) {
            const float distance = scalar::sqrt(squared_distance);
            const V3 normal = mul(1.0f / distance, offset);
            out.normal = f3(normal);
            out.count = 1;
            set_point(out, 0, lerp(closest, mul_sub(center, radius, normal), 0.5f), distance - radius, SINGLE_FEATURE);
            return;
        }
        push_sphere_out_through_nearest_face(out, a, center, radius);
        return;
    }

    const Distance d = polytope_distance(a, &local_center, 1, b_in_a, radius + speculative_distance, cache);
    if (d.distance > radius + speculative_distance) {
        if (cache != nullptr) *cache = gjk::create_cache();
        return;
    }

    if (d.distance > 100.0f * FLT_EPSILON) {
        const V3 normal = d.normal;
        const V3 ca = mul_add(center, -dot(sub(center, d.point_a), normal), normal);
        const V3 cb = mul_sub(center, radius, normal);
        out.normal = f3(normal);
        out.count = 1;
        set_point(out, 0, lerp(ca, cb, 0.5f), d.distance - radius, SINGLE_FEATURE);
        return;
    }

    push_sphere_out_through_nearest_face(out, a, center, radius);
}

void collide_polytope_and_capsule(LocalManifold &out, const Polytope &a, const CapsuleGeometry &b, const Mat4f &b_in_a,
                                  float speculative_distance, GjkCache *cache) {
    clear(out);
    const Xf xf = xf_of(b_in_a);
    const V3 local_points[2] = {v3(b.center1), v3(b.center2)};
    const V3 points[2] = {transform_point(xf, local_points[0]), transform_point(xf, local_points[1])};
    const float radius = b.radius;

    const Distance d = polytope_distance(a, local_points, 2, b_in_a, radius + speculative_distance, cache);
    if (d.distance > radius + speculative_distance) {
        if (cache != nullptr) *cache = gjk::create_cache();
        return;
    }

    if (d.distance > 100.0f * FLT_EPSILON) {
        const V3 delta = d.normal;
        const int ref_face = find_support_face(a, delta);
        const PlaneV ref_plane = plane_at(a, ref_face);
        if (scalar::abs(dot(ref_plane.normal, delta)) > 0.998f) {
            ClipVertex vertices[2];
            vertices[0] = {points[0], make_pair(OWNER_A, 0, OWNER_A, 0)};
            vertices[1] = {points[1], make_pair(OWNER_A, 1, OWNER_A, 1)};
            if (clip_segment_to_polytope_face(vertices, a, ref_face) == 2) {
                const float distance1 = plane_separation(ref_plane, vertices[0].position);
                const float distance2 = plane_separation(ref_plane, vertices[1].position);
                if (distance1 <= radius + speculative_distance || distance2 <= radius + speculative_distance) {
                    const V3 normal = ref_plane.normal;
                    out.normal = f3(normal);
                    out.count = 2;
                    set_point(out, 0, mul_sub(vertices[0].position, 0.5f * (radius + distance1), normal), distance1 - radius,
                              feature_id(vertices[0].pair));
                    set_point(out, 1, mul_sub(vertices[1].position, 0.5f * (radius + distance2), normal), distance2 - radius,
                              feature_id(vertices[1].pair));
                    return;
                }
            }
        }
        out.normal = f3(delta);
        out.count = 1;
        set_point(out, 0, mul(0.5f, add(mul_sub(d.point_a, radius, delta), d.point_b)), d.distance - radius, SINGLE_FEATURE);
        return;
    }

    const SeparatingAxis face_query = query_face_direction_polytope_and_capsule(a, points);
    if (face_query.separation > radius) return;
    const SeparatingAxis edge_query = query_edge_direction_polytope_and_capsule(a, points);
    if (edge_query.separation > radius) return;

    float face_separation_value = face_query.separation - radius;
    build_polytope_face_and_capsule_contact(out, a, points, radius, face_query, speculative_distance);
    if (out.count == 2) face_separation_value = scalar::min(out.points[0].separation, out.points[1].separation);

    if (edge_query.index_a == NULL_INDEX) return;
    if (out.count == 0 || edge_query.separation - radius > face_separation_value + LINEAR_SLOP) {
        build_polytope_and_capsule_edge_contact(out, a, points, radius, edge_query);
    }
}

void collide_polytopes(LocalManifold &out, const Polytope &a, const Polytope &b, const Mat4f &b_in_a, float speculative_distance,
                       SatCache &cache) {
    collide_polytopes_xf(out, a, b, xf_of(b_in_a), cache, speculative_distance);
}

void collide_triangle_and_sphere(LocalManifold &out, const Float3 *triangle, const SphereGeometry &sphere, float speculative_distance) {
    clear(out);
    const V3 center = v3(sphere.center);
    const V3 v1 = v3(triangle[0]), v2 = v3(triangle[1]), v3_ = v3(triangle[2]);
    const PlaneV plane = plane_from_points(v1, v2, v3_);
    if (plane_separation(plane, center) < 0.0f) return;

    const TrianglePoint closest = closest_point_on_triangle(v1, v2, v3_, center);
    const float squared_distance = length_squared(sub(center, closest.point));
    const float max_distance = sphere.radius + speculative_distance;
    if (squared_distance > max_distance * max_distance) return;

    const float dist = scalar::sqrt(squared_distance);
    const V3 normal = dist * dist > 1000.0f * FLT_MIN ? mul(1.0f / dist, sub(center, closest.point)) : plane.normal;
    out.normal = f3(normal);
    out.count = 1;
    out.triangle_feature = closest.feature;
    set_point(out, 0, mul(0.5f, add(sub(center, mul(sphere.radius, normal)), closest.point)), dist - sphere.radius, SINGLE_FEATURE);
}

void collide_triangle_and_capsule(LocalManifold &out, const Float3 *triangle, const CapsuleGeometry &capsule, float speculative_distance) {
    clear(out);
    const V3 t[3] = {v3(triangle[0]), v3(triangle[1]), v3(triangle[2])};
    const PlaneV plane = plane_from_points(t[0], t[1], t[2]);
    const V3 points[2] = {v3(capsule.center1), v3(capsule.center2)};
    if (plane_separation(plane, lerp(points[0], points[1], 0.5f)) < 0.0f) return;

    const float radius = capsule.radius;
    const TriangleDistance d = triangle_segment_distance(t, points, plane);
    if (d.distance > radius + speculative_distance) return;

    if (d.distance > 100.0f * FLT_EPSILON) {
        const V3 delta = normalize(sub(d.point_b, d.point_a));
        if (scalar::abs(dot(plane.normal, delta)) > 0.2f) {
            ClipVertex segment[2];
            segment[0] = {points[0], make_pair(OWNER_A, 0, OWNER_A, 0)};
            segment[1] = {points[1], make_pair(OWNER_A, 1, OWNER_A, 1)};
            if (clip_segment_to_triangle_face(segment, t, plane)) {
                const float distance1 = plane_separation(plane, segment[0].position);
                const float distance2 = plane_separation(plane, segment[1].position);
                out.normal = f3(plane.normal);
                out.triangle_feature = TriangleFeature::FACE;
                out.count = 2;
                set_point(out, 0, mul_sub(segment[0].position, 0.5f * (radius + distance1), plane.normal), distance1 - radius,
                          feature_id(segment[0].pair));
                set_point(out, 1, mul_sub(segment[1].position, 0.5f * (radius + distance2), plane.normal), distance2 - radius,
                          feature_id(segment[1].pair));
                return;
            }
        }
        out.normal = f3(delta);
        out.count = 1;
        out.triangle_feature = d.feature;
        set_point(out, 0, lerp(d.point_a, mul_sub(d.point_b, radius, delta), 0.5f), d.distance - radius, SINGLE_FEATURE);
        return;
    }

    const SeparatingAxis face_query = query_triangle_face_and_capsule(plane, points);
    if (face_query.separation > radius) return;
    const SeparatingAxis edge_query = query_triangle_and_capsule_edges(t, plane, points);
    if (edge_query.separation > radius) return;

    float face_separation_value = face_query.separation - radius;
    build_triangle_and_capsule_face_contact(out, t, plane, points, radius, speculative_distance);
    if (out.count == 2) face_separation_value = scalar::min(out.points[0].separation, out.points[1].separation);
    if (edge_query.index_a == NULL_INDEX) return;
    if (out.count == 0 || edge_query.separation - radius > face_separation_value + LINEAR_SLOP) {
        build_triangle_and_capsule_edge_contact(out, t, plane, points, radius, edge_query);
    }
}

bool polytope_reaches_front_from_beside(const Polytope &polytope, const Float3 *triangle, Float3 front_normal) {
    const V3 normal = v3(front_normal);
    const V3 corner = v3(triangle[0]);
    const V3 from_corner = sub(v3(polytope.center), corner);
    const V3 foot = mul_sub(from_corner, dot(normal, from_corner), normal);
    const V3 middle = mul(1.0f / 3.0f, add(add(corner, v3(triangle[1])), v3(triangle[2])));
    const V3 foot_from_middle = sub(add(foot, corner), middle);
    float reach_squared = 0.0f;
    for (int i = 0; i < 3; i++) reach_squared = scalar::max(reach_squared, length_squared(sub(v3(triangle[i]), middle)));
    if (length_squared(foot_from_middle) <= reach_squared) return false;
    return dot(normal, sub(point_at(polytope, find_support_vertex(polytope, normal)), corner)) > 0.0f;
}

/** the height of the polytope's centre over the triangle's plane, or its highest point's when the centre is behind and well to the side of the face */
static float height_in_front_of_triangle(const TriangleData &t, const Polytope &polytope) {
    const float centre_height = plane_separation(t.plane, v3(polytope.center));
    if (centre_height >= -LINEAR_SLOP) return centre_height;
    const Float3 corners[3] = {f3(t.v[0]), f3(t.v[1]), f3(t.v[2])};
    if (!polytope_reaches_front_from_beside(polytope, corners, f3(t.plane.normal))) return centre_height;
    return plane_separation(t.plane, point_at(polytope, find_support_vertex(polytope, t.plane.normal)));
}

void collide_triangle_and_polytope(LocalManifold &out, const Float3 *triangle, const Polytope &polytope, float speculative_distance,
                                   SatCache &cache) {
    clear(out);
    const TriangleData t = triangle_data(triangle);

    const float offset = height_in_front_of_triangle(t, polytope);
    if (cache.type == Axis::BACK_SIDE) {
        if (scalar::abs(cache.separation - offset) < LINEAR_SLOP) return;
        cache.type = Axis::INVALID;
    }
    if (offset < -LINEAR_SLOP) {
        cache.type = Axis::BACK_SIDE;
        cache.separation = offset;
        return;
    }

    cache.hit = 1;
    switch (cache.type) {
        case Axis::FACE_A: {
            TUMBLE_ASSERT(cache.index_a == 0);
            const int vertex = find_support_vertex(polytope, neg(t.plane.normal));
            const float separation = plane_separation(t.plane, point_at(polytope, vertex));
            if (separation > speculative_distance) return;
            SatCache local = cache;
            const float clipped =
                collide_triangle_face(out, t, polytope, {t.plane.normal, separation, cache.index_a, vertex, Axis::FACE_A}, local, speculative_distance);
            if (out.count > 0 && scalar::abs(cache.separation - clipped) < LINEAR_SLOP) return;
            clear(out);
            cache = create_sat_cache();
        } break;
        case Axis::FACE_B: {
            TUMBLE_ASSERT(cache.index_b < polytope.face_count);
            const PlaneV plane = plane_at(polytope, cache.index_b);
            const int vertex = triangle_support(t.v, neg(plane.normal));
            const float separation = plane_separation(plane, t.v[vertex]);
            if (separation > speculative_distance) return;
            if (separation >= -2.0f * LINEAR_SLOP) {
                SatCache local = cache;
                const float clipped = collide_polytope_face(out, t, polytope, {neg(plane.normal), separation, vertex, cache.index_b, Axis::FACE_B},
                                                            local, speculative_distance);
                if (out.count > 0 && scalar::abs(cache.separation - clipped) < LINEAR_SLOP) return;
            }
            clear(out);
            cache = create_sat_cache();
        } break;
        case Axis::EDGE_PAIR: {
            TUMBLE_ASSERT(cache.index_a < 3);
            const int index_a = cache.index_a;
            TUMBLE_ASSERT(cache.index_b + 1u < polytope.half_edge_count);
            const int index_b = cache.index_b;
            const Polytope::HalfEdge &edge = polytope.edges[index_b];
            const Polytope::HalfEdge &twin = polytope.edges[index_b + 1];
            const V3 hull_point = point_at(polytope, edge.origin);
            const V3 hull_edge = sub(point_at(polytope, twin.origin), hull_point);
            const V3 normal1 = plane_at(polytope, edge.face).normal;
            const V3 normal2 = plane_at(polytope, twin.face).normal;
            const float cab = dot(normal1, t.e[index_a]);
            const float dab = dot(normal2, t.e[index_a]);
            const float bcd = dot(t.plane.normal, hull_edge);
            if (cab * dab < 0.0f && cab * bcd > 0.0f &&
                scalar::max(cab * cab, dab * dab) >= 0.005f * 0.005f * length_squared(t.e[index_a])) {
                const V3 axis = normalize(lerp(normal1, normal2, cab / (cab - dab)));
                const float separation = dot(axis, sub(t.v[index_a], hull_point));
                if (separation > speculative_distance) return;
                if (scalar::abs(cache.separation - separation) < LINEAR_SLOP) {
                    SatCache local = cache;
                    collide_triangle_and_polytope_edges(out, t.v[index_a], t.e[index_a], polytope,
                                                        {neg(axis), separation, index_a, index_b, Axis::EDGE_PAIR}, local);
                    if (out.count > 0) return;
                }
            }
            cache = create_sat_cache();
        } break;
        default:
            break;
    }

    cache.hit = 0;
    const SeparatingAxis face_query_a = query_triangle_face(t, polytope);
    if (face_query_a.separation > speculative_distance) {
        cache = {face_query_a.separation, Axis::FACE_A, 0, (uint16_t)face_query_a.index_a, (uint16_t)face_query_a.index_b};
        return;
    }
    const SeparatingAxis face_query_b = query_polytope_face(t, polytope);
    if (face_query_b.separation > speculative_distance) {
        cache = {face_query_b.separation, Axis::FACE_B, 0, (uint16_t)face_query_b.index_a, (uint16_t)face_query_b.index_b};
        return;
    }
    const SeparatingAxis edge_query = query_triangle_and_polytope_edges(t, polytope);
    if (edge_query.separation > speculative_distance) {
        cache = {edge_query.separation, Axis::EDGE_PAIR, 0, (uint16_t)edge_query.index_a, (uint16_t)edge_query.index_b};
        return;
    }

    float clip_separation;
    const bool pushing_down = dot(face_query_b.normal, t.plane.normal) < -0.25f;
    if (face_query_b.separation >= face_query_a.separation && !pushing_down) {
        clip_separation = collide_polytope_face(out, t, polytope, face_query_b, cache, speculative_distance);
    } else {
        clip_separation = collide_triangle_face(out, t, polytope, face_query_a, cache, speculative_distance);
    }

    if (edge_query.index_a != NULL_INDEX) {
        const float max_face_separation = scalar::max(face_query_a.separation, face_query_b.separation);
        bool crosses_edge = false;
        if (out.count >= 1 && out.triangle_feature == TriangleFeature::POLYTOPE_FACE && edge_query.separation > clip_separation) {
            crosses_edge = scalar::abs(dot(face_query_b.normal, normalize(t.e[edge_query.index_a]))) > CROSSING_TOLERANCE;
        }
        if ((out.count == 0 && edge_query.separation > max_face_separation) ||
            (out.count == 1 && edge_query.separation > clip_separation + LINEAR_SLOP) || crosses_edge) {
            clear(out);
            collide_triangle_and_polytope_edges(out, t.v[edge_query.index_a], t.e[edge_query.index_a], polytope, edge_query, cache);
            if (crosses_edge && out.count == 0) collide_polytope_face(out, t, polytope, face_query_b, cache, speculative_distance);
        }
    }

    if (out.count == 0) {
        const TriangleDistance d = triangle_polytope_distance(t, polytope);
        if (0.0f < d.distance && d.distance <= speculative_distance) {
            out.count = 1;
            out.triangle_feature = d.feature;
            out.normal = f3(mul(1.0f / d.distance, sub(d.point_b, d.point_a)));
            out.points_on_b = true;
            set_point(out, 0, d.point_b, d.distance, SINGLE_FEATURE);
        }
        cache = create_sat_cache();
    }
}

void collide_triangle_face_and_sphere(LocalManifold &out, const Float3 *triangle, const SphereGeometry &sphere, float speculative_distance) {
    clear(out);
    const V3 t[3] = {v3(triangle[0]), v3(triangle[1]), v3(triangle[2])};
    const PlaneV plane = plane_from_points(t[0], t[1], t[2]);
    const V3 center = v3(sphere.center);
    const float separation = plane_separation(plane, center);
    if (separation < 0.0f || separation > sphere.radius + speculative_distance) return;
    const V3 projected = mul_sub(center, separation, plane.normal);
    const TrianglePoint closest = closest_point_on_triangle(t[0], t[1], t[2], projected);
    if (closest.feature != TriangleFeature::FACE && length_squared(sub(closest.point, projected)) > LINEAR_SLOP * LINEAR_SLOP) return;
    out.normal = f3(plane.normal);
    out.count = 1;
    out.triangle_feature = TriangleFeature::FACE;
    set_point(out, 0, mul_sub(center, 0.5f * (separation + sphere.radius), plane.normal), separation - sphere.radius, SINGLE_FEATURE);
}

void collide_triangle_face_and_capsule(LocalManifold &out, const Float3 *triangle, const CapsuleGeometry &capsule,
                                       float speculative_distance) {
    clear(out);
    const V3 t[3] = {v3(triangle[0]), v3(triangle[1]), v3(triangle[2])};
    const PlaneV plane = plane_from_points(t[0], t[1], t[2]);
    const V3 points[2] = {v3(capsule.center1), v3(capsule.center2)};
    if (plane_separation(plane, lerp(points[0], points[1], 0.5f)) < 0.0f) return;
    build_triangle_and_capsule_face_contact(out, t, plane, points, capsule.radius, speculative_distance);
}

void collide_triangle_face_and_polytope(LocalManifold &out, const Float3 *triangle, const Polytope &polytope, float speculative_distance) {
    clear(out);
    const TriangleData t = triangle_data(triangle);
    if (height_in_front_of_triangle(t, polytope) < -LINEAR_SLOP) return;
    SatCache cache = create_sat_cache();
    collide_triangle_face(out, t, polytope, query_triangle_face(t, polytope), cache, speculative_distance);
}

void collide_plane_and_sphere(LocalManifold &out, Float4 plane, const SphereGeometry &sphere, float speculative_distance) {
    clear(out);
    const PlaneV p = {{plane.x, plane.y, plane.z}, plane.w};
    const V3 center = v3(sphere.center);
    const float separation = plane_separation(p, center) - sphere.radius;
    if (separation > speculative_distance) return;
    out.normal = f3(p.normal);
    out.count = 1;
    set_point(out, 0, mul_sub(center, sphere.radius + 0.5f * separation, p.normal), separation, SINGLE_FEATURE);
}

void collide_plane_and_capsule(LocalManifold &out, Float4 plane, const CapsuleGeometry &capsule, float speculative_distance) {
    clear(out);
    const PlaneV p = {{plane.x, plane.y, plane.z}, plane.w};
    const V3 ends[2] = {v3(capsule.center1), v3(capsule.center2)};
    out.normal = f3(p.normal);
    for (int i = 0; i < 2; i++) {
        const float separation = plane_separation(p, ends[i]) - capsule.radius;
        if (separation > speculative_distance) continue;
        set_point(out, out.count++, mul_sub(ends[i], capsule.radius + 0.5f * separation, p.normal), separation,
                  feature_id(make_pair(OWNER_A, i, OWNER_A, i)));
    }
}

void collide_plane_and_polytope(LocalManifold &out, Float4 plane, const Polytope &polytope, float speculative_distance) {
    clear(out);
    const PlaneV p = {{plane.x, plane.y, plane.z}, plane.w};
    ClipPoint points[MAX_CLIP_POINTS];
    int count = 0;
    for (uint32_t i = 0; i < polytope.vertex_count && count < (int)MAX_CLIP_POINTS; i++) {
        const V3 vertex = point_at(polytope, (int)i);
        const float separation = plane_separation(p, vertex);
        if (separation > speculative_distance) continue;
        points[count++] = {mul_sub(vertex, 0.5f * separation, p.normal), separation, make_pair(OWNER_B, (int)i, OWNER_B, (int)i)};
    }
    if (count == 0) return;
    out.normal = f3(p.normal);
    reduce_points(out, points, count, speculative_distance);
}

TriangleFeature touched_triangle_feature(const LocalManifold &manifold, const Float3 *triangle) {
    uint32_t deepest = 0;
    for (uint32_t i = 1; i < manifold.count; i++) {
        if (manifold.points[i].separation < manifold.points[deepest].separation) deepest = i;
    }
    const V3 t[3] = {v3(triangle[0]), v3(triangle[1]), v3(triangle[2])};
    const V3 point = mul_sub(v3(manifold.points[deepest].point), manifold.points[deepest].separation, v3(manifold.normal));
    const PlaneV plane = plane_from_points(t[0], t[1], t[2]);
    const V3 on_plane = mul_sub(point, plane_separation(plane, point), plane.normal);
    const float tolerance_sq = LINEAR_SLOP * LINEAR_SLOP;
    for (int i = 0; i < 3; i++) {
        if (length_squared(sub(on_plane, t[i])) <= tolerance_sq) return (TriangleFeature)((int)TriangleFeature::VERTEX_1 + i);
    }
    for (int i = 0; i < 3; i++) {
        if (length_squared(sub(on_plane, point_to_segment(t[i], t[(i + 1) % 3], on_plane))) <= tolerance_sq) return EDGE_FEATURES[i];
    }
    return TriangleFeature::FACE;
}

void flip(LocalManifold &manifold, const Mat4f &a_in_b) {
    const Xf xf = xf_of(a_in_b);
    manifold.normal = f3(neg(rotate(xf.q, v3(manifold.normal))));
    for (uint32_t i = 0; i < manifold.count; ++i) {
        ManifoldPoint &pt = manifold.points[i];
        pt.point = f3(transform_point(xf, v3(pt.point)));
        const uint32_t id = pt.feature_id;
        pt.feature_id = flip_feature_id(id);
    }
}

}  // namespace convex_manifold

TUMBLE_NAMESPACE_END
