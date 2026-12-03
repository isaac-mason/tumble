#include "tumble/physics/collision/pair_manifold.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/scalar.h"
#include "tumble/physics/collision/active_edges.h"
#include "tumble/physics/collision/convex_manifold.h"
#include "tumble/physics/collision/narrowphase.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/physics/utils/face.h"
#include "tumble/math/quatf.h"
#include "tumble/math/transform.h"
#include "tumble/util/assert.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace pair {

namespace {
/** the squared distance within which two vertices are the same feature */
constexpr float VOIDED_VERTEX_TOLERANCE_SQ = 1.0e-8f;
}  // namespace

PairContext create(PairScratch &scratch, Vec3f base) {
    PairContext context = {};
    context.scratch = &scratch;
    context.base = base;
    return context;
}

void clear(PairScratch &scratch) {
    scratch.points.length = 0;
    scratch.manifolds.length = 0;
    scratch.parts.length = 0;
    scratch.faces.length = 0;
    scratch.face_vertices.length = 0;
    scratch.group_ends.length = 0;
}

void add_manifold(PairScratch &scratch, Vec3f normal, uint32_t first_point, uint32_t point_count, SubShapeId sub_shape_id_a,
                  SubShapeId sub_shape_id_b) {
    PairManifold manifold;
    vec3f::store(manifold.normal, normal);
    manifold.first_point = first_point;
    manifold.point_count = point_count;
    manifold.sub_shape_id_a = sub_shape_id_a;
    manifold.sub_shape_id_b = sub_shape_id_b;
    manifold.merged = false;
    scratch.manifolds.push(manifold);
}

void add_manifold(PairContext &context, Vec3f normal, const PairPoint *points, uint32_t count, SubShapeId sub_shape_id_a,
                  SubShapeId sub_shape_id_b) {
    PairScratch &scratch = *context.scratch;
    const uint32_t first = scratch.points.length;
    for (uint32_t i = 0; i < count; i++) scratch.points.push(points[i]);
    if (count > manifold::MAX_CONTACT_POINTS) reduce_points(scratch.points.data + first, count, normal, normal);
    scratch.points.length = first + count;
    add_manifold(scratch, normal, first, count, sub_shape_id_a, sub_shape_id_b);
}

namespace {

struct Point2 {
    float x;
    float y;
};

/** the candidate wins on score beyond a tolerance, and a tie on score goes to the deeper one */
bool is_better_cull_candidate(float score, float separation, float best_score, float best_separation, float score_tolerance,
                              float separation_tolerance) {
    if (score > best_score + score_tolerance) return true;
    if (score < best_score - score_tolerance) return false;
    return separation < best_separation - separation_tolerance;
}

}  // namespace

void reduce_points(PairPoint *points, uint32_t &count, Vec3f normal, Vec3f plane_normal) {
    if (count <= 1) return;

    const float tolerance = 0.25f * convex_manifold::LINEAR_SLOP;
    const float tolerance_sq = tolerance * tolerance;
    const float separation_tolerance = convex_manifold::LINEAR_SLOP;

    // the box3d perpendicular: a unit vector not parallel to the plane normal
    const float nx = vec3f::x(plane_normal), ny = vec3f::y(plane_normal), nz = vec3f::z(plane_normal);
    const Vec3f u = scalar::abs(nx) > 0.5f ? vec3f::normalize(vec3f::make(ny, -nx, 0.0f)) : vec3f::normalize(vec3f::make(0.0f, nz, -ny));
    const Vec3f v = vec3f::cross(plane_normal, u);
    const Vec3f origin = vec3f::scale(vec3f::add(vec3f::load(points[0].on_a), vec3f::load(points[0].on_b)), 0.5f);

    const auto flat = [&](const PairPoint &point) {
        const Vec3f d = vec3f::subtract(vec3f::scale(vec3f::add(vec3f::load(point.on_a), vec3f::load(point.on_b)), 0.5f), origin);
        return Point2{vec3f::dot(d, u), vec3f::dot(d, v)};
    };
    const auto separation_of = [&](const PairPoint &point) {
        return vec3f::dot(vec3f::subtract(vec3f::load(point.on_b), vec3f::load(point.on_a)), normal);
    };
    const auto cross2 = [](Point2 a, Point2 b) { return a.x * b.y - a.y * b.x; };
    const auto sub2 = [](Point2 a, Point2 b) { return Point2{a.x - b.x, a.y - b.y}; };

    PairPoint final_points[4];
    uint32_t count1 = count;

    // step 1: the two points farthest apart, a tie going to the deeper pair
    float best_score = 0.0f;
    float best_separation = scalar::INF;
    int32_t best_index1 = -1;
    int32_t best_index2 = -1;
    for (uint32_t i = 0; i < count1; i++) {
        const Point2 p1 = flat(points[i]);
        const float separation_1 = separation_of(points[i]);
        for (uint32_t j = i + 1; j < count1; j++) {
            const Point2 d = sub2(p1, flat(points[j]));
            const float score = d.x * d.x + d.y * d.y;
            const float separation = separation_1 + separation_of(points[j]);
            if (is_better_cull_candidate(score, separation, best_score, best_separation, tolerance_sq, separation_tolerance)) {
                best_index1 = (int32_t)i;
                best_index2 = (int32_t)j;
                best_score = score;
                best_separation = separation;
            }
        }
    }

    if (best_score < tolerance_sq) {
        uint32_t deepest = 0;
        for (uint32_t i = 1; i < count1; i++) {
            if (separation_of(points[i]) < separation_of(points[deepest])) deepest = i;
        }
        if (deepest != 0) points[0] = points[deepest];
        count = 1;
        return;
    }

    final_points[0] = points[best_index1];
    final_points[1] = points[best_index2];
    points[best_index2] = points[count1 - 1];
    points[best_index1] = points[count1 - 2];
    count1 -= 2;
    if (count1 == 0) {
        points[0] = final_points[0];
        points[1] = final_points[1];
        count = 2;
        return;
    }

    const Point2 a = flat(final_points[0]);
    Point2 b = flat(final_points[1]);
    Point2 ba = sub2(b, a);

    // step 2: the point of the largest triangle with them
    best_score = 0.0f;
    best_separation = scalar::INF;
    int32_t best_index = -1;
    float best_signed_area = 0.0f;
    for (uint32_t i = 0; i < count1; i++) {
        const float signed_area = cross2(ba, sub2(flat(points[i]), a));
        const float score = scalar::abs(signed_area);
        if (is_better_cull_candidate(score, separation_of(points[i]), best_score, best_separation, tolerance_sq, separation_tolerance)) {
            best_signed_area = signed_area;
            best_score = score;
            best_separation = separation_of(points[i]);
            best_index = (int32_t)i;
        }
    }
    if (best_index == -1) {
        points[0] = final_points[0];
        points[1] = final_points[1];
        count = 2;
        return;
    }
    final_points[2] = points[best_index];
    if (count1 == 1) {
        points[0] = final_points[0];
        points[1] = final_points[1];
        points[2] = final_points[2];
        count = 3;
        return;
    }
    points[best_index] = points[count1 - 1];
    count1 -= 1;

    // step 3: the point that adds the most area outside the triangle, which is made counter clockwise
    Point2 c = flat(final_points[2]);
    if (best_signed_area < 0.0f) {
        const Point2 swapped = b;
        b = c;
        c = swapped;
        ba = sub2(b, a);
    }
    const Point2 cb = sub2(c, b);
    const Point2 ac = sub2(a, c);
    best_score = 0.0f;
    best_separation = scalar::INF;
    best_index = -1;
    for (uint32_t i = 0; i < count1; i++) {
        const Point2 p = flat(points[i]);
        const float u1 = cross2(sub2(p, a), ba);
        const float u2 = cross2(sub2(p, b), cb);
        const float u3 = cross2(sub2(p, c), ac);
        const float score = scalar::max(u1, scalar::max(u2, u3));
        if (is_better_cull_candidate(score, separation_of(points[i]), best_score, best_separation, tolerance_sq, separation_tolerance)) {
            best_score = score;
            best_separation = separation_of(points[i]);
            best_index = (int32_t)i;
        }
    }
    if (best_index != -1) final_points[3] = points[best_index];
    count = best_index == -1 ? 3 : 4;
    for (uint32_t i = 0; i < count; i++) points[i] = final_points[i];
}

static Vec3f shift_of(const PairContext &context, const Mat4f &frame) { return vec3f::subtract(mat4f::get_translation(frame), context.base); }

static PairPoint &push_point(PairScratch &scratch) {
    scratch.points.push({});
    return scratch.points[scratch.points.length - 1];
}

static void push_midpoints(PairScratch &scratch, const PairContext &context, const LocalManifold &local, const Mat4f &a_in_world, Vec3f normal) {
    const Vec3f shift = shift_of(context, a_in_world);
    for (uint32_t i = 0; i < local.count; i++) {
        const Vec3f middle = mat4f::multiply3x3_vec(a_in_world, vec3f::load(local.points[i].point));
        const float half = 0.5f * local.points[i].separation;
        PairPoint &point = push_point(scratch);
        vec3f::store(point.on_a, vec3f::add(vec3f::scale_and_add(middle, normal, -half), shift));
        vec3f::store(point.on_b, vec3f::add(vec3f::scale_and_add(middle, normal, half), shift));
        point.feature = local.points[i].feature_id;
        point.primitive = 0;
    }
}

void add_midpoint_manifold(PairContext &context, const LocalManifold &local, const Mat4f &a_in_world, SubShapeId sub_shape_id_a,
                           SubShapeId sub_shape_id_b) {
    PairScratch &scratch = *context.scratch;
    const Vec3f normal = vec3f::normalize(mat4f::multiply3x3_vec(a_in_world, vec3f::load(local.normal)));
    const uint32_t first = scratch.points.length;
    push_midpoints(scratch, context, local, a_in_world, normal);
    uint32_t count = local.count;
    if (count > manifold::MAX_CONTACT_POINTS) reduce_points(scratch.points.data + first, count, normal, normal);
    scratch.points.length = first + count;
    add_manifold(scratch, normal, first, count, sub_shape_id_a, sub_shape_id_b);
}

void add_child_part(PairContext &context, const LocalManifold &local, const Mat4f &a_in_world, SubShapeId sub_shape_id_a,
                    SubShapeId sub_shape_id_b, const Shape *surface_shape, SubShapeId surface_sub_shape_id,
                    const Transform &surface_transform) {
    PairScratch &scratch = *context.scratch;
    const bool surface_is_a = context.surface == PairSurface::A;
    const Vec3f normal = vec3f::normalize(mat4f::multiply3x3_vec(a_in_world, vec3f::load(local.normal)));
    const Vec3f from_surface = surface_is_a ? normal : vec3f::negate(normal);

    PairPart part = {};
    part.first_point = scratch.points.length;
    part.point_count = local.count;
    push_midpoints(scratch, context, local, a_in_world, normal);
    vec3f::store(part.normal, normal);
    part.reference_normal = part.normal;
    part.sub_shape_id_a = sub_shape_id_a;
    part.sub_shape_id_b = sub_shape_id_b;
    part.by_normal = false;

    PairFace face = {};
    uint32_t deepest = 0;
    face.separation = local.points[0].separation;
    for (uint32_t i = 1; i < local.count; i++) {
        face.separation = scalar::min(face.separation, local.points[i].separation);
        if (local.points[i].separation < local.points[deepest].separation) deepest = i;
    }
    const PairPoint &deepest_point = scratch.points[part.first_point + deepest];
    face.contact = surface_is_a ? deepest_point.on_a : deepest_point.on_b;
    face.convex_sub_shape_id = surface_is_a ? sub_shape_id_b : sub_shape_id_a;

    SupportingFace supporting;
    const Mat4f surface_in_pair =
        mat4f::from_rotation_translation(surface_transform.quaternion, vec3f::subtract(surface_transform.position, context.base));
    shapes::get_shape_supporting_face(supporting, surface_shape, surface_sub_shape_id,
                                      vec3f::transform_quat(vec3f::negate(from_surface), quatf::conjugate(surface_transform.quaternion)), surface_in_pair,
                                      surface_transform.scale);
    face.first_vertex = scratch.face_vertices.length;
    face.vertex_count = supporting.num_vertices;
    for (uint32_t i = 0; i < supporting.num_vertices; i++) {
        Float3 vertex;
        vec3f::store(vertex, supporting.vertices[i]);
        scratch.face_vertices.push(vertex);
    }
    face.normal_cos = 1.0f;
    if (supporting.num_vertices >= 3) {
        const Vec3f face_normal = vec3f::cross(vec3f::subtract(supporting.vertices[1], supporting.vertices[0]),
                                               vec3f::subtract(supporting.vertices[2], supporting.vertices[0]));
        const float length = vec3f::length(face_normal);
        if (length >= 1.0e-6f) face.normal_cos = vec3f::dot(face_normal, from_surface) / length;
    }
    scratch.parts.push(part);
    scratch.faces.push(face);
}

PairPart add_surface_part(PairContext &context, const LocalManifold &local, const Mat4f &convex_in_world, bool convex_is_a,
                          uint32_t primitive) {
    PairScratch &scratch = *context.scratch;
    const Vec3f from_surface = vec3f::normalize(mat4f::multiply3x3_vec(convex_in_world, vec3f::load(local.normal)));
    const Vec3f normal = vec3f::negate(from_surface);
    const Vec3f shift = shift_of(context, convex_in_world);
    PairPart part = {};
    part.first_point = scratch.points.length;
    part.point_count = local.count;
    for (uint32_t i = 0; i < local.count; i++) {
        const Vec3f reference = mat4f::multiply3x3_vec(convex_in_world, vec3f::load(local.points[i].point));
        Vec3f on_convex, on_surface;
        convex::surface_witnesses(on_convex, on_surface, reference, normal, local.points[i].separation, local.points_on_b);
        on_convex = vec3f::add(on_convex, shift);
        on_surface = vec3f::add(on_surface, shift);
        PairPoint &point = push_point(scratch);
        vec3f::store(point.on_a, convex_is_a ? on_convex : on_surface);
        vec3f::store(point.on_b, convex_is_a ? on_surface : on_convex);
        point.feature = local.points[i].feature_id;
        point.primitive = primitive;
    }
    vec3f::store(part.normal, convex_is_a ? normal : from_surface);
    part.reference_normal = part.normal;
    part.sub_shape_id_a = sub_shape::EMPTY_SUB_SHAPE_ID;
    part.sub_shape_id_b = sub_shape::EMPTY_SUB_SHAPE_ID;
    part.by_normal = context.merge;
    return part;
}

void add_single_part(PairContext &context, const PairPart &part) {
    PairScratch &scratch = *context.scratch;
    uint32_t count = part.point_count;
    const Vec3f normal = vec3f::load(part.normal);
    if (count > manifold::MAX_CONTACT_POINTS) reduce_points(scratch.points.data + part.first_point, count, normal, normal);
    add_manifold(scratch, normal, part.first_point, count, part.sub_shape_id_a, part.sub_shape_id_b);
}

void add_parts(PairContext &context, const uint32_t *order, uint32_t count) {
    PairScratch &scratch = *context.scratch;
    scratch.clusters.length = 0;
    scratch.cluster_sizes.length = 0;
    scratch.membership.length = 0;
    for (uint32_t i = 0; i < count; i++) {
        const PairPart &part = scratch.parts[order[i]];
        uint32_t found = scratch.clusters.length;
        for (uint32_t j = 0; j < scratch.clusters.length; j++) {
            const PairPart &cluster = scratch.clusters[j];
            const bool joins = cluster.by_normal != part.by_normal ? false
                               : part.by_normal ? vec3f::dot(vec3f::load(cluster.normal), vec3f::load(part.normal)) > context.merge_cos &&
                                                      vec3f::dot(vec3f::load(cluster.reference_normal), vec3f::load(part.reference_normal)) > context.merge_cos
                                                : cluster.sub_shape_id_a == part.sub_shape_id_a && cluster.sub_shape_id_b == part.sub_shape_id_b;
            if (joins) {
                found = j;
                break;
            }
        }
        if (found == scratch.clusters.length) {
            scratch.clusters.push(part);
            scratch.cluster_sizes.push(0);
        }
        scratch.cluster_sizes[found] += part.point_count;
        scratch.membership.push(found);
    }

    for (uint32_t j = 0; j < scratch.clusters.length; j++) {
        const PairPart cluster = scratch.clusters[j];
        const uint32_t first = scratch.points.length;
        scratch.points.reserve(first + scratch.cluster_sizes[j]);
        for (uint32_t i = 0; i < count; i++) {
            if (scratch.membership[i] != j) continue;
            const PairPart &part = scratch.parts[order[i]];
            for (uint32_t k = 0; k < part.point_count; k++) {
                const PairPoint point = scratch.points[part.first_point + k];
                scratch.points.push(point);
            }
        }
        uint32_t point_count = scratch.points.length - first;
        const Vec3f normal = vec3f::load(cluster.normal);
        if (cluster.by_normal || point_count > manifold::MAX_CONTACT_POINTS) {
            reduce_points(scratch.points.data + first, point_count, normal, cluster.by_normal ? vec3f::load(cluster.reference_normal) : normal);
        }
        scratch.points.length = first + point_count;
        add_manifold(scratch, normal, first, point_count, cluster.sub_shape_id_a, cluster.sub_shape_id_b);
        scratch.manifolds[scratch.manifolds.length - 1].merged = cluster.by_normal;
    }
}

namespace {

bool is_voided(const PairScratch &scratch, SubShapeId convex_sub_shape_id, Float3 vertex) {
    for (uint32_t i = 0; i < scratch.voided.length; i++) {
        const PairVoidedFeature &feature = scratch.voided[i];
        if (feature.convex_sub_shape_id == convex_sub_shape_id &&
            vec3f::squared_distance(vec3f::load(feature.vertex), vec3f::load(vertex)) <= VOIDED_VERTEX_TOLERANCE_SQ) {
            return true;
        }
    }
    return false;
}

void void_vertices(PairScratch &scratch, const PairFace &face) {
    const Float3 *vertices = scratch.face_vertices.data + face.first_vertex;
    for (uint32_t k = 0; k < face.vertex_count; k++) {
        if (is_voided(scratch, face.convex_sub_shape_id, vertices[k])) continue;
        scratch.voided.push({vertices[k], face.convex_sub_shape_id});
    }
}

/** whether the face's vertex or edge nearest the contact is voided */
bool nearest_feature_is_voided(const PairScratch &scratch, const PairFace &face) {
    const Float3 *vertices = scratch.face_vertices.data + face.first_vertex;
    const Vec3f contact = vec3f::load(face.contact);
    float best_distance_sq = scalar::FLOAT_MAX;
    uint32_t best_first = 0;
    uint32_t best_second = 0;
    uint32_t previous = face.vertex_count - 1;
    Vec3f v1 = vec3f::subtract(vec3f::load(vertices[previous]), contact);
    for (uint32_t current = 0; current < face.vertex_count; current++) {
        const Vec3f v2 = vec3f::subtract(vec3f::load(vertices[current]), contact);
        const Vec3f v1_v2 = vec3f::subtract(v2, v1);
        const float denominator = vec3f::squared_length(v1_v2);
        float length_sq = -1.0f;
        bool on_edge = false;
        if (denominator < scalar::FLOAT_EPSILON * scalar::FLOAT_EPSILON) {
            length_sq = vec3f::squared_length(v1);
        } else {
            const float fraction = -vec3f::dot(v1, v1_v2) / denominator;
            if (fraction < 1.0e-6f) {
                length_sq = vec3f::squared_length(v1);
            } else if (fraction < 1.0f - 1.0e-6f) {
                length_sq = vec3f::squared_length(vec3f::add(v1, vec3f::scale(v1_v2, fraction)));
                on_edge = true;
            }
        }
        if (length_sq >= 0.0f && length_sq < best_distance_sq) {
            best_distance_sq = length_sq;
            best_first = previous;
            best_second = on_edge ? current : previous;
        }
        previous = current;
        v1 = v2;
    }
    return is_voided(scratch, face.convex_sub_shape_id, vertices[best_first]) &&
           (best_first == best_second || is_voided(scratch, face.convex_sub_shape_id, vertices[best_second]));
}

}  // namespace

void finish(PairContext &context) {
    PairScratch &scratch = *context.scratch;
    if (scratch.group_ends.length == 0) return;

    scratch.kept.length = 0;
    for (uint32_t i = 0; i < scratch.parts.length; i++) scratch.kept.push(1);
    scratch.voided.length = 0;
    scratch.delayed.length = 0;
    for (uint32_t i = 0; i < scratch.parts.length; i++) {
        if (scratch.faces[i].normal_cos > active_edges::COS_1_DEGREE) {
            void_vertices(scratch, scratch.faces[i]);
        } else {
            scratch.delayed.push(i);
        }
    }
    const PairFace *faces = scratch.faces.data;
    sort::insertion_sort(scratch.delayed.data, scratch.delayed.data + scratch.delayed.length,
                         [faces](uint32_t a, uint32_t b) { return faces[a].separation < faces[b].separation; });
    for (uint32_t i = 0; i < scratch.delayed.length; i++) {
        const uint32_t part = scratch.delayed[i];
        if (nearest_feature_is_voided(scratch, scratch.faces[part])) scratch.kept[part] = 0;
        void_vertices(scratch, scratch.faces[part]);
    }

    uint32_t first = 0;
    for (uint32_t g = 0; g < scratch.group_ends.length; g++) {
        scratch.accepted.length = 0;
        for (uint32_t i = first; i < scratch.group_ends[g]; i++) {
            if (scratch.kept[i] != 0) scratch.accepted.push(i);
        }
        first = scratch.group_ends[g];
        add_parts(context, scratch.accepted.data, scratch.accepted.length);
    }
    scratch.parts.length = 0;
    scratch.faces.length = 0;
    scratch.face_vertices.length = 0;
    scratch.group_ends.length = 0;
}

}  // namespace pair

TUMBLE_NAMESPACE_END
