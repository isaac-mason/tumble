#include "tumble/physics/collision/support.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/plane3f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/simd.h"
#include "tumble/math/vec3f.h"
#include "tumble/util/mem.h"

TUMBLE_NAMESPACE_BEGIN

namespace support {

Support create() {
    Support support;
    util::zero(&support, sizeof(Support));
    support.get_support = sphere_support;
    support.transform = mat4f::identity();
    support.hull.output_scale = 1.0f;
    support.hull.last_vertex = -1;
    return support;
}

/**
 * a sphere's support is rotation invariant: R·(r·dir_local) where dir_local = Rᵀ·dir is just r·dir,
 * so the direction transform and the rotation half of the transform-back cancel and only the
 * translation survives. add_radius is applied along that same direction, so it folds into the radius.
 */
Vec3f sphere_support(Support &support, Vec3f direction) {
    const Vec3f point = add_radius_along(vec3f::zero(), direction, support.sphere.radius + support.add_radius);
    if (support.has_transform) return {vec3f::fix_w(v4f::add(point.v, support.transform.c[3]))};
    return point;
}

/** the near end of the core segment, rounded by the capsule radius */
Vec3f capsule_support(Support &support, Vec3f direction) {
    const Vec3f local = to_local_direction(support, direction);
    const float half_height = support.capsule.half_height;
    const Vec3f point = vec3f::make(0.0f, vec3f::y(local) > 0.0f ? half_height : -half_height, 0.0f);
    // the rounding that makes the segment a capsule, plus the driver's
    return to_caller_space(support, add_radius_along(point, local, support.capsule.radius + support.add_radius));
}

/** the radial extreme in the local xz plane on the near/far cap */
Vec3f cylinder_support(Support &support, Vec3f direction) {
    const Vec3f local = to_local_direction(support, direction);
    const float lx = vec3f::x(local), lz = vec3f::z(local);
    const float y = vec3f::y(local) >= 0.0f ? support.cylinder.half_height : -support.cylinder.half_height;
    Vec3f point = vec3f::make(0.0f, y, 0.0f);
    const float horizontal_length = scalar::sqrt(lx * lx + lz * lz);
    if (horizontal_length > 0.0f) {
        const float scale = support.cylinder.radius / horizontal_length;
        point = vec3f::make(lx * scale, y, lz * scale);
    }
    return to_caller_space(support, add_radius_along(point, local, support.add_radius));
}

/** three points with a last-maximal tie-break; mesh contact quality depends on it */
Vec3f triangle_support(Support &support, Vec3f direction) {
    const Vec3f local = to_local_direction(support, direction);
    const Vec3f *v = support.triangle.vertices;
    const float dot_a = vec3f::dot(v[0], local);
    const float dot_b = vec3f::dot(v[1], local);
    const float dot_c = vec3f::dot(v[2], local);
    const uint32_t index = dot_a > dot_b ? (dot_a > dot_c ? 0 : 2) : dot_b > dot_c ? 1 : 2;
    return to_caller_space(support, add_radius_along(v[index], local, support.add_radius));
}

/** the point itself, rounded by add_radius along the local direction */
Vec3f point_support(Support &support, Vec3f direction) {
    Vec3f point = support.point;
    if (support.add_radius > 0.0f) point = add_radius_along(point, to_local_direction(support, direction), support.add_radius);
    return to_caller_space(support, point);
}

/** triangle operand (mesh): copies the 3 verts */
void set_triangle_support(Support &out, Vec3f a, Vec3f b, Vec3f c, float convex_radius) {
    out.get_support = triangle_support;
    out.has_transform = false;
    out.add_radius = 0.0f;
    out.convex_radius = convex_radius;
    out.triangle.vertices[0] = a;
    out.triangle.vertices[1] = b;
    out.triangle.vertices[2] = c;
}

/** polygon face (kcc): borrows the face's vertex array (read-only, valid for this pair) */
void set_polygon_support(Support &out, const Vec3f *vertices, uint32_t vertex_count, float convex_radius) {
    out.get_support = hull_support;  // a face is just a convex vertex set
    out.has_transform = false;
    out.add_radius = 0.0f;
    out.convex_radius = convex_radius;
    // copied, so the support outlives the face it came from
    TUMBLE_ASSERT(vertex_count <= MAX_HULL_POINTS);
    for (uint32_t i = 0; i < vertex_count; i++) out.hull.scratch[i] = vertices[i];
    out.hull.vertices = out.hull.scratch;
    out.hull.vertex_count = vertex_count;
    out.hull.output_scale = 1.0f;
    out.hull.vertex_blocks = nullptr;
    // a borrowed polygon face carries no adjacency: force the brute scan
    out.hull.neighbors_start = nullptr;
    out.hull.neighbors = nullptr;
    out.hull.last_vertex = -1;
}

/** point operand (collide point): copies the point */
void set_point_support(Support &out, Vec3f point) {
    out.get_support = point_support;
    out.has_transform = false;
    out.add_radius = 0.0f;
    out.convex_radius = 0.0f;
    out.point = point;
}

/** `dst` at least `length` long, grown with zeros */
static void grow_to(collections::Array<Vec3f> &dst, uint32_t length) {
    dst.reserve(length);
    while (dst.length < length) dst.push(vec3f::zero());
}

/**
 * intersects three planes n·p + d = 0 (cramer's rule; the cross products are the adjugate columns).
 * false when near-parallel.
 */
static bool intersect_planes(Vec3f &out, Vec3f n1, float d1, Vec3f n2, float d2, Vec3f n3, float d3) {
    const Vec3f c1 = vec3f::cross(n2, n3);
    const float denom = vec3f::dot(n1, c1);
    if (scalar::abs(denom) < 0.000001f) return false;
    const Vec3f c2 = vec3f::cross(n3, n1);
    const Vec3f c3 = vec3f::cross(n1, n2);
    const float s = -1.0f / denom;
    // d1 c1 + d2 c2 + d3 c3, scaled
    const Vec3f sum = vec3f::add(vec3f::add(vec3f::scale(c1, d1), vec3f::scale(c2, d2)), vec3f::scale(c3, d3));
    out = vec3f::scale(sum, s);
    return true;
}

/**
 * each neighbouring face plane is offset inward by the convex radius (constant += r) and the up-to-3
 * planes are intersected. for a 2-face vertex the third plane is perpendicular to the first two
 * through the vertex; its n1 × n2 normal is left unnormalized (the intersection is invariant to
 * per-plane scale). computed once per shape at create, so `convex_radius` is passed in rather than
 * read off the shape.
 */
void compute_shrunk_hull_points(collections::Array<Vec3f> &dst, uint32_t num_points, const Vec3f *points, const uint32_t *point_num_faces,
                                const int32_t *point_faces, const Plane *planes, float convex_radius) {
    grow_to(dst, num_points);

    for (uint32_t pi = 0; pi < num_points; pi++) {
        const uint32_t pb = pi * 3;
        const Vec3f position = points[pi];
        const uint32_t num_faces = point_num_faces[pi];

        // first neighbouring face plane (normal is unit; offset inward: constant + r)
        const Plane &plane1 = planes[point_faces[pb]];
        const Vec3f n1 = plane3f::normal(plane1);
        Vec3f result;

        if (num_faces == 1) {
            // simple case: shift back along the single plane normal
            result = vec3f::scale_and_add(position, n1, -convex_radius);
        } else {
            const Plane &plane2 = planes[point_faces[pb + 1]];
            const Vec3f n2 = plane3f::normal(plane2);

            // offset the two face planes inward by the convex radius (use the stored plane constants)
            const float d1 = plane3f::constant(plane1) + convex_radius;
            const float d2 = plane3f::constant(plane2) + convex_radius;

            // third plane: 3rd face plane (offset inward), or a perpendicular plane through the vertex
            Vec3f n3;
            float d3;
            if (num_faces == 3) {
                const Plane &plane3 = planes[point_faces[pb + 2]];
                n3 = plane3f::normal(plane3);
                d3 = plane3f::constant(plane3) + convex_radius;
            } else {
                n3 = vec3f::cross(n1, n2);
                d3 = -vec3f::dot(n3, position);
            }

            // near-parallel planes: fall back to pushing back along the first plane
            if (!intersect_planes(result, n1, d1, n2, d2, n3, d3)) result = vec3f::scale_and_add(position, n1, -convex_radius);
        }

        dst[pi] = result;
    }
}

void compute_vertex_blocks(collections::Array<V128> &dst, uint32_t num_vertices, const Vec3f *vertices) {
    const uint32_t num_blocks = (num_vertices + 3) / 4;
    dst.reserve(num_blocks * 3);
    for (uint32_t block = 0; block < num_blocks; block++) {
        float lanes[3][4];
        for (uint32_t lane = 0; lane < 4; lane++) {
            const uint32_t index = block * 4 + lane;
            const Vec3f vertex = vertices[index < num_vertices ? index : 0];
            lanes[0][lane] = vec3f::x(vertex);
            lanes[1][lane] = vec3f::y(vertex);
            lanes[2][lane] = vec3f::z(vertex);
        }
        for (uint32_t axis = 0; axis < 3; axis++) dst.push(v4f::load4(lanes[axis]));
    }
}

float scale_convex_radius(float radius, Vec3f scale) {
    // use minimum absolute scale component
    const float min_scale = scalar::min(scalar::min(scalar::abs(vec3f::x(scale)), scalar::abs(vec3f::y(scale))), scalar::abs(vec3f::z(scale)));
    return radius * min_scale;
}

/** a face normal through the inverse scale, renormalized */
static Vec3f scaled_normal(Vec3f normal, Vec3f inverse_scale) {
    const Vec3f n = vec3f::multiply(normal, inverse_scale);
    const float length_sq = vec3f::squared_length(n);
    if (length_sq > 0.0f) return vec3f::scale(n, 1.0f / scalar::sqrt(length_sq));
    return n;
}

/**
 * positions are scaled, face-plane normals transformed by the inverse scale and renormalized, planes
 * rebuilt through the scaled vertex, offset inward by the scaled convex radius, then intersected.
 * the 2-face third plane uses the unnormalized cross of n1, n2.
 */
void compute_scaled_shrunk_hull_points(Vec3f *dst, uint32_t num_points, const Vec3f *points, const uint32_t *point_num_faces,
                                       const int32_t *point_faces, const Plane *planes, float convex_radius, Vec3f scale) {
    const float scaled_radius = scale_convex_radius(convex_radius, scale);

    const Vec3f inverse_scale = vec3f::inverse(scale);

    for (uint32_t pi = 0; pi < num_points; pi++) {
        const uint32_t pb = pi * 3;
        // scaled vertex position
        const Vec3f position = vec3f::multiply(points[pi], scale);
        const uint32_t num_faces = point_num_faces[pi];

        const Vec3f n1 = scaled_normal(plane3f::normal(planes[point_faces[pb]]), inverse_scale);
        Vec3f result;

        if (num_faces == 1) {
            result = vec3f::scale_and_add(position, n1, -scaled_radius);
        } else {
            const Vec3f n2 = scaled_normal(plane3f::normal(planes[point_faces[pb + 1]]), inverse_scale);

            // planes rebuilt through the scaled vertex, offset inward by the scaled convex radius
            const float d1 = -vec3f::dot(n1, position) + scaled_radius;
            const float d2 = -vec3f::dot(n2, position) + scaled_radius;

            Vec3f n3;
            float d3;
            if (num_faces == 3) {
                n3 = scaled_normal(plane3f::normal(planes[point_faces[pb + 2]]), inverse_scale);
                d3 = -vec3f::dot(n3, position) + scaled_radius;
            } else {
                // third plane perpendicular to the first two, through the scaled vertex (unnormalized normal)
                n3 = vec3f::cross(n1, n2);
                d3 = -vec3f::dot(n3, position);
            }

            if (!intersect_planes(result, n1, d1, n2, d2, n3, d3)) result = vec3f::scale_and_add(position, n1, -scaled_radius);
        }

        dst[pi] = result;
    }
}

}  // namespace support

TUMBLE_NAMESPACE_END
