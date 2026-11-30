#include "tumble/physics/collision/support.h"

#include "tumble/math/mat4f.h"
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
 * translation survives
 */
Vec3f sphere_support(Support &support, Vec3f direction) {
    const Vec3f point = add_radius_along(vec3f::zero(), direction, support.add_radius);
    if (support.has_transform) return {vec3f::fix_w(v4f::add(point.v, support.transform.c[3]))};
    return point;
}

/** the near end of the core segment */
Vec3f capsule_support(Support &support, Vec3f direction) {
    const Vec3f local = to_local_direction(support, direction);
    const float half_height = support.capsule.half_height;
    const Vec3f point = vec3f::make(0.0f, vec3f::y(local) > 0.0f ? half_height : -half_height, 0.0f);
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
void set_triangle_support(Support &out, Vec3f a, Vec3f b, Vec3f c) {
    out.get_support = triangle_support;
    out.has_transform = false;
    out.add_radius = 0.0f;
    out.radius = 0.0f;
    out.triangle.vertices[0] = a;
    out.triangle.vertices[1] = b;
    out.triangle.vertices[2] = c;
}

/** polygon face (kcc): borrows the face's vertex array (read-only, valid for this pair) */
void set_polygon_support(Support &out, const Vec3f *vertices, uint32_t vertex_count) {
    out.get_support = hull_support;  // a face is just a convex vertex set
    out.has_transform = false;
    out.add_radius = 0.0f;
    out.radius = 0.0f;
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
    out.radius = 0.0f;
    out.point = point;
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

}  // namespace support

TUMBLE_NAMESPACE_END
