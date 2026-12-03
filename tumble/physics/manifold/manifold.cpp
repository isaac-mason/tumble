#include "tumble/physics/manifold/manifold.h"

#include "tumble/math/scalar.h"
#include "tumble/physics/manifold/clip.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace manifold {

void swap_shapes(ContactManifold &m) {
    m.world_space_normal = vec3f::negate(m.world_space_normal);

    const SubShapeId sub_shape_id = m.sub_shape_id_a;
    m.sub_shape_id_a = m.sub_shape_id_b;
    m.sub_shape_id_b = sub_shape_id;

    for (uint32_t i = 0; i < m.num_contact_points; i++) {
        const Vec3f point = m.relative_contact_points_on_a[i];
        m.relative_contact_points_on_a[i] = m.relative_contact_points_on_b[i];
        m.relative_contact_points_on_b[i] = point;
    }
}

static void set_single_point(ContactManifold &out, Vec3f contact_point_1, Vec3f contact_point_2) {
    out.relative_contact_points_on_a[0] = vec3f::subtract(contact_point_1, out.base_offset);
    out.relative_contact_points_on_b[0] = vec3f::subtract(contact_point_2, out.base_offset);
    out.num_contact_points = 1;
}

void manifold_between_two_faces(ContactManifold &out, Vec3f contact_point_1, Vec3f contact_point_2, Vec3f penetration_axis,
                                float max_contact_distance, const SupportingFace &shape_1_face,
                                const SupportingFace &shape_2_face) {
    TUMBLE_ASSERT(max_contact_distance > 0.0f);

    out.num_contact_points = 0;

    // both faces need at least 2 vertices or else there can never be more than 1 contact point.
    // at least one face needs at least 3 vertices (when both have 2, only exactly matching edges give 2 contact
    // points, and that situation is unstable anyhow)
    const uint32_t num_vertices_1 = shape_1_face.num_vertices, num_vertices_2 = shape_2_face.num_vertices;
    if ((num_vertices_1 < num_vertices_2 ? num_vertices_1 : num_vertices_2) >= 2 &&
        (num_vertices_1 > num_vertices_2 ? num_vertices_1 : num_vertices_2) >= 3) {
        // swap the shapes if the 2nd face doesn't have enough vertices
        const bool swapped = num_vertices_2 < 3;
        const SupportingFace &face_1 = swapped ? shape_2_face : shape_1_face;
        const SupportingFace &face_2 = swapped ? shape_1_face : shape_2_face;
        Vec3f *contact_points_1 = swapped ? out.relative_contact_points_on_b : out.relative_contact_points_on_a;
        Vec3f *contact_points_2 = swapped ? out.relative_contact_points_on_a : out.relative_contact_points_on_b;
        const Vec3f axis = swapped ? vec3f::negate(penetration_axis) : penetration_axis;

        // plane origin and first edge from face 1
        const Vec3f plane_origin = face_1.vertices[0];
        const Vec3f first_edge = vec3f::subtract(face_1.vertices[1], plane_origin);

        Vec3f plane_normal;
        SupportingFace clipped_face;
        clipped_face.num_vertices = 0;
        if (face_1.num_vertices >= 3) {
            // clip the polygon of face 2 against that of 1
            clip::clip_poly_vs_poly(clipped_face, face_2, face_1, axis);

            // three vertices, can just calculate the normal
            const Vec3f second_edge = vec3f::subtract(face_1.vertices[2], plane_origin);
            plane_normal = vec3f::cross(first_edge, second_edge);
        } else {
            // clip the polygon of face 2 against the edge of 1
            clip::clip_poly_vs_edge(clipped_face, face_2, plane_origin, face_1.vertices[1], axis);

            // two vertices: a perpendicular to the edge and penetration axis, crossed with the edge, forms the normal
            const Vec3f perpendicular = vec3f::cross(first_edge, axis);
            plane_normal = vec3f::cross(perpendicular, first_edge);
        }

        // if penetration axis and plane normal are perpendicular, fall back to the contact points
        const float penetration_axis_dot_plane_normal = vec3f::dot(axis, plane_normal);
        if (penetration_axis_dot_plane_normal != 0.0f) {
            const float penetration_axis_len = vec3f::length(axis);

            for (uint32_t i = 0; i < clipped_face.num_vertices; i++) {
                const Vec3f p2 = clipped_face.vertices[i];

                // project p2 back onto the plane of face 1, solving:
                // p1 = p2 + distance * penetration_axis / |penetration_axis|
                // (p1 - plane_origin) . plane_normal = 0
                // distance = -|penetration_axis| * (p2 - plane_origin) . plane_normal / penetration_axis . plane_normal
                // (the -|penetration_axis| term is left out here and folded in below)
                const float distance = vec3f::dot(vec3f::subtract(p2, plane_origin), plane_normal) / penetration_axis_dot_plane_normal;

                // keep the point if it is less than max_contact_distance in front of the plane of face 1
                if (distance * penetration_axis_len < max_contact_distance) {
                    const Vec3f p1 = vec3f::scale_and_add(p2, axis, -distance);
                    const uint32_t index = out.num_contact_points;
                    contact_points_1[index] = vec3f::subtract(p1, out.base_offset);
                    contact_points_2[index] = vec3f::subtract(p2, out.base_offset);
                    out.num_contact_points++;

                    if (out.num_contact_points >= MAX_CLIPPING_CONTACT_POINTS) break;
                }
            }
        }
    }

    // if clipping produced no points, use original contact points
    if (out.num_contact_points == 0) set_single_point(out, contact_point_1, contact_point_2);
}

}  // namespace manifold

TUMBLE_NAMESPACE_END
