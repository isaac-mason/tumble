#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/shapes/convex.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/gjk.h"
#include "tumble/physics/collision/simplex.h"
#include "tumble/physics/collision/support.h"
#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/capsule.h"
#include "tumble/physics/shapes/convex_hull.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace convex {


int32_t get_convex_material(const Shape *shape, SubShapeId sub_shape_id) {
    TUMBLE_ASSERT(sub_shape::is_empty(sub_shape_id));
    (void)sub_shape_id;
    return shape->material_id;
}

/* cast ray */

void cast_ray_vs_convex(CastRayCollector &collector, const CastRaySettings &settings, const Rayf &ray,
                        const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    Support cast_ray_support;
    shapes::set_shape_support(cast_ray_support, shape, transform.scale);
    support::include_radius(cast_ray_support);

    // transform ray from world space to shape local space
    // first, compute inverse quaternion
    const Quatf inv_quat = quatf::conjugate(transform.quaternion);

    // transform ray origin: (origin - position) rotated by inverse quaternion
    Vec3f ray_origin_local = vec3f::subtract(ray.origin, transform.position);
    ray_origin_local = vec3f::transform_quat(ray_origin_local, inv_quat);

    // transform ray direction: direction rotated by inverse quaternion
    Vec3f ray_direction_local = vec3f::transform_quat(ray.direction, inv_quat);

    // scale direction by ray length for gjk
    ray_direction_local = vec3f::scale(ray_direction_local, ray.length);

    // cast ray using gjk
    GjkCastRayResult gjk_result = gjk::create_gjk_cast_ray_result();
    gjk::cast_ray(gjk_result, ray_origin_local, ray_direction_local, 1e-3f, cast_ray_support, collector.early_out_fraction);

    if (!gjk_result.is_hit_found) {
        cast_ray::add_miss(collector);
        return;
    }

    const float fraction = gjk_result.lambda;
    CastRayHit hit = cast_ray::create_hit();
    hit.status = CastRayStatus::COLLIDING;
    hit.sub_shape_id = sub_shape_id.value;
    hit.body_id_b = collector.body_id_b;
    bool hit_added = false;

    // a ray starting inside (fraction 0) only hits when the convex is treated as solid
    if (settings.treat_convex_as_solid || fraction > 0.0f) {
        hit.fraction = scalar::max(0.0f, fraction);
        cast_ray::add_hit(collector, hit);
        hit_added = true;
    }

    // back faces: cast the inverted ray from the early-out fraction back to the forward hit to find the exit
    if (settings.collide_with_backfaces_convex && !cast_ray::should_early_out(collector)) {
        const float start_fraction = scalar::min(1.0f, collector.early_out_fraction);
        const float delta_fraction = fraction - start_fraction;
        if (delta_fraction < 0.0f) {
            const Vec3f inverted_origin = vec3f::scale_and_add(ray_origin_local, ray_direction_local, start_fraction);
            const Vec3f inverted_direction = vec3f::scale(ray_direction_local, delta_fraction);
            gjk::cast_ray(gjk_result, inverted_origin, inverted_direction, 1e-3f, cast_ray_support, 1.0f);

            // a fraction of 0 means the ray ends inside the shape, which is no back face
            if (gjk_result.is_hit_found && gjk_result.lambda > 0.0f) {
                hit.fraction = fraction + (gjk_result.lambda - 1.0f) * delta_fraction;
                cast_ray::add_hit(collector, hit);
                hit_added = true;
            }
        }
    }

    if (!hit_added) cast_ray::add_miss(collector);
}

/* collide point */

void collide_point_vs_convex(CollidePointCollector &collector, const CollidePointSettings &settings,
                             Vec3f point, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                             const Transform &transform_b) {
    Support collide_point_point_support;
    Support collide_point_shape_support;
    // transform point to shape's local space: apply inverse rotation
    const Quatf inv_quat_b = quatf::conjugate(transform_b.quaternion);
    Vec3f local_point = vec3f::subtract(point, transform_b.position);
    local_point = vec3f::transform_quat(local_point, inv_quat_b);

    // early-out: aabb test
    const AABox scaled_aabb = aabox::scale(shape_b->aabb, transform_b.scale);
    if (!aabox::contains_point(scaled_aabb, local_point)) {
        return;
    }

    // point support (always returns the same point)
    support::set_point_support(collide_point_point_support, local_point);

    // get shape support function with scale applied
    shapes::set_shape_support(collide_point_shape_support, shape_b, transform_b.scale);
    support::include_radius(collide_point_shape_support);

    // use point position as initial separating axis guess
    Vec3f initial_direction = local_point;
    if (vec3f::squared_length(initial_direction) < 1e-10f) {
        // if point is at origin, use arbitrary direction
        initial_direction = vec3f::make(0.0f, 1.0f, 0.0f);
    }

    // run gjk to test intersection
    GjkClosestPoints gjk_result = gjk::create_gjk_closest_points();
    gjk::closest_points(gjk_result, collide_point_shape_support, collide_point_point_support, settings.collision_tolerance,
                        initial_direction,
                        0.0f);  // max_distance_squared = 0 (only care about intersection)

    // if squared distance is very small, point is inside
    const float tolerance_sq = settings.collision_tolerance * settings.collision_tolerance;
    if (gjk_result.squared_distance <= tolerance_sq) {
        CollidePointHit hit = collide_point::create_hit();
        hit.sub_shape_id_b = sub_shape_id_b.value;
        hit.body_id_b = collector.body_id_b;
        collide_point::add_hit(collector, hit);
    }
}

/* collide convex vs convex */

bool get_convex_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch) {
    const GetConvexGeometryFn get = shapes::def_of(shape).get_convex_geometry;
    if (get == nullptr || !get(out, shape, scale, scratch)) return false;
    switch (out.kind) {
        case ConvexGeometry::Kind::SPHERE:
            out.reach = vec3f::length(vec3f::load(out.sphere.center)) + out.sphere.radius;
            break;
        case ConvexGeometry::Kind::CAPSULE:
            out.reach = scalar::max(vec3f::length(vec3f::load(out.capsule.center1)), vec3f::length(vec3f::load(out.capsule.center2))) +
                        out.capsule.radius;
            break;
        case ConvexGeometry::Kind::POLYTOPE:
            out.reach = out.polytope->reach;
            break;
    }
    return true;
}

static bool is_unit(Vec3f scale) { return vec3f::x(scale) == 1.0f && vec3f::y(scale) == 1.0f && vec3f::z(scale) == 1.0f; }

bool sphere_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &) {
    out.kind = ConvexGeometry::Kind::SPHERE;
    out.sphere = {{0.0f, 0.0f, 0.0f}, shapes::as<SphereShape>(shape).radius * scalar::abs(vec3f::x(scale))};
    return true;
}

bool capsule_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &) {
    const CapsuleShape &capsule = shapes::as<CapsuleShape>(shape);
    const float s = scalar::abs(vec3f::x(scale));
    const float h = capsule.half_height_of_cylinder * s;
    out.kind = ConvexGeometry::Kind::CAPSULE;
    out.capsule = {{0.0f, -h, 0.0f}, {0.0f, h, 0.0f}, capsule.radius * s};
    return true;
}

bool box_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch) {
    const BoxShape &box = shapes::as<BoxShape>(shape);
    out.kind = ConvexGeometry::Kind::POLYTOPE;
    Float3 half_extents;
    vec3f::store(half_extents, vec3f::multiply(vec3f::abs(scale), box.half_extents));
    polytope::make_box(scratch.polytope, half_extents, scratch.bytes);
    out.polytope = &scratch.polytope;
    return true;
}

bool hull_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch) {
    const Polytope &hull = shapes::as<ConvexHullShape>(shape).data->polytope;
    out.kind = ConvexGeometry::Kind::POLYTOPE;
    if (is_unit(scale)) {
        out.polytope = &hull;
        return true;
    }
    Float3 s;
    vec3f::store(s, scale);
    polytope::scale(scratch.polytope, hull, s, scratch.bytes);
    out.polytope = &scratch.polytope;
    return true;
}

void collide_geometries(LocalManifold &out, const ConvexGeometry &a, const ConvexGeometry &b, const Mat4f &b_in_a, float speculative_distance,
                        ConvexPairCache *cache) {
    using Kind = ConvexGeometry::Kind;
    if (b.kind > a.kind) {
        Mat4f a_in_b = mat4f::identity();
        mat4f::invert(a_in_b, b_in_a);
        collide_geometries(out, b, a, a_in_b, speculative_distance, cache);
        convex_manifold::flip(out, b_in_a);
        return;
    }
    switch (a.kind) {
        case Kind::SPHERE:
            convex_manifold::collide_spheres(out, a.sphere, b.sphere, b_in_a, speculative_distance);
            return;
        case Kind::CAPSULE:
            if (b.kind == Kind::SPHERE) {
                convex_manifold::collide_capsule_and_sphere(out, a.capsule, b.sphere, b_in_a, speculative_distance);
            } else {
                convex_manifold::collide_capsules(out, a.capsule, b.capsule, b_in_a, speculative_distance);
            }
            return;
        case Kind::POLYTOPE: {
            GjkCache *gjk = cache != nullptr ? &cache->gjk : nullptr;
            if (b.kind == Kind::SPHERE) {
                convex_manifold::collide_polytope_and_sphere(out, *a.polytope, b.sphere, b_in_a, speculative_distance, gjk);
            } else if (b.kind == Kind::CAPSULE) {
                convex_manifold::collide_polytope_and_capsule(out, *a.polytope, b.capsule, b_in_a, speculative_distance, gjk);
            } else {
                SatCache local = convex_manifold::create_sat_cache();
                convex_manifold::collide_polytopes(out, *a.polytope, *b.polytope, b_in_a, speculative_distance,
                                                   cache != nullptr ? cache->sat : local);
            }
            return;
        }
    }
}

void add_manifold_hit(CollideShapeCollector &collector, const CollideShapeSettings &settings, const LocalManifold &manifold,
                      const Shape *shape_a, SubShapeId sub_shape_id_a, const Shape *shape_b, SubShapeId sub_shape_id_b,
                      const Mat4f &b_in_a, const Mat4f &a_in_world, Vec3f scale_a, Vec3f scale_b) {
    if (manifold.count == 0) return;

    uint32_t deepest = 0;
    for (uint32_t i = 1; i < manifold.count; i++) {
        if (manifold.points[i].separation < manifold.points[deepest].separation) deepest = i;
    }
    const float penetration = -manifold.points[deepest].separation;
    if (-penetration >= collector.early_out_fraction) return;

    const Vec3f local_normal = vec3f::load(manifold.normal);
    const Vec3f normal = mat4f::multiply3x3_vec(a_in_world, local_normal);

    CollideShapeHit hit = collide_shape::create_hit();
    const uint32_t count = manifold.count < collide_shape::MAX_HIT_POINTS ? manifold.count : collide_shape::MAX_HIT_POINTS;
    hit.points_origin = settings.relative_witnesses ? mat4f::get_translation(a_in_world) : vec3f::zero();
    hit.has_features = settings.relative_witnesses;
    for (uint32_t i = 0; i < count; i++) {
        const ManifoldPoint &point = manifold.points[i];
        const Vec3f local = vec3f::load(point.point);
        const Vec3f reference = settings.relative_witnesses ? mat4f::multiply3x3_vec(a_in_world, local) : vec3f::transform_mat4(local, a_in_world);
        const float half = 0.5f * point.separation;
        hit.points_a[i] = vec3f::scale_and_add(reference, normal, -half);
        hit.points_b[i] = vec3f::scale_and_add(reference, normal, half);
        hit.features[i] = point.feature_id;
    }
    hit.num_points = count;
    hit.point_a = vec3f::add(hit.points_origin, hit.points_a[deepest < count ? deepest : 0]);
    hit.point_b = vec3f::add(hit.points_origin, hit.points_b[deepest < count ? deepest : 0]);
    hit.penetration_axis = normal;
    hit.penetration = penetration;
    hit.sub_shape_id_a = sub_shape_id_a;
    hit.sub_shape_id_b = sub_shape_id_b;
    hit.body_id_b = collector.body_id_b;

    if (settings.collect_faces) {
        shapes::get_shape_supporting_face(hit.face_a, shape_a, sub_shape_id_a, vec3f::negate(local_normal), a_in_world, scale_a);
        const Vec3f face_direction_b = mat4f::multiply3x3_transposed_vec(b_in_a, local_normal);
        shapes::get_shape_supporting_face(hit.face_b, shape_b, sub_shape_id_b, face_direction_b, mat4f::multiply(a_in_world, b_in_a), scale_b);
    }

    collide_shape::add_hit(collector, hit);
}

static bool is_feature_active(convex_manifold::TriangleFeature feature, uint32_t active_edges) {
    using Feature = convex_manifold::TriangleFeature;
    switch (feature) {
        case Feature::EDGE_1:
            return (active_edges & 0b001) != 0;
        case Feature::EDGE_2:
            return (active_edges & 0b010) != 0;
        case Feature::EDGE_3:
            return (active_edges & 0b100) != 0;
        case Feature::VERTEX_1:
            return (active_edges & 0b101) != 0;
        case Feature::VERTEX_2:
            return (active_edges & 0b011) != 0;
        case Feature::VERTEX_3:
            return (active_edges & 0b110) != 0;
        default:
            return true;
    }
}

void collide_geometry_and_triangle(LocalManifold &out, const ConvexGeometry &geometry, const Float3 *triangle, uint32_t active_edges,
                                   float speculative_distance, SatCache *cache) {
    using Kind = ConvexGeometry::Kind;
    switch (geometry.kind) {
        case Kind::SPHERE:
            convex_manifold::collide_triangle_and_sphere(out, triangle, geometry.sphere, speculative_distance);
            break;
        case Kind::CAPSULE:
            convex_manifold::collide_triangle_and_capsule(out, triangle, geometry.capsule, speculative_distance);
            break;
        case Kind::POLYTOPE: {
            SatCache local = convex_manifold::create_sat_cache();
            convex_manifold::collide_triangle_and_polytope(out, triangle, *geometry.polytope, speculative_distance, cache != nullptr ? *cache : local);
            break;
        }
    }
    if (out.count == 0 || active_edges == 0b111) return;
    const convex_manifold::TriangleFeature feature = out.triangle_feature == convex_manifold::TriangleFeature::POLYTOPE_FACE
                                                         ? convex_manifold::touched_triangle_feature(out, triangle)
                                                         : out.triangle_feature;
    if (is_feature_active(feature, active_edges)) return;
    switch (geometry.kind) {
        case Kind::SPHERE:
            convex_manifold::collide_triangle_face_and_sphere(out, triangle, geometry.sphere, speculative_distance);
            break;
        case Kind::CAPSULE:
            convex_manifold::collide_triangle_face_and_capsule(out, triangle, geometry.capsule, speculative_distance);
            break;
        case Kind::POLYTOPE:
            convex_manifold::collide_triangle_face_and_polytope(out, triangle, *geometry.polytope, speculative_distance);
            break;
    }
}

void collide_geometry_and_plane(LocalManifold &out, const ConvexGeometry &geometry, Float4 plane, float speculative_distance) {
    switch (geometry.kind) {
        case ConvexGeometry::Kind::SPHERE:
            convex_manifold::collide_plane_and_sphere(out, plane, geometry.sphere, speculative_distance);
            return;
        case ConvexGeometry::Kind::CAPSULE:
            convex_manifold::collide_plane_and_capsule(out, plane, geometry.capsule, speculative_distance);
            return;
        case ConvexGeometry::Kind::POLYTOPE:
            convex_manifold::collide_plane_and_polytope(out, plane, *geometry.polytope, speculative_distance);
            return;
    }
}

void add_reversed_hit(CollideShapeCollector &collector, const CollideShapeSettings &settings, const LocalManifold &manifold,
                      const Shape *shape_a, SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b, const Mat4f &a_in_world, Vec3f scale_a,
                      const SupportingFace *face_b, uint32_t primitive) {
    if (manifold.count == 0) return;

    uint32_t deepest = 0;
    for (uint32_t i = 1; i < manifold.count; i++) {
        if (manifold.points[i].separation < manifold.points[deepest].separation) deepest = i;
    }
    const float penetration = -manifold.points[deepest].separation;
    if (-penetration >= collector.early_out_fraction) return;

    const Vec3f local_normal = vec3f::negate(vec3f::load(manifold.normal));
    const Vec3f normal = mat4f::multiply3x3_vec(a_in_world, local_normal);

    CollideShapeHit hit = collide_shape::create_hit();
    const uint32_t count = manifold.count < collide_shape::MAX_HIT_POINTS ? manifold.count : collide_shape::MAX_HIT_POINTS;
    hit.points_origin = settings.relative_witnesses ? mat4f::get_translation(a_in_world) : vec3f::zero();
    hit.has_features = settings.relative_witnesses && primitive != UINT32_MAX;
    for (uint32_t i = 0; i < count; i++) {
        const ManifoldPoint &point = manifold.points[i];
        const Vec3f local = vec3f::load(point.point);
        const Vec3f reference = settings.relative_witnesses ? mat4f::multiply3x3_vec(a_in_world, local) : vec3f::transform_mat4(local, a_in_world);
        surface_witnesses(hit.points_a[i], hit.points_b[i], reference, normal, point.separation, manifold.points_on_b);
        hit.features[i] = point.feature_id;
        hit.primitives[i] = primitive;
    }
    hit.num_points = count;
    hit.point_a = vec3f::add(hit.points_origin, hit.points_a[deepest < count ? deepest : 0]);
    hit.point_b = vec3f::add(hit.points_origin, hit.points_b[deepest < count ? deepest : 0]);
    hit.penetration_axis = normal;
    hit.penetration = penetration;
    hit.sub_shape_id_a = sub_shape_id_a;
    hit.sub_shape_id_b = sub_shape_id_b;
    hit.body_id_b = collector.body_id_b;

    if (settings.collect_faces) {
        shapes::get_shape_supporting_face(hit.face_a, shape_a, sub_shape_id_a, vec3f::negate(local_normal), a_in_world, scale_a);
        if (face_b != nullptr) face::copy(hit.face_b, *face_b);
    }

    collide_shape::add_hit(collector, hit);
}

void add_triangle_hit(CollideShapeCollector &collector, const CollideShapeSettings &settings, const LocalManifold &manifold,
                      const Shape *shape_a, SubShapeId sub_shape_id_a, const Float3 *triangle, SubShapeId sub_shape_id_b,
                      const Mat4f &a_in_world, Vec3f scale_a, uint32_t primitive) {
    SupportingFace face;
    face.num_vertices = 0;
    if (settings.collect_faces) {
        face.num_vertices = 3;
        for (uint32_t i = 0; i < 3; i++) face.vertices[i] = vec3f::transform_mat4(vec3f::load(triangle[i]), a_in_world);
    }
    add_reversed_hit(collector, settings, manifold, shape_a, sub_shape_id_a, sub_shape_id_b, a_in_world, scale_a, &face, primitive);
}

void add_cell_face_hit(CollideShapeCollector &collector, const CollideShapeSettings &settings, const LocalManifold (&manifolds)[2],
                       const Shape *shape_a, SubShapeId leaf_a, const Float3 (&triangles)[6], SubShapeId face_id,
                       const Mat4f &a_in_world, Vec3f scale_a) {
    // Queries consume individual triangle hits. The rigid-body path needs one manifold for this public face.
    if (!settings.relative_witnesses) {
        for (uint32_t t = 0; t < 2; ++t)
            add_triangle_hit(collector, settings, manifolds[t], shape_a, leaf_a, triangles + 3 * t, face_id, a_in_world, scale_a, t);
        return;
    }
    ContactManifold patch = manifold::create();
    CollideShapeHit representative = collide_shape::create_hit();
    for (uint32_t t = 0; t < 2; ++t) {
        CollideShapeHit hit;
        CollideShapeCollector one = collide_shape::create_collector(CollectorKind::CUSTOM);
        one.context = &hit;
        one.custom_add_hit = [](CollideShapeCollector &out, const CollideShapeHit &value) {
            *static_cast<CollideShapeHit *>(out.context) = value;
            out.has_hit = true;
        };
        one.body_id_b = collector.body_id_b;
        one.early_out_fraction = collector.early_out_fraction;
        add_triangle_hit(one, settings, manifolds[t], shape_a, leaf_a, triangles + 3 * t, face_id, a_in_world, scale_a, t);
        if (!one.has_hit) continue;
        if (patch.num_contact_points == 0 || hit.penetration > representative.penetration) representative = hit;
        for (uint32_t j = 0; j < hit.num_points; ++j) {
            const uint32_t i = patch.num_contact_points++;
            patch.relative_contact_points_on_a[i] = hit.points_a[j];
            patch.relative_contact_points_on_b[i] = hit.points_b[j];
            patch.sources[i] = {leaf_a, face_id, t, hit.features[j]};
        }
    }
    if (patch.num_contact_points == 0) return;
    if (patch.num_contact_points > manifold::MAX_CONTACT_POINTS)
        manifold::prune_contact_points(patch, vec3f::normalize(representative.penetration_axis));
    representative.num_points = patch.num_contact_points;
    for (uint32_t i = 0; i < patch.num_contact_points; ++i) {
        representative.points_a[i] = patch.relative_contact_points_on_a[i];
        representative.points_b[i] = patch.relative_contact_points_on_b[i];
        representative.primitives[i] = patch.sources[i].primitive;
        representative.features[i] = patch.sources[i].feature;
    }
    if (settings.collect_faces) {
        representative.face_b.num_vertices = 4;
        for (uint32_t i = 0; i < 4; ++i)
            representative.face_b.vertices[i] = vec3f::transform_mat4(vec3f::load(triangles[i == 3 ? 5 : i]), a_in_world);
    }
    collide_shape::add_hit(collector, representative);
}

uint32_t exposed_cell_faces(CellFace *out, int x, int y, int z, CellSolidFn solid, const void *context) {
    static const int AXES[6][3] = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};
    uint32_t count = 0;
    for (uint32_t d = 0; d < 6; d++) {
        const int *n = AXES[d];
        if (solid(context, x + n[0], y + n[1], z + n[2])) continue;
        // tangents u, v with u x v = n
        const uint32_t axis = d / 2;
        const int sign = (d & 1) ? 1 : -1;
        int u[3] = {0, 0, 0}, v[3] = {0, 0, 0};
        u[(axis + 1) % 3] = 1;
        v[(axis + 2) % 3] = sign;
        CellFace &face = out[count++];
        face.direction = d;
        const float centre[3] = {(float)x + 0.5f + 0.5f * (float)n[0], (float)y + 0.5f + 0.5f * (float)n[1], (float)z + 0.5f + 0.5f * (float)n[2]};
        const float su[4] = {-0.5f, 0.5f, 0.5f, -0.5f};
        const float sv[4] = {-0.5f, -0.5f, 0.5f, 0.5f};
        for (uint32_t k = 0; k < 4; k++) {
            face.corners[k] = {centre[0] + su[k] * (float)u[0] + sv[k] * (float)v[0], centre[1] + su[k] * (float)u[1] + sv[k] * (float)v[1],
                               centre[2] + su[k] * (float)u[2] + sv[k] * (float)v[2]};
        }
        // edge k's neighbour across it: -v, +u, +v, -u
        const int neighbours[4][3] = {{-v[0], -v[1], -v[2]}, {u[0], u[1], u[2]}, {v[0], v[1], v[2]}, {-u[0], -u[1], -u[2]}};
        face.active_edges = 0;
        for (uint32_t k = 0; k < 4; k++) {
            if (!solid(context, x + neighbours[k][0], y + neighbours[k][1], z + neighbours[k][2])) face.active_edges |= 1u << k;
        }
    }
    return count;
}

void collide_geometry_and_cell_face(LocalManifold out[2], Float3 triangles[6], const ConvexGeometry &geometry, const Float3 corners[4],
                                    uint32_t active_edges, float speculative_distance) {
    triangles[0] = corners[0];
    triangles[1] = corners[1];
    triangles[2] = corners[2];
    triangles[3] = corners[0];
    triangles[4] = corners[2];
    triangles[5] = corners[3];
    const uint32_t first = active_edges & 0b011;
    const uint32_t second = (active_edges >> 1) & 0b110;
    collide_geometry_and_triangle(out[0], geometry, triangles, first, speculative_distance, nullptr);
    collide_geometry_and_triangle(out[1], geometry, triangles + 3, second, speculative_distance, nullptr);
}

static thread_local PolytopeScratch g_pair_scratch[2];

bool collide_convex_pair(LocalManifold &out, const Shape *shape_a, const Transform &transform_a, const Shape *shape_b,
                         const Transform &transform_b, float speculative_distance, ConvexPairCache &cache, PolytopeScratch scratch[2]) {
    ConvexGeometry geometry_a, geometry_b;
    if (!get_convex_geometry(geometry_a, shape_a, transform_a.scale, scratch[0]) ||
        !get_convex_geometry(geometry_b, shape_b, transform_b.scale, scratch[1])) {
        return false;
    }
    out.count = 0;
    const Vec3f offset = vec3f::subtract(transform_b.position, transform_a.position);
    const float reach = geometry_a.reach + geometry_b.reach + speculative_distance;
    if (vec3f::squared_length(offset) > reach * reach) return true;

    const Quatf inv_quat_a = quatf::conjugate(transform_a.quaternion);
    const Quatf relative_rot = quatf::multiply(inv_quat_a, transform_b.quaternion);
    const Vec3f relative_pos = vec3f::transform_quat(offset, inv_quat_a);
    const Mat4f b_in_a = mat4f::from_rotation_translation(relative_rot, relative_pos);
    collide_geometries(out, geometry_a, geometry_b, b_in_a, speculative_distance, &cache);
    return true;
}

void collide_convex_vs_convex(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                              const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                              const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const Quatf inv_quat_a = quatf::conjugate(transform_a.quaternion);
    const Quatf relative_rot = quatf::multiply(inv_quat_a, transform_b.quaternion);
    const Vec3f relative_pos = vec3f::transform_quat(vec3f::subtract(transform_b.position, transform_a.position), inv_quat_a);
    const Mat4f transform_a_in_world = mat4f::from_rotation_translation(transform_a.quaternion, transform_a.position);
    const Mat4f transform_b_in_a = mat4f::from_rotation_translation(relative_rot, relative_pos);
    collide_convex_vs_convex_local(collector, settings, shape_a, sub_shape_id_a.value, shape_b, sub_shape_id_b.value, transform_b_in_a,
                                   transform_a_in_world, transform_a.scale, transform_b.scale);
}

void collide_convex_vs_convex_local(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                                    const Shape *shape_a, SubShapeId sub_shape_id_a, const Shape *shape_b,
                                    SubShapeId sub_shape_id_b, const Mat4f &transform_b_in_a, const Mat4f &transform_a_in_world,
                                    Vec3f scale_a, Vec3f scale_b, ConvexPairCache *cache) {
    ConvexGeometry geometry_a, geometry_b;
    if (!get_convex_geometry(geometry_a, shape_a, scale_a, g_pair_scratch[0]) ||
        !get_convex_geometry(geometry_b, shape_b, scale_b, g_pair_scratch[1])) {
        return;
    }
    LocalManifold manifold;
    collide_geometries(manifold, geometry_a, geometry_b, transform_b_in_a, settings.max_separation_distance, cache);
    add_manifold_hit(collector, settings, manifold, shape_a, sub_shape_id_a, shape_b, sub_shape_id_b, transform_b_in_a, transform_a_in_world,
                     scale_a, scale_b);
}

/* cast convex vs convex */

/**
 * a cast that starts overlapping, its separating axis and points from the shapes' manifold at the start when the deepest
 * point is asked for and the gjk cast has none (no radius to measure it by, or a degenerate axis); the cast direction
 * as the axis when the axis is degenerate otherwise
 */
static void resolve_starting_overlap(GjkCastShapeResult &result, const CastShapeSettings &settings, const Shape *shape_a, Vec3f scale_a,
                                     const Shape *shape_b, Vec3f scale_b, const Mat4f &a_in_b, Vec3f displacement, float radii) {
    const float squared_tolerance = settings.collision_tolerance * settings.collision_tolerance;
    const bool axis_invalid = vec3f::dot(result.separating_axis, result.separating_axis) < squared_tolerance;
    if (settings.return_deepest_point && result.lambda == 0.0f && (radii == 0.0f || axis_invalid)) {
        ConvexGeometry geometry_a, geometry_b;
        if (get_convex_geometry(geometry_a, shape_a, scale_a, g_pair_scratch[0]) && get_convex_geometry(geometry_b, shape_b, scale_b, g_pair_scratch[1])) {
            LocalManifold manifold;
            collide_geometries(manifold, geometry_b, geometry_a, a_in_b, settings.extra_radius, nullptr);
            if (manifold.count == 0) {
                result.hit = false;
                return;
            }
            uint32_t deepest = 0;
            for (uint32_t i = 1; i < manifold.count; i++) {
                if (manifold.points[i].separation < manifold.points[deepest].separation) deepest = i;
            }
            const Vec3f normal = vec3f::load(manifold.normal);
            const Vec3f middle = vec3f::load(manifold.points[deepest].point);
            const float half = 0.5f * manifold.points[deepest].separation;
            result.separating_axis = vec3f::negate(normal);
            result.point_b = vec3f::scale_and_add(middle, normal, -half);
            result.point_a = vec3f::scale_and_add(middle, normal, half);
            return;
        }
    }
    if (axis_invalid) result.separating_axis = displacement;
}

void cast_convex_vs_convex(CastShapeCollector &collector, const CastShapeSettings &settings, const Shape *shape_a,
                           const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, Vec3f displacement_a,
                           const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    // compute inverse of b's quaternion for transforming displacement
    const Quatf inverse_quaternion_b = quatf::conjugate(transform_b.quaternion);

    // transform a into b's local space using matrices
    // cast_transform = inverse(target_transform) * transform_a
    const Mat4f transform_a_mat = mat4f::from_rotation_translation(transform_a.quaternion, transform_a.position);
    Mat4f target_transform = mat4f::from_rotation_translation(transform_b.quaternion, transform_b.position);
    Mat4f inv_target_transform = mat4f::identity(), cast_transform;
    mat4f::invert(inv_target_transform, target_transform);

    // a's start transform in b's space
    cast_transform = mat4f::multiply(inv_target_transform, transform_a_mat);

    // transform displacement to b's space
    const Vec3f displacement_in_b = vec3f::transform_quat(displacement_a, inverse_quaternion_b);

    // delegate to local-space function with world space info for contact points
    cast_convex_vs_convex_local(collector, settings, shape_a, sub_shape_id_a.value, shape_b, sub_shape_id_b.value, cast_transform,
                                transform_a.scale, displacement_in_b, transform_b.scale, target_transform);
}

void cast_convex_vs_convex_local(CastShapeCollector &collector, const CastShapeSettings &settings,
                                 const Shape *shape_a, SubShapeId sub_shape_id_a, const Shape *shape_b,
                                 SubShapeId sub_shape_id_b, const Mat4f &cast_transform, Vec3f scale_a,
                                 Vec3f displacement_in_b, Vec3f scale_b, const Mat4f &target_transform) {
    Support support_a;
    Support support_b;
    shapes::set_shape_support(support_a, shape_a, scale_a);
    shapes::set_shape_support(support_b, shape_b, scale_b);
    const float radius_a = support_a.radius + settings.extra_radius;
    const float radius_b = support_b.radius;

    GjkCastShapeResult gjk_result = gjk::create_gjk_cast_shape_result();
    gjk_result.lambda = collector.early_out_fraction;
    gjk::cast_shape(gjk_result, cast_transform, support_a, support_b, displacement_in_b, settings.collision_tolerance, radius_a, radius_b,
                    collector.early_out_fraction);
    if (gjk_result.hit) resolve_starting_overlap(gjk_result, settings, shape_a, scale_a, shape_b, scale_b, cast_transform, displacement_in_b,
                                                 radius_a + radius_b);

    // check if hit found
    if (!gjk_result.hit) {
        cast_shape::add_miss(collector);
        return;
    }

    // lambda must be within valid sweep range
    if (gjk_result.lambda > 1.0f) {
        cast_shape::add_miss(collector);
        return;
    }

    // back-face culling: reject if shapes are separating (moving apart); a normal perpendicular to the cast is not a back face
    if (!settings.collide_with_backfaces_convex) {
        if (vec3f::dot(gjk_result.separating_axis, displacement_in_b) < 0.0f) {
            cast_shape::add_miss(collector);
            return;
        }
    }

    CastShapeHit hit = cast_shape::create_hit();

    // transform contact points from b's local space to world space using target_transform
    hit.point_a = vec3f::transform_mat4(gjk_result.point_a, target_transform);
    hit.point_b = vec3f::transform_mat4(gjk_result.point_b, target_transform);
    hit.penetration_depth = vec3f::distance(hit.point_a, hit.point_b);

    // reject a starting overlap no deeper than the collector's bound; hits at fraction > 0 past it were already
    // rejected by the gjk cast
    if (gjk_result.lambda == 0.0f && -hit.penetration_depth >= collector.early_out_fraction) {
        cast_shape::add_miss(collector);
        return;
    }

    // transform penetration_axis from b's local space to world space (keep unnormalized)
    hit.penetration_axis = mat4f::multiply3x3_vec(target_transform, gjk_result.separating_axis);

    // compute contact normal as -penetration_axis.normalized()
    hit.normal = vec3f::normalize(hit.penetration_axis);
    hit.normal = vec3f::negate(hit.normal);

    // update result object
    hit.status = CastShapeStatus::COLLIDING;
    hit.fraction = gjk_result.lambda;
    hit.sub_shape_id_a = sub_shape_id_a;
    hit.sub_shape_id_b = sub_shape_id_b;
    hit.body_id_b = collector.body_id_b;

    // extract supporting faces if requested
    if (settings.collect_faces) {
        // calculate transform for shape a at contact point
        // transform_1_to_2 = cast_transform with translation += fraction * displacement_in_b
        Mat4f a_at_contact = cast_transform;
        a_at_contact.c[3] = v4f::add(a_at_contact.c[3], v4f::set_lane<3>(vec3f::scale(displacement_in_b, gjk_result.lambda).v, 0.0f));

        // shape a's world transform at contact = target_transform * a_at_contact
        const Mat4f a_to_world_at_contact = mat4f::multiply(target_transform, a_at_contact);

        // shape a: contact_normal is in b's local space, transform to a's local using transposed rotation
        Vec3f convex_query_normal = mat4f::multiply3x3_transposed_vec(cast_transform, gjk_result.separating_axis);
        convex_query_normal = vec3f::negate(convex_query_normal);
        shapes::get_shape_supporting_face(hit.face_a, shape_a, sub_shape_id_a, convex_query_normal, a_to_world_at_contact, scale_a);

        // shape b: contact_normal (separating_axis) is already in b's local space
        shapes::get_shape_supporting_face(hit.face_b, shape_b, sub_shape_id_b, gjk_result.separating_axis, target_transform, scale_b);
    } else {
        face::clear(hit.face_a);
        face::clear(hit.face_b);
    }

    cast_shape::add_hit(collector, hit);
}

}  // namespace convex

TUMBLE_NAMESPACE_END
