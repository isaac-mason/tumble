#include "tumble/physics/shapes/triangle_mesh.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/transform.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/active_edges.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/collision/cast_utils.h"
#include "tumble/physics/collision/closest_points.h"
#include "tumble/physics/collision/gjk.h"
#include "tumble/physics/collision/simplex.h"
#include "tumble/physics/collision/sphere_triangle.h"
#include "tumble/physics/collision/support.h"
#include "tumble/physics/collision/triangle.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/physics/shapes/utils/bvh.h"
#include "tumble/physics/shapes/utils/triangle_mesh_builder.h"
#include "tumble/physics/shapes/utils/triangle_mesh_bvh.h"
#include "tumble/util/sort.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace triangle_mesh {


/** the walks' fixed stacks: each pop pushes at most two, so this holds any tree up to this deep */
static constexpr int32_t STACK_SIZE = 128;

static inline void push_node(int32_t *stack_nodes, int32_t &stack_size, int32_t node) {
    TUMBLE_ASSERT(stack_size < STACK_SIZE);
    if (stack_size < STACK_SIZE) stack_nodes[stack_size++] = node;
}

static inline void push_node(int32_t *stack_nodes, float *stack_dist, int32_t &stack_size, int32_t node, float distance) {
    TUMBLE_ASSERT(stack_size < STACK_SIZE);
    if (stack_size >= STACK_SIZE) return;
    stack_nodes[stack_size] = node;
    stack_dist[stack_size] = distance;
    stack_size++;
}

Shape *create(const TriangleMeshShapeSettings &settings) {
    TriangleMeshShape::Data *data = triangle_mesh_builder::build(settings);
    if (data == nullptr) return nullptr;
    TriangleMeshShape *shape = shapes::allocate<TriangleMeshShape>();
    shape->data = data;
    // a mesh's materials are its triangles'
    shape->material_id = -1;
    update(shape);
    return shape;
}

static void destroy(Shape *shape) {
    triangle_mesh_data::destroy(shapes::as<TriangleMeshShape>(shape).data);
    shapes::release<TriangleMeshShape>(shape);
}

void update(Shape *shape) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape).data;
    shape->aabb = data.node_count > 0 ? bvh::node_get_bounds(data.nodes, 0) : aabox::make(vec3f::zero(), vec3f::zero());
    shape->center_of_mass = vec3f::zero();
    shape->volume = 0.0f;
}

void compute_mass_properties(MassProperties &out, const Shape *) {
    // triangle meshes are static collision geometry by default.
    // mass properties should be overridden at the body level if needed.
    out.mass = 0.0f;
    out.inertia = mat4f::identity();
}

void get_surface_normal(SurfaceNormalResult &io, const Shape *shape, SubShapeId sub_shape_id) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape).data;
    SubShapeIdBuilder::PopResult pop;
    sub_shape::pop_index(pop, sub_shape_id, data.triangle_count);
    const uint32_t triangle_index = pop.value;

    TUMBLE_ASSERT(triangle_index < data.triangle_count);
    if (triangle_index < data.triangle_count) io.normal = triangle_mesh_data::get_triangle_normal(data, triangle_index);
}

int32_t get_material(const Shape *shape, SubShapeId sub_shape_id) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape).data;
    SubShapeIdBuilder::PopResult pop;
    sub_shape::pop_index(pop, sub_shape_id, data.triangle_count);
    TUMBLE_ASSERT(pop.value < data.triangle_count);
    return triangle_mesh_data::get_material_id(data, pop.value);
}

void get_supporting_face(SupportingFaceResult &io, Vec3f, const Shape *shape, SubShapeId sub_shape_id) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape).data;
    SupportingFace &face = io.face;

    // extract triangle index from sub shape id
    SubShapeIdBuilder::PopResult pop;
    sub_shape::pop_index(pop, sub_shape_id, data.triangle_count);

    Vec3f a, b, c;
    triangle_mesh_data::get_triangle_vertices(a, b, c, data, pop.value);

    // check if scale inverts winding (negative determinant)
    const bool inside_out = face::is_scale_inside_out(io.scale);

    // return the 3 vertices of the triangle, a, b, c reversed to c, b, a when inside out
    const Vec3f first = inside_out ? c : a;
    const Vec3f last = inside_out ? a : c;
    face.num_vertices = 3;
    face.vertices[0] = first;
    face.vertices[1] = b;
    face.vertices[2] = last;

    face::transform_with_mat4_scale(face, io.transform, io.scale);
}

/* cast ray */

void cast_ray_vs_triangle_mesh(CastRayCollector &collector, const CastRaySettings &settings, const Rayf &ray,
                               const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape).data;
    const BvhNode *nodes = data.nodes;

    if (data.node_count == 0) {
        cast_ray::add_miss(collector);
        return;
    }

    // transform the ray into the mesh's unscaled local space: rigid inverse, then divide origin and
    // direction by the scale. the bvh and the vertices are unscaled, so nothing is scaled per
    // triangle; the hit parameter t is unchanged by rescaling origin and direction together, so the
    // fraction needs no correction either
    const Quatf inv_quat = quatf::conjugate(transform.quaternion);

    Vec3f ray_origin_local = vec3f::subtract(ray.origin, transform.position);
    Vec3f ray_direction_local;
    ray_origin_local = vec3f::transform_quat(ray_origin_local, inv_quat);
    ray_direction_local = vec3f::transform_quat(ray.direction, inv_quat);

    const Vec3f scale = transform.scale;
    Rayf local_ray;
    local_ray.origin = vec3f::divide(ray_origin_local, scale);
    local_ray.direction = vec3f::divide(ray_direction_local, scale);
    local_ray.length = ray.length;

    // reciprocals of the local displacement, once per query, for the fraction-space slab tests
    const Vec3f inv_displacement = vec3f::make(cast_utils::safe_reciprocal(vec3f::x(local_ray.direction) * ray.length),
                                    cast_utils::safe_reciprocal(vec3f::y(local_ray.direction) * ray.length),
                                    cast_utils::safe_reciprocal(vec3f::z(local_ray.direction) * ray.length));

    // a mirrored scale needs no winding fix-up: the ray was mirrored into local space with the
    // mesh, so the local front-face test already answers for the world-space surface side
    const bool backface_culling = !settings.collide_with_backfaces_triangles;

    // the collector's early-out fraction, refreshed after each hit. the triangle test gets the same
    // bound in ray units, clamped to the ray length: the initial early-out sits a hair above 1 so
    // that a hit at the very end still counts, but nothing beyond the segment may
    float early_out = collector.early_out_fraction;
    float max_t = early_out < 1.0f ? early_out * ray.length : ray.length;

    bool found_hit = false;
    RayIntersectsTriangleResult hit_result = cast_utils::create_result();

    int32_t stack_nodes[STACK_SIZE];
    float stack_dist[STACK_SIZE];
    int32_t stack_size = 0;
    push_node(stack_nodes, stack_dist, stack_size, 0, -scalar::INF);  // root always visited

    while (stack_size > 0) {
        stack_size--;
        const int32_t node = stack_nodes[stack_size];
        const float node_distance = stack_dist[stack_size];

        // early out: if fraction to this node >= closest hit, skip it. a node is only ever pushed
        // with a finite entry fraction, so no re-test of its bounds is needed here
        if (node_distance >= early_out) continue;

        if (bvh::node_is_leaf(nodes, node)) {
            // leaf: check triangles
            const uint32_t tri_start = triangle_mesh_bvh::node_tri_start(nodes, node);
            const uint32_t tri_count = triangle_mesh_bvh::node_tri_count(nodes, node);
            for (uint32_t i = 0; i < tri_count; i++) {
                // an any-hit collector drops its early-out to zero: nothing further can qualify
                if (early_out <= 0.0f) break;

                const uint32_t triangle_index = tri_start + i;
                Vec3f a, b, c;
                triangle_mesh_data::get_triangle_vertices(a, b, c, data, triangle_index);

                // note: no per-triangle aabb test, the bvh node aabb already provides tight culling
                // and the ray x triangle test is cheap next to a triangle manifold or a shape cast
                cast_utils::ray_intersects_triangle(hit_result, local_ray, max_t, a, b, c, backface_culling);

                // the triangle test already rejected anything beyond max_t
                if (hit_result.hit) {
                    found_hit = true;

                    SubShapeIdBuilder triangle_sub_shape_id;
                    sub_shape::push_index(triangle_sub_shape_id, sub_shape_id, triangle_index, data.triangle_count);

                    CastRayHit hit = cast_ray::create_hit();
                    hit.status = CastRayStatus::COLLIDING;
                    hit.fraction = hit_result.fraction;
                    hit.sub_shape_id = triangle_sub_shape_id.value;
                    hit.body_id_b = collector.body_id_b;
                    cast_ray::add_hit(collector, hit);

                    early_out = collector.early_out_fraction;
                    max_t = early_out < 1.0f ? early_out * ray.length : ray.length;
                }
            }
        } else {
            // internal node: entry fractions of both children; push the farther child first so the
            // closer one is popped first
            const int32_t left = bvh::node_left(node);
            const int32_t right = bvh::node_right(nodes, node);

            const float left_dist = cast_utils::ray_fraction_to_box3(local_ray.origin, inv_displacement, aabox::load(nodes[left].bounds));
            const float right_dist = cast_utils::ray_fraction_to_box3(local_ray.origin, inv_displacement, aabox::load(nodes[right].bounds));

            if (left_dist <= right_dist) {
                if (right_dist < early_out) push_node(stack_nodes, stack_dist, stack_size, right, right_dist);
                if (left_dist < early_out) push_node(stack_nodes, stack_dist, stack_size, left, left_dist);
            } else {
                if (left_dist < early_out) push_node(stack_nodes, stack_dist, stack_size, left, left_dist);
                if (right_dist < early_out) push_node(stack_nodes, stack_dist, stack_size, right, right_dist);
            }
        }
    }

    if (!found_hit) cast_ray::add_miss(collector);
}

/* collide point */

/** counts every crossing of the parity ray, never early-outs */
struct HitCountContext {
    uint32_t hit_count;
    SubShapeId last_sub_shape_id;
};

static void hit_count_add_hit(CastRayCollector &collector, const CastRayHit &hit) {
    HitCountContext &context = *static_cast<HitCountContext *>(collector.context);
    context.hit_count++;
    context.last_sub_shape_id = hit.sub_shape_id;
}

void collide_point_vs_triangle_mesh(CollidePointCollector &collector, const CollidePointSettings &,
                                    Vec3f point, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                                    const Transform &transform_b) {
    // transform point to mesh's local space: inverse rotation, then inverse scale
    const Quatf inv_quat_b = quatf::conjugate(transform_b.quaternion);
    Vec3f local_point = vec3f::subtract(point, transform_b.position);
    local_point = vec3f::transform_quat(local_point, inv_quat_b);
    const Vec3f inv_scale = vec3f::inverse(transform_b.scale);
    local_point = vec3f::multiply(local_point, inv_scale);

    // early exit if point is outside aabb (point is already in unscaled local space)
    const AABox aabb = shape_b->aabb;
    if (!aabox::contains_point(aabb, local_point)) return;

    // construct ray from point in +y direction
    // ray length = 10% longer than aabb height to ensure we exit the mesh
    const Rayf ray = {local_point, vec3f::axis_y(), vec3f::y(aabox::size(aabb)) * 1.1f};

    // a mesh with no height gives a ray of no length, which crosses nothing: the point is outside
    if (ray.length == 0.0f) return;

    // the odd-even rule counts every crossing, front or back
    CastRaySettings cast_ray_settings = cast_ray::default_settings();
    cast_ray_settings.collide_with_backfaces_triangles = true;
    cast_ray_settings.collide_with_backfaces_convex = true;

    HitCountContext context = {0, sub_shape::EMPTY_SUB_SHAPE_ID};
    CastRayCollector hit_counter = cast_ray::create_collector(CollectorKind::CUSTOM);
    hit_counter.body_id_b = collector.body_id_b;
    hit_counter.custom_add_hit = hit_count_add_hit;
    hit_counter.context = &context;

    // cast ray through mesh, counting all triangle intersections; the mesh is already in local space
    const Transform local_space = transform::identity();
    cast_ray_vs_triangle_mesh(hit_counter, cast_ray_settings, ray, shape_b, sub_shape_id_b, local_space);

    // apply odd-even rule (jordan curve theorem)
    // odd number of hits = point is inside
    // even number of hits = point is outside
    if ((context.hit_count & 1) != 0) {
        CollidePointHit hit = collide_point::create_hit();
        hit.sub_shape_id_b = context.last_sub_shape_id;
        hit.body_id_b = collector.body_id_b;
        collide_point::add_hit(collector, hit);
    }
}

/**
 * bring a box from the mesh's scaled local space into the unscaled space its bvh is built in.
 * a negative scale component swaps that axis' min and max, so they are re-ordered.
 */
static AABox divide_box_by_scale(const AABox &box, Vec3f scale) {
    if (vec3f::x(scale) == 1.0f && vec3f::y(scale) == 1.0f && vec3f::z(scale) == 1.0f) return box;

    const V128 lo = v4f::div(box.min.v, scale.v);
    const V128 hi = v4f::div(box.max.v, scale.v);
    // lo < hi ? lo : hi, and lo < hi ? hi : lo, per lane
    const V128 lo_first = v4f::lt(lo, hi);
    return {{v4f::select(lo, hi, lo_first)}, {v4f::select(hi, lo, lo_first)}};
}

static void set_face_triangle(SupportingFace &face, Vec3f a, Vec3f b, Vec3f c) {
    face.num_vertices = 3;
    face.vertices[0] = a;
    face.vertices[1] = b;
    face.vertices[2] = c;
}

static void set_triangle_support(Support &out, Vec3f a, Vec3f b, Vec3f c) { support::set_triangle_support(out, a, b, c); }

/**
 * a cast that starts overlapping the triangle (b's space), its separating axis and points from the triangle's manifold
 * against the shape at the start when the deepest point is asked for and the gjk cast has none; the cast direction as the
 * axis when the axis is degenerate otherwise
 */
static void resolve_starting_overlap(GjkCastShapeResult &result, const CastShapeSettings &settings, const Shape *shape_a, Vec3f scale_a,
                                     const Mat4f &b_to_a, const Mat4f &a_to_b, Vec3f a, Vec3f b, Vec3f c, Vec3f displacement, float radius) {
    const float squared_tolerance = settings.collision_tolerance * settings.collision_tolerance;
    const bool axis_invalid = vec3f::dot(result.separating_axis, result.separating_axis) < squared_tolerance;
    static thread_local PolytopeScratch scratch;
    ConvexGeometry geometry;
    if (settings.return_deepest_point && result.lambda == 0.0f && (radius == 0.0f || axis_invalid) &&
        convex::get_convex_geometry(geometry, shape_a, scale_a, scratch)) {
        Vec3f vertices[3] = {vec3f::transform_mat4(a, b_to_a), vec3f::transform_mat4(b, b_to_a), vec3f::transform_mat4(c, b_to_a)};
        const Vec3f normal = vec3f::cross(vec3f::subtract(vertices[1], vertices[0]), vec3f::subtract(vertices[2], vertices[0]));
        Float3 triangle[3];
        const bool behind = vec3f::dot(normal, vertices[0]) > 0.0f;
        vec3f::store(triangle[0], vertices[0]);
        vec3f::store(triangle[1], vertices[behind ? 2 : 1]);
        vec3f::store(triangle[2], vertices[behind ? 1 : 2]);
        LocalManifold manifold;
        convex::collide_geometry_and_triangle(manifold, geometry, triangle, 0b111, settings.extra_radius, nullptr);
        if (manifold.count == 0) {
            result.hit = false;
            return;
        }
        uint32_t deepest = 0;
        for (uint32_t i = 1; i < manifold.count; i++) {
            if (manifold.points[i].separation < manifold.points[deepest].separation) deepest = i;
        }
        const Vec3f n = vec3f::load(manifold.normal);
        Vec3f on_convex, on_triangle;
        convex::surface_witnesses(on_convex, on_triangle, vec3f::load(manifold.points[deepest].point), vec3f::negate(n),
                                  manifold.points[deepest].separation, manifold.points_on_b);
        result.separating_axis = mat4f::multiply3x3_vec(a_to_b, vec3f::negate(n));
        result.point_a = vec3f::transform_mat4(on_convex, a_to_b);
        result.point_b = vec3f::transform_mat4(on_triangle, a_to_b);
        return;
    }
    if (axis_invalid) result.separating_axis = displacement;
}

/* cast shape */

void cast_convex_vs_triangle_mesh(CastShapeCollector &collector, const CastShapeSettings &settings,
                                  const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                  Vec3f displacement_a, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                                  const Transform &transform_b) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape_b).data;
    const BvhNode *nodes = data.nodes;

    // early out if there are no triangles
    if (data.node_count == 0) return;

    const Vec3f scale_a = transform_a.scale;
    const Vec3f scale_b = transform_b.scale;

    // transform a into b's local space (as cast_convex_vs_convex): rotation and translation only, a's
    // scale goes to its support
    const Mat4f transform_a_mat = mat4f::from_rotation_translation(transform_a.quaternion, transform_a.position);
    const Mat4f target_transform = mat4f::from_rotation_translation(transform_b.quaternion, transform_b.position);
    Mat4f inv_target_transform = mat4f::identity(), cast_transform;
    mat4f::invert(inv_target_transform, target_transform);

    // a's start transform in b's space
    cast_transform = mat4f::multiply(inv_target_transform, transform_a_mat);

    // transform displacement to b's space
    const Vec3f displacement_in_b = mat4f::multiply3x3_vec(inv_target_transform, displacement_a);

    // compute base aabb of shape a at t=0 in mesh local space, then into the unscaled space the bvh
    // is built in. the cast itself stays in scaled mesh space; the walk ray, half-extents and
    // displacement below are the unscaled-space copies
    const AABox swept_aabb = divide_box_by_scale(aabox::transform_mat4(aabox::scale(shape_a->aabb, scale_a), cast_transform), scale_b);
    const Vec3f walk_displacement = vec3f::divide(displacement_in_b, scale_b);

    Support support_a;
    Support cast_triangle_support;
    shapes::set_shape_support(support_a, shape_a, scale_a);
    const float radius_a = support_a.radius + settings.extra_radius;
    Mat4f mesh_to_a = mat4f::identity();
    mat4f::invert(mesh_to_a, cast_transform);

    // determine if shape is inside out or not
    const float scale_sign = vec3f::is_scale_inside_out(scale_b) ? -1.0f : 1.0f;

    // cast ray: swept aabb center along the normalized displacement
    Rayf walk_ray;
    walk_ray.origin = aabox::center(swept_aabb);
    walk_ray.length = vec3f::length(walk_displacement);
    const float inv_ray_length = walk_ray.length > 1e-10f ? 1.0f / walk_ray.length : 0.0f;
    walk_ray.direction = vec3f::scale(walk_displacement, inv_ray_length);

    // half-extents of the base aabb
    const Vec3f half_extents = vec3f::add(aabox::extents(swept_aabb), vec3f::divide(vec3f::splat(settings.extra_radius), vec3f::abs(scale_b)));

    // the active edge movement hint in the mesh's local space
    Vec3f active_edge_movement_direction = mat4f::multiply3x3_transposed_vec(target_transform, settings.active_edge_movement_direction);

    int32_t stack_nodes[STACK_SIZE];
    float stack_dist[STACK_SIZE];
    int32_t stack_size = 0;
    push_node(stack_nodes, stack_dist, stack_size, 0, 0.0f);  // root always visited

    while (stack_size > 0) {
        stack_size--;
        const int32_t node = stack_nodes[stack_size];
        const float node_distance = stack_dist[stack_size];

        // early out: if fraction to this node >= closest hit, skip it
        if (node_distance >= scalar::max(scalar::FLOAT_MIN_NORMAL, collector.early_out_fraction)) continue;

        // note: no need to test ray intersection here - we already proved the ray
        // intersects this node's expanded bounds when we computed the distance during push.

        if (bvh::node_is_leaf(nodes, node)) {
            // leaf: test triangles
            const uint32_t tri_start = triangle_mesh_bvh::node_tri_start(nodes, node);
            const uint32_t tri_count = triangle_mesh_bvh::node_tri_count(nodes, node);

            for (uint32_t i = 0; i < tri_count; i++) {
                const uint32_t triangle_index = tri_start + i;

                // triangle aabb (precomputed at build) expanded by the cast shape's half-extents
                const float *triangle_aabb = data.triangle_aabbs + triangle_index * 6;
                const AABox tri_bounds = aabox::expand_by_extents({vec3f::load(triangle_aabb, 0), vec3f::load(triangle_aabb, 3)}, half_extents);

                // early out: ray x triangle expanded bounds
                if (!cast_utils::ray_hits_box3(walk_ray, tri_bounds)) continue;

                // stop once the collector wants no more hits
                if (collector.early_out_fraction <= -collector::UNBOUNDED) return;

                // scaled triangle
                Vec3f a, b, c;
                triangle_mesh_data::get_triangle_vertices(a, b, c, data, triangle_index);
                a = vec3f::multiply(a, scale_b);
                b = vec3f::multiply(b, scale_b);
                c = vec3f::multiply(c, scale_b);

                // scaled triangle normal
                Vec3f edge_a = vec3f::subtract(b, a);
                Vec3f edge_b = vec3f::subtract(c, a);
                Vec3f normal = vec3f::cross(edge_a, edge_b);
                normal = vec3f::scale(normal, scale_sign);

                // backface check
                const bool back_facing = vec3f::dot(normal, displacement_in_b) > 0.0f;
                if (!settings.collide_with_backfaces_triangles && back_facing) continue;

                set_triangle_support(cast_triangle_support, a, b, c);

                // a folded into b's space by cast_transform
                GjkCastShapeResult gjk_result = gjk::create_gjk_cast_shape_result();
                gjk::cast_shape(gjk_result, cast_transform, support_a, cast_triangle_support, displacement_in_b, settings.collision_tolerance,
                                radius_a, 0.0f, collector.early_out_fraction);
                if (gjk_result.hit) resolve_starting_overlap(gjk_result, settings, shape_a, scale_a, mesh_to_a, cast_transform, a, b, c, displacement_in_b, radius_a);
                if (!gjk_result.hit) continue;

                const float penetration_depth = vec3f::distance(gjk_result.point_a, gjk_result.point_b);

                // early out: if this hit is deeper than the collector's early out value
                if (gjk_result.lambda == 0.0f && -penetration_depth >= collector.early_out_fraction) continue;

                // active edge detection - correct normal if hitting inactive edge
                const uint32_t triangle_active_edges = triangle_mesh_data::get_active_edges(data, triangle_index);
                if (settings.collide_only_with_active_edges && triangle_active_edges != 0b111) {
                    // the triangle normal is flipped as the axis points towards the triangle instead of away
                    const Vec3f triangle_normal_for_fix = back_facing ? normal : vec3f::negate(normal);

                    // apply active edge correction (all parameters in mesh's local space)
                    const Vec3f corrected_axis =
                        active_edges::fix_normal(a, b, c, triangle_normal_for_fix, triangle_active_edges, gjk_result.point_b,
                                                 gjk_result.separating_axis, active_edge_movement_direction);
                    gjk_result.separating_axis = corrected_axis;
                }

                CastShapeHit hit = cast_shape::create_hit();

                // convert to world space
                hit.point_a = vec3f::transform_mat4(gjk_result.point_a, target_transform);
                hit.point_b = vec3f::transform_mat4(gjk_result.point_b, target_transform);
                hit.penetration_axis = mat4f::multiply3x3_vec(target_transform, gjk_result.separating_axis);

                hit.status = CastShapeStatus::COLLIDING;
                hit.fraction = gjk_result.lambda;
                hit.normal = vec3f::normalize(hit.penetration_axis);
                hit.normal = vec3f::negate(hit.normal);
                hit.penetration_depth = penetration_depth;
                hit.sub_shape_id_a = sub_shape_id_a.value;

                SubShapeIdBuilder triangle_sub_shape_id;
                sub_shape::push_index(triangle_sub_shape_id, sub_shape_id_b, triangle_index, data.triangle_count);
                hit.sub_shape_id_b = triangle_sub_shape_id.value;
                hit.body_id_b = collector.body_id_b;

                // gather faces if requested
                if (settings.collect_faces) {
                    // face a: the contact normal from b's local space into a's local space through the
                    // transposed 3x3 of cast_transform (inverse rotation)
                    const Vec3f normal_in_b = vec3f::negate(gjk_result.separating_axis);
                    const Vec3f normal_in_a = mat4f::multiply3x3_transposed_vec(cast_transform, normal_in_b);

                    // shape a at the contact: cast_transform with translation += fraction * displacement_in_b, into world space
                    Mat4f a_at_contact = cast_transform;
                    a_at_contact.c[3] = v4f::add(a_at_contact.c[3], v4f::set_lane<3>(vec3f::scale(displacement_in_b, gjk_result.lambda).v, 0.0f));
                    const Mat4f a_to_world_at_contact = mat4f::multiply(target_transform, a_at_contact);

                    shapes::get_shape_supporting_face(hit.face_a, shape_a, sub_shape_id_a.value, normal_in_a, a_to_world_at_contact, scale_a);

                    // face b: the triangle vertices, already scaled and in b's local space, winding swapped
                    // when the scale turns the mesh inside out; to world by rotation + translation only
                    const bool inside_out = scale_sign < 0.0f;
                    set_face_triangle(hit.face_b, a, inside_out ? c : b, inside_out ? b : c);
                    face::transform_with_mat4_rotation_translation(hit.face_b, target_transform);
                } else {
                    face::clear(hit.face_a);
                    face::clear(hit.face_b);
                }

                cast_shape::add_hit(collector, hit);
            }
        } else {
            // internal node: entry fractions of both children's bounds expanded by the cast shape's
            // half-extents, along the ray from the swept aabb centre
            const int32_t left = bvh::node_left(node);
            const int32_t right = bvh::node_right(nodes, node);

            const float left_dist = cast_utils::ray_distance_to_box3(walk_ray, aabox::expand_by_extents(aabox::load(nodes[left].bounds), half_extents));
            const float right_dist = cast_utils::ray_distance_to_box3(walk_ray, aabox::expand_by_extents(aabox::load(nodes[right].bounds), half_extents));

            // floored at FLT_MIN so nodes the cast starts inside survive a hit at fraction 0
            const float positive_early_out = scalar::max(scalar::FLOAT_MIN_NORMAL, collector.early_out_fraction);

            // push farther child first (so closer child is on top of stack), lifo traversal
            if (left_dist <= right_dist) {
                if (right_dist < positive_early_out) push_node(stack_nodes, stack_dist, stack_size, right, right_dist);
                if (left_dist < positive_early_out) push_node(stack_nodes, stack_dist, stack_size, left, left_dist);
            } else {
                if (left_dist < positive_early_out) push_node(stack_nodes, stack_dist, stack_size, left, left_dist);
                if (right_dist < positive_early_out) push_node(stack_nodes, stack_dist, stack_size, right, right_dist);
            }
        }
    }
}

/* collide shape */

/** what testing one triangle against a convex shape shares across a mesh */
struct ConvexTriangleQuery {
    CollideShapeCollector *collector;
    const CollideShapeSettings *settings;
    const TriangleMeshShape::Data *data;
    const Shape *shape_a;
    SubShapeId sub_shape_id_a;
    const SubShapeIdBuilder *sub_shape_id_b;
    ConvexGeometry geometry;
    AABox bounds_of_1;
    Mat4f b_to_a;
    Mat4f a_to_world;
    Vec3f scale_a;
    Vec3f center_a;
    float scale_sign;
};

/** the triangle against the convex shape, a hit added when they touch; whether the collector is done */
static bool collide_convex_and_triangle(const ConvexTriangleQuery &query, uint32_t triangle_index, SatCache *sat) {
    const CollideShapeSettings &settings = *query.settings;
    const TriangleMeshShape::Data &data = *query.data;

    // scaled and transformed into shape a's local space in one affine multiply each
    Vec3f a, b, c;
    triangle_mesh_data::get_triangle_vertices(a, b, c, data, triangle_index);
    a = vec3f::transform_mat4(a, query.b_to_a);
    b = vec3f::transform_mat4(b, query.b_to_a);
    c = vec3f::transform_mat4(c, query.b_to_a);

    if (!aabox::intersects(aabox::from_triangle(a, b, c), query.bounds_of_1)) return false;

    // the front is the side shape a is on, a back face's taken as the front when back faces collide
    const Vec3f normal = vec3f::scale(vec3f::cross(vec3f::subtract(b, a), vec3f::subtract(c, a)), query.scale_sign);
    bool back_facing = vec3f::dot(normal, vec3f::subtract(a, query.center_a)) > 0.0f;
    if (back_facing && !settings.collide_with_backfaces) {
        Float3 corners[3], front_normal;
        vec3f::store(corners[0], a);
        vec3f::store(corners[1], b);
        vec3f::store(corners[2], c);
        vec3f::store(front_normal, vec3f::normalize(normal));
        if (query.geometry.kind != ConvexGeometry::Kind::POLYTOPE ||
            !convex_manifold::polytope_reaches_front_from_beside(*query.geometry.polytope, corners, front_normal)) {
            return false;
        }
        back_facing = false;
    }
    const bool reversed = (query.scale_sign < 0.0f) != back_facing;

    uint32_t active_edges = settings.collide_only_with_active_edges ? triangle_mesh_data::get_active_edges(data, triangle_index) : 0b111;
    Float3 triangle[3];
    vec3f::store(triangle[0], a);
    if (reversed) {
        vec3f::store(triangle[1], c);
        vec3f::store(triangle[2], b);
        active_edges = (active_edges & 0b010) | ((active_edges & 0b001) << 2) | ((active_edges & 0b100) >> 2);
    } else {
        vec3f::store(triangle[1], b);
        vec3f::store(triangle[2], c);
    }

    LocalManifold manifold;
    convex::collide_geometry_and_triangle(manifold, query.geometry, triangle, active_edges, settings.max_separation_distance, sat);
    if (manifold.count == 0) return false;

    SubShapeIdBuilder triangle_sub_shape_id;
    sub_shape::push_index(triangle_sub_shape_id, *query.sub_shape_id_b, triangle_index, data.triangle_count);
    convex::add_triangle_hit(*query.collector, settings, manifold, query.shape_a, query.sub_shape_id_a, triangle, triangle_sub_shape_id.value,
                             query.a_to_world, query.scale_a, 0);
    return collide_shape::should_early_out(*query.collector);
}

/** how far past the shape's bounds a cache's query reaches, so small motion keeps its triangles */
static constexpr float MESH_CACHE_MARGIN = 0.05f;

/** the cache's triangles: every one whose bounds meet `bounds`, by index, each keeping the axis it had */
static void refresh_mesh_cache(MeshContactCache &cache, const TriangleMeshShape::Data &data, const AABox &bounds) {
    // the new triangles go after the old, which they take their axes from, then down over them
    collections::Array<TriangleCache> &triangles = cache.triangles;
    const uint32_t old_count = triangles.length;

    const BvhNode *nodes = data.nodes;
    int32_t stack_nodes[STACK_SIZE];
    int32_t stack_size = 0;
    push_node(stack_nodes, stack_size, 0);
    while (stack_size > 0) {
        const int32_t node = stack_nodes[--stack_size];
        if (!bvh::node_intersects_box(nodes, node, bounds)) continue;
        if (bvh::node_is_leaf(nodes, node)) {
            const uint32_t tri_start = triangle_mesh_bvh::node_tri_start(nodes, node);
            const uint32_t tri_count = triangle_mesh_bvh::node_tri_count(nodes, node);
            for (uint32_t i = 0; i < tri_count; i++) triangles.push({tri_start + i, convex_manifold::create_sat_cache()});
        } else {
            push_node(stack_nodes, stack_size, bvh::node_right(nodes, node));
            push_node(stack_nodes, stack_size, bvh::node_left(node));
        }
    }

    TriangleCache *found = triangles.data + old_count;
    const uint32_t found_count = triangles.length - old_count;
    sort::insertion_sort(found, found + found_count, [](const TriangleCache &a, const TriangleCache &b) { return a.triangle_index < b.triangle_index; });

    uint32_t old_index = 0;
    for (uint32_t i = 0; i < found_count; i++) {
        while (old_index < old_count && triangles[old_index].triangle_index < found[i].triangle_index) old_index++;
        if (old_index < old_count && triangles[old_index].triangle_index == found[i].triangle_index) found[i].sat = triangles[old_index].sat;
    }
    for (uint32_t i = 0; i < found_count; i++) triangles[i] = found[i];
    triangles.length = found_count;
    cache.query_bounds = bounds;
    cache.valid = true;
}

/** a convex shape a and a mesh b: where each is in the other's space, and the bounds that pick the mesh's triangles */
struct ConvexMeshFrame {
    /** the mesh's unscaled space to a's, the mesh's scale folded in */
    Mat4f b_to_a;
    Mat4f a_to_world;
    AABox bounds_of_1;
    /** a's bounds in the mesh's unscaled space, for the bvh */
    AABox bounds_in_mesh;
    Vec3f scale_a;
    float scale_sign;
};

static void make_convex_mesh_frame(ConvexMeshFrame &frame, const CollideShapeSettings &settings, const Shape *shape_a,
                                   const Transform &transform_a, const Transform &transform_b) {
    const Vec3f scale_a = transform_a.scale;
    const Vec3f scale_b = transform_b.scale;

    // transform b (mesh) into a's (convex) local space for triangle tests
    const Quatf inverse_quat_a = quatf::conjugate(transform_a.quaternion);
    const Quatf transform_2_to_1_quat = quatf::multiply(inverse_quat_a, transform_b.quaternion);
    const Vec3f vector_ab = vec3f::subtract(transform_b.position, transform_a.position);
    const Vec3f transform_2_to_1_pos = vec3f::transform_quat(vector_ab, inverse_quat_a);

    // transform a into b's space for the bvh query
    const Quatf inverse_quat_b = quatf::conjugate(transform_b.quaternion);
    const Quatf quat_a_in_b = quatf::multiply(inverse_quat_b, transform_a.quaternion);
    const Vec3f position_difference = vec3f::subtract(transform_a.position, transform_b.position);
    const Vec3f pos_a_in_b = vec3f::transform_quat(position_difference, inverse_quat_b);

    const Vec3f max_separation_extents = vec3f::splat(settings.max_separation_distance);

    // shape a's bounds in its own local space
    frame.bounds_of_1 = aabox::expand_by_extents(aabox::scale(shape_a->aabb, scale_a), max_separation_extents);

    // shape a's bounds in shape b's space for bvh culling
    const Mat4f aabb_matrix = mat4f::from_rotation_translation_scale(quat_a_in_b, pos_a_in_b, scale_a);
    AABox bounds_of_1_in_space_of_2 = aabox::expand_by_extents(aabox::transform_mat4(shape_a->aabb, aabb_matrix), max_separation_extents);
    // the bvh is built in the mesh's unscaled local space
    frame.bounds_in_mesh = divide_box_by_scale(bounds_of_1_in_space_of_2, scale_b);

    // a to world (rotation + translation only, no scale)
    frame.a_to_world = mat4f::from_rotation_translation(transform_a.quaternion, transform_a.position);

    // b to a with the mesh scale folded in (scale first, then rotation and translation), so each vertex is one affine transform
    frame.b_to_a = mat4f::from_rotation_translation_scale(transform_2_to_1_quat, transform_2_to_1_pos, scale_b);

    // determine if mesh is inside-out
    frame.scale_sign = vec3f::is_scale_inside_out(scale_b) ? -1.0f : 1.0f;
    frame.scale_a = scale_a;
}

void collide_convex_vs_triangle_mesh(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                                     const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                     const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape_b).data;
    const BvhNode *nodes = data.nodes;

    if (data.node_count == 0) return;

    ConvexMeshFrame frame;
    make_convex_mesh_frame(frame, settings, shape_a, transform_a, transform_b);
    const AABox &bounds_of_1_in_space_of_2 = frame.bounds_in_mesh;

    static thread_local PolytopeScratch scratch;
    ConvexTriangleQuery query = {&collector, &settings, &data, shape_a, sub_shape_id_a.value, &sub_shape_id_b, {}, frame.bounds_of_1, frame.b_to_a,
                                 frame.a_to_world, frame.scale_a, vec3f::multiply(shape_a->center_of_mass, frame.scale_a), frame.scale_sign};
    if (!convex::get_convex_geometry(query.geometry, shape_a, frame.scale_a, scratch)) return;

    // query shape centre in b's space for the centre-to-centre distance ordering
    const Vec3f query_center = aabox::center(bounds_of_1_in_space_of_2);

    int32_t stack_nodes[STACK_SIZE];
    int32_t stack_size = 0;
    if (!bvh::node_intersects_box(nodes, 0, bounds_of_1_in_space_of_2)) return;
    push_node(stack_nodes, stack_size, 0);

    while (stack_size > 0) {
        const int32_t node = stack_nodes[--stack_size];

        if (bvh::node_is_leaf(nodes, node)) {
            const uint32_t tri_start = triangle_mesh_bvh::node_tri_start(nodes, node);
            const uint32_t tri_count = triangle_mesh_bvh::node_tri_count(nodes, node);
            for (uint32_t i = 0; i < tri_count; i++) {
                if (collide_convex_and_triangle(query, tri_start + i, nullptr)) return;
            }
        } else {
            const int32_t left = bvh::node_left(node);
            const int32_t right = bvh::node_right(nodes, node);

            const bool left_overlaps = bvh::node_intersects_box(nodes, left, bounds_of_1_in_space_of_2);
            const bool right_overlaps = bvh::node_intersects_box(nodes, right, bounds_of_1_in_space_of_2);
            if (!left_overlaps || !right_overlaps) {
                if (left_overlaps) push_node(stack_nodes, stack_size, left);
                if (right_overlaps) push_node(stack_nodes, stack_size, right);
                continue;
            }
            // Only overlapping siblings need a traversal order. Visit the nearer centre first.
            const float left_dist = vec3f::squared_distance(query_center, bvh::node_get_center(nodes, left));
            const float right_dist = vec3f::squared_distance(query_center, bvh::node_get_center(nodes, right));

            if (left_dist <= right_dist) {
                push_node(stack_nodes, stack_size, right);
                push_node(stack_nodes, stack_size, left);
            } else {
                push_node(stack_nodes, stack_size, left);
                push_node(stack_nodes, stack_size, right);
            }
        }
    }
}

/* collide pair */

namespace {

constexpr uint32_t MAX_FOUND_EDGES = 64;
constexpr uint32_t MAX_FOUND_VERTICES = 64;

/** the edges and vertices of the triangles that touch by their faces: a contact on one of them from the triangle beside is a ghost */
struct FoundFeatures {
    uint64_t edges[MAX_FOUND_EDGES];
    uint32_t edge_count;
    uint32_t vertices[MAX_FOUND_VERTICES];
    uint32_t vertex_count;
};

uint64_t edge_key(uint32_t vertex_1, uint32_t vertex_2) {
    const uint32_t low = vertex_1 < vertex_2 ? vertex_1 : vertex_2;
    const uint32_t high = vertex_1 < vertex_2 ? vertex_2 : vertex_1;
    return ((uint64_t)low << 32) | high;
}

/** whether the edge is new; a full set calls every edge new, which may leave a ghost */
bool add_edge(FoundFeatures &found, uint32_t vertex_1, uint32_t vertex_2) {
    const uint64_t key = edge_key(vertex_1, vertex_2);
    for (uint32_t i = 0; i < found.edge_count; i++) {
        if (found.edges[i] == key) return false;
    }
    if (found.edge_count == MAX_FOUND_EDGES) return true;
    found.edges[found.edge_count++] = key;
    return true;
}

bool has_edge(const FoundFeatures &found, uint32_t vertex_1, uint32_t vertex_2) {
    const uint64_t key = edge_key(vertex_1, vertex_2);
    for (uint32_t i = 0; i < found.edge_count; i++) {
        if (found.edges[i] == key) return true;
    }
    return false;
}

bool add_vertex(FoundFeatures &found, uint32_t vertex) {
    for (uint32_t i = 0; i < found.vertex_count; i++) {
        if (found.vertices[i] == vertex) return false;
    }
    if (found.vertex_count == MAX_FOUND_VERTICES) return true;
    found.vertices[found.vertex_count++] = vertex;
    return true;
}

struct AddedFeatures {
    bool edge[3];
    bool vertex[3];
};

AddedFeatures add_triangle(FoundFeatures &found, const PairTriangle &triangle) {
    AddedFeatures added;
    for (uint32_t k = 0; k < 3; k++) {
        added.edge[k] = add_edge(found, triangle.indices[k], triangle.indices[(k + 1) % 3]);
        added.vertex[k] = add_vertex(found, triangle.indices[k]);
    }
    return added;
}

/** a triangle contact that touches the triangle's face, or a hull face that leans on it or is sunk in it, stands as it is */
bool is_face_contact(const PairTriangle &triangle) {
    using Feature = convex_manifold::TriangleFeature;
    const Feature feature = (Feature)triangle.feature;
    if (feature == Feature::EDGE_1 || feature == Feature::EDGE_2 || feature == Feature::EDGE_3 || feature == Feature::VERTEX_1 ||
        feature == Feature::VERTEX_2 || feature == Feature::VERTEX_3) {
        return false;
    }
    if (feature != Feature::POLYTOPE_FACE) return true;
    return triangle.normal_cos > 0.5f || triangle.separation < -2.0f * convex_manifold::LINEAR_SLOP;
}

bool sphere_contact_is_new(const AddedFeatures &added, uint32_t feature) {
    using Feature = convex_manifold::TriangleFeature;
    switch ((Feature)feature) {
        case Feature::EDGE_1: return added.edge[0];
        case Feature::EDGE_2: return added.edge[1];
        case Feature::EDGE_3: return added.edge[2];
        case Feature::VERTEX_1: return added.vertex[0];
        case Feature::VERTEX_2: return added.vertex[1];
        case Feature::VERTEX_3: return added.vertex[2];
        default: return true;
    }
}

bool hidden_by_flat_edge(const FoundFeatures &found, const PairTriangle &triangle) {
    if (triangle.flat_edges == 0b111) return true;
    for (uint32_t k = 0; k < 3; k++) {
        if ((triangle.flat_edges & (1u << k)) != 0 && has_edge(found, triangle.indices[k], triangle.indices[(k + 1) % 3])) return true;
    }
    return false;
}

/**
 * the parts that make manifolds: those that touch a triangle's face, then the contacts on edges and vertices that no
 * triangle beside them already has by its face: a sphere's, nearest first, by the edge or vertex it touches, any other
 * shape's unless a flat edge of the triangle was found. the order is the triangles', the contacts left to the end
 */
void accept_parts(PairContext &context, bool sphere) {
    PairScratch &scratch = *context.scratch;
    scratch.accepted.length = 0;
    scratch.tentative.length = 0;
    if (!context.ghost_edges) {
        for (uint32_t i = 0; i < scratch.parts.length; i++) scratch.accepted.push(i);
        return;
    }

    FoundFeatures found;
    found.edge_count = 0;
    found.vertex_count = 0;
    for (uint32_t i = 0; i < scratch.parts.length; i++) {
        if (is_face_contact(scratch.triangles[i])) {
            add_triangle(found, scratch.triangles[i]);
            scratch.accepted.push(i);
        } else {
            scratch.tentative.push(i);
        }
    }

    if (sphere) {
        const PairTriangle *triangles = scratch.triangles.data;
        sort::insertion_sort(scratch.tentative.data, scratch.tentative.data + scratch.tentative.length,
                             [triangles](uint32_t a, uint32_t b) { return triangles[a].separation < triangles[b].separation; });
        for (uint32_t i = 0; i < scratch.tentative.length; i++) {
            const PairTriangle &triangle = scratch.triangles[scratch.tentative[i]];
            if (sphere_contact_is_new(add_triangle(found, triangle), triangle.feature)) scratch.accepted.push(scratch.tentative[i]);
        }
        return;
    }
    for (uint32_t i = 0; i < scratch.tentative.length; i++) {
        if (!hidden_by_flat_edge(found, scratch.triangles[scratch.tentative[i]])) scratch.accepted.push(scratch.tentative[i]);
    }
}

struct PairTriangleQuery {
    PairContext *context;
    const TriangleMeshShape::Data *data;
    const CollideShapeSettings *settings;
    const ConvexMeshFrame *frame;
    ConvexGeometry geometry;
    Vec3f center_a;
    SubShapeId convex_id;
    const SubShapeIdBuilder *mesh_id;
    bool mesh_is_a;
};

void collide_triangle(const PairTriangleQuery &query, uint32_t triangle_index, SatCache *sat) {
    const TriangleMeshShape::Data &data = *query.data;
    const ConvexMeshFrame &frame = *query.frame;
    PairScratch &scratch = *query.context->scratch;

    Vec3f a, b, c;
    triangle_mesh_data::get_triangle_vertices(a, b, c, data, triangle_index);
    a = vec3f::transform_mat4(a, frame.b_to_a);
    b = vec3f::transform_mat4(b, frame.b_to_a);
    c = vec3f::transform_mat4(c, frame.b_to_a);
    if (!aabox::intersects(aabox::from_triangle(a, b, c), frame.bounds_of_1)) return;

    const Vec3f normal = vec3f::scale(vec3f::cross(vec3f::subtract(b, a), vec3f::subtract(c, a)), frame.scale_sign);
    bool back_facing = vec3f::dot(normal, vec3f::subtract(a, query.center_a)) > 0.0f;
    if (back_facing && !query.settings->collide_with_backfaces) {
        Float3 corners[3], front_normal;
        vec3f::store(corners[0], a);
        vec3f::store(corners[1], b);
        vec3f::store(corners[2], c);
        vec3f::store(front_normal, vec3f::normalize(normal));
        if (query.geometry.kind != ConvexGeometry::Kind::POLYTOPE ||
            !convex_manifold::polytope_reaches_front_from_beside(*query.geometry.polytope, corners, front_normal)) {
            return;
        }
        back_facing = false;
    }
    const bool reversed = (frame.scale_sign < 0.0f) != back_facing;

    uint32_t indices[3];
    triangle_mesh_data::get_triangle_indices(indices, data, triangle_index);
    uint32_t flat_edges = ~triangle_mesh_data::get_active_edges(data, triangle_index) & 0b111;
    Float3 triangle[3];
    PairTriangle info;
    vec3f::store(triangle[0], a);
    info.indices[0] = indices[0];
    if (reversed) {
        vec3f::store(triangle[1], c);
        vec3f::store(triangle[2], b);
        info.indices[1] = indices[2];
        info.indices[2] = indices[1];
        flat_edges = (flat_edges & 0b010) | ((flat_edges & 0b001) << 2) | ((flat_edges & 0b100) >> 2);
    } else {
        vec3f::store(triangle[1], b);
        vec3f::store(triangle[2], c);
        info.indices[1] = indices[1];
        info.indices[2] = indices[2];
    }
    info.flat_edges = flat_edges;

    LocalManifold manifold;
    convex::collide_geometry_and_triangle(manifold, query.geometry, triangle, 0b111, query.settings->max_separation_distance, sat);
    if (manifold.count == 0) return;

    info.feature = (uint32_t)manifold.triangle_feature;
    info.separation = manifold.points[0].separation;
    for (uint32_t i = 1; i < manifold.count; i++) info.separation = scalar::min(info.separation, manifold.points[i].separation);
    const Vec3f local_triangle_normal = vec3f::normalize(
        vec3f::cross(vec3f::subtract(vec3f::load(triangle[1]), vec3f::load(triangle[0])), vec3f::subtract(vec3f::load(triangle[2]), vec3f::load(triangle[0]))));
    info.normal_cos = vec3f::dot(vec3f::load(manifold.normal), local_triangle_normal);

    SubShapeIdBuilder triangle_id;
    sub_shape::push_index(triangle_id, *query.mesh_id, triangle_index, data.triangle_count);
    PairPart part = pair::add_surface_part(*query.context, manifold, frame.a_to_world, !query.mesh_is_a, triangle_index);
    part.sub_shape_id_a = query.mesh_is_a ? triangle_id.value : query.convex_id;
    part.sub_shape_id_b = query.mesh_is_a ? query.convex_id : triangle_id.value;
    const Vec3f from_mesh = mat4f::multiply3x3_vec(frame.a_to_world, local_triangle_normal);
    vec3f::store(part.reference_normal, query.mesh_is_a ? from_mesh : vec3f::negate(from_mesh));
    scratch.parts.push(part);
    scratch.triangles.push(info);
}

}  // namespace

template <bool mesh_is_a>
void collide_pair_convex_vs_triangle_mesh(PairContext &context, const CollideShapeSettings &settings, const Shape *shape_a,
                                          const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, const Shape *shape_b,
                                          const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const Shape *convex = mesh_is_a ? shape_b : shape_a;
    const Shape *mesh = mesh_is_a ? shape_a : shape_b;
    const SubShapeIdBuilder &convex_id = mesh_is_a ? sub_shape_id_b : sub_shape_id_a;
    const SubShapeIdBuilder &mesh_id = mesh_is_a ? sub_shape_id_a : sub_shape_id_b;
    const Transform &convex_transform = mesh_is_a ? transform_b : transform_a;
    const Transform &mesh_transform = mesh_is_a ? transform_a : transform_b;
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(mesh).data;
    if (data.node_count == 0) return;

    ConvexMeshFrame frame;
    make_convex_mesh_frame(frame, settings, convex, convex_transform, mesh_transform);
    PairTriangleQuery query = {&context, &data, &settings, &frame, {}, vec3f::multiply(convex->center_of_mass, frame.scale_a),
                               convex_id.value, &mesh_id, mesh_is_a};
    if (!convex::get_convex_geometry(query.geometry, convex, frame.scale_a, context.polytopes[0])) return;

    MeshContactCache *cache = context.mesh_cache;
    if (cache == nullptr) {
        cache = context.mesh_walk;
        cache->triangles.length = 0;
        cache->valid = false;
        refresh_mesh_cache(*cache, data, frame.bounds_in_mesh);
    } else if (!cache->valid || cache->convex != convex || cache->mesh != mesh || !aabox::contains(cache->query_bounds, frame.bounds_in_mesh)) {
        cache->convex = convex;
        cache->mesh = mesh;
        refresh_mesh_cache(*cache, data, aabox::expand_by_margin(frame.bounds_in_mesh, MESH_CACHE_MARGIN));
    }

    PairScratch &scratch = *context.scratch;
    scratch.parts.length = 0;
    scratch.triangles.length = 0;
    for (uint32_t i = 0; i < cache->triangles.length; i++) {
        TriangleCache &triangle = cache->triangles[i];
        collide_triangle(query, triangle.triangle_index, &triangle.sat);
    }

    accept_parts(context, query.geometry.kind == ConvexGeometry::Kind::SPHERE);
    pair::add_parts(context, scratch.accepted.data, scratch.accepted.length);
    scratch.parts.length = 0;
    scratch.triangles.length = 0;
}

template void collide_pair_convex_vs_triangle_mesh<false>(PairContext &, const CollideShapeSettings &, const Shape *,
                                                          const SubShapeIdBuilder &, const Transform &, const Shape *,
                                                          const SubShapeIdBuilder &, const Transform &);
template void collide_pair_convex_vs_triangle_mesh<true>(PairContext &, const CollideShapeSettings &, const Shape *,
                                                         const SubShapeIdBuilder &, const Transform &, const Shape *,
                                                         const SubShapeIdBuilder &, const Transform &);

/* cast sphere vs triangle mesh */

/** what a sphere cast's hits share across one triangle walk */
struct CastSphereContext {
    CastShapeCollector *collector;
    const CastShapeSettings *settings;
    const Shape *sphere_shape;
    const TriangleMeshShape::Data *data;
    SubShapeId sub_shape_id_a;
    const SubShapeIdBuilder *sub_shape_id_b;
    /** the sphere's start in mesh-local space */
    Vec3f start;
    Mat4f mesh_to_world;
};

/**
 * adds a cast hit with active edge detection for sphere vs triangle mesh; the triangle, points and normal are relative to
 * the start, mesh-local
 */
static void cast_sphere_vs_triangle_mesh_add_hit(const CastSphereContext &context, Vec3f v0, Vec3f v1, Vec3f v2,
                                                 bool back_facing, Vec3f triangle_normal, uint32_t triangle_active_edges,
                                                 uint32_t triangle_index, float fraction, Vec3f contact_point_a,
                                                 Vec3f contact_point_b, Vec3f contact_normal) {
    const CastShapeSettings &settings = *context.settings;
    Vec3f final_contact_normal = contact_normal;

    if (settings.collide_only_with_active_edges && triangle_active_edges != 0b111) {
        // movement direction into mesh space
        const Vec3f movement = mat4f::multiply3x3_transposed_vec(context.mesh_to_world, settings.active_edge_movement_direction);

        // the triangle normal is flipped as the contact normal points towards the triangle instead of away
        const Vec3f triangle_normal_for_fix = back_facing ? triangle_normal : vec3f::negate(triangle_normal);

        final_contact_normal = active_edges::fix_normal(v0, v1, v2, triangle_normal_for_fix, triangle_active_edges, contact_point_b,
                                                        contact_normal, movement);
    }

    // transform to world space
    CastShapeHit hit = cast_shape::create_hit();
    Vec3f local_point = vec3f::add(context.start, contact_point_a);
    hit.point_a = vec3f::transform_mat4(local_point, context.mesh_to_world);
    local_point = vec3f::add(context.start, contact_point_b);
    hit.point_b = vec3f::transform_mat4(local_point, context.mesh_to_world);

    // the contact normal points from the sphere towards the triangle, a to b: the penetration axis, and the normal its
    // negated unit as every other cast reports
    hit.penetration_axis = mat4f::multiply3x3_vec(context.mesh_to_world, final_contact_normal);
    hit.normal = vec3f::normalize(hit.penetration_axis);
    hit.normal = vec3f::negate(hit.normal);

    SubShapeIdBuilder triangle_sub_shape_id;
    sub_shape::push_index(triangle_sub_shape_id, *context.sub_shape_id_b, triangle_index, context.data->triangle_count);

    hit.status = CastShapeStatus::COLLIDING;
    hit.fraction = fraction;
    hit.penetration_depth = vec3f::distance(hit.point_a, hit.point_b);
    hit.sub_shape_id_a = context.sub_shape_id_a;
    hit.sub_shape_id_b = triangle_sub_shape_id.value;
    hit.body_id_b = context.collector->body_id_b;
    face::clear(hit.face_a);  // sphere has no face
    face::clear(hit.face_b);  // don't collect faces for swept tests

    cast_shape::add_hit(*context.collector, hit);
}

void cast_sphere_vs_triangle_mesh(CastShapeCollector &collector, const CastShapeSettings &settings,
                                  const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                  Vec3f displacement_a, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                                  const Transform &transform_b) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape_b).data;
    const BvhNode *nodes = data.nodes;

    if (data.node_count == 0) return;

    // scaled sphere radius (assuming uniform scale)
    const float sphere_radius = scalar::abs(vec3f::x(transform_a.scale)) * shapes::as<SphereShape>(shape_a).radius + settings.extra_radius;

    const Vec3f scale_b = transform_b.scale;

    CastSphereContext context;
    context.collector = &collector;
    context.settings = &settings;
    context.sphere_shape = shape_a;
    context.data = &data;
    context.sub_shape_id_a = sub_shape_id_a.value;
    context.sub_shape_id_b = &sub_shape_id_b;

    // the mesh's world transform, held for the whole cast; its inverse rotation is the transpose
    context.mesh_to_world = mat4f::from_rotation_translation(transform_b.quaternion, transform_b.position);

    // sphere start and displacement into mesh-local
    const Vec3f start_offset = vec3f::subtract(transform_a.position, transform_b.position);
    context.start = mat4f::multiply3x3_transposed_vec(context.mesh_to_world, start_offset);
    const Vec3f start = context.start;

    const Vec3f direction = mat4f::multiply3x3_transposed_vec(context.mesh_to_world, displacement_a);

    // detect inside-out scaling
    const float scale_sign = vec3f::is_scale_inside_out(scale_b) ? -1.0f : 1.0f;

    // ordered front-to-back traversal (matches cast_convex_vs_triangle_mesh): ray from the sphere
    // start along the normalized displacement, in the unscaled space the bvh is built in, node
    // bounds expanded by the sphere radius; the sweep itself stays in scaled mesh space below
    Rayf walk_ray;
    walk_ray.origin = vec3f::divide(start, scale_b);
    const Vec3f walk_displacement = vec3f::divide(direction, scale_b);
    walk_ray.length = vec3f::length(walk_displacement);
    const float inv_ray_length = walk_ray.length > 1e-10f ? 1.0f / walk_ray.length : 0.0f;
    walk_ray.direction = vec3f::scale(walk_displacement, inv_ray_length);
    const Vec3f walk_radius = vec3f::divide(vec3f::splat(sphere_radius), vec3f::abs(scale_b));

    ClosestPointOnTriangleResult closest_point = triangle::create_closest_point_on_triangle_result();

    int32_t stack_nodes[STACK_SIZE];
    float stack_dist[STACK_SIZE];
    int32_t stack_size = 0;
    push_node(stack_nodes, stack_dist, stack_size, 0, 0.0f);  // root always visited

    while (stack_size > 0) {
        stack_size--;
        const int32_t node = stack_nodes[stack_size];
        const float node_distance = stack_dist[stack_size];

        // early out: if fraction to this node >= closest hit, skip it
        if (node_distance >= scalar::max(scalar::FLOAT_MIN_NORMAL, collector.early_out_fraction)) continue;

        if (bvh::node_is_leaf(nodes, node)) {
            // leaf node: test triangles
            const uint32_t tri_start = triangle_mesh_bvh::node_tri_start(nodes, node);
            const uint32_t tri_count = triangle_mesh_bvh::node_tri_count(nodes, node);

            for (uint32_t i = 0; i < tri_count; i++) {
                if (collector.early_out_fraction <= -collector::UNBOUNDED) return;

                const uint32_t triangle_index = tri_start + i;

                // scaled triangle vertices, relative to the sweep start
                Vec3f rv0, rv1, rv2;
                triangle_mesh_data::get_triangle_vertices(rv0, rv1, rv2, data, triangle_index);
                rv0 = vec3f::multiply(rv0, scale_b);
                rv1 = vec3f::multiply(rv1, scale_b);
                rv2 = vec3f::multiply(rv2, scale_b);
                rv0 = vec3f::subtract(rv0, start);
                rv1 = vec3f::subtract(rv1, start);
                rv2 = vec3f::subtract(rv2, start);

                // triangle normal
                Vec3f edge1 = vec3f::subtract(rv1, rv0);
                Vec3f edge2 = vec3f::subtract(rv2, rv0);
                Vec3f triangle_normal = vec3f::cross(edge1, edge2);
                const float triangle_normal_len = vec3f::length(triangle_normal);

                if (triangle_normal_len == 0.0f) continue;  // degenerate triangle

                triangle_normal = vec3f::scale(triangle_normal, scale_sign / triangle_normal_len);

                // backface check
                const float normal_dot_direction = vec3f::dot(triangle_normal, direction);
                const bool back_facing = normal_dot_direction > 0.0f;
                if (!settings.collide_with_backfaces_triangles && back_facing) continue;

                const uint32_t triangle_active_edges = triangle_mesh_data::get_active_edges(data, triangle_index);

                // case 1: already penetrating at t=0
                if (scalar::abs(vec3f::dot(rv0, triangle_normal)) <= sphere_radius) {
                    triangle::get_closest_point_on_triangle(closest_point, rv0, rv1, rv2);
                    const Vec3f q = closest_point.point;
                    const float q_len_sq = closest_point.distance_sq;

                    if (q_len_sq <= sphere_radius * sphere_radius) {
                        const float q_len = scalar::sqrt(q_len_sq);
                        const float penetration_depth = sphere_radius - q_len;

                        if (-penetration_depth >= collector.early_out_fraction) continue;

                        Vec3f contact_normal = vec3f::make(0.0f, 1.0f, 0.0f);
                        if (q_len > 0.0f) (contact_normal = vec3f::scale(q, 1.0f / q_len));
                        const Vec3f contact_point_a = vec3f::scale_and_add(q, contact_normal, penetration_depth);
                        const Vec3f contact_point_b = q;

                        cast_sphere_vs_triangle_mesh_add_hit(context, rv0, rv1, rv2, back_facing, triangle_normal, triangle_active_edges, triangle_index, 0.0f,
                                                             contact_point_a, contact_point_b, contact_normal);
                        continue;
                    }
                }

                // case 2: plane intersection test
                const float abs_normal_dot_direction = scalar::abs(normal_dot_direction);
                if (abs_normal_dot_direction > 1e-6f) {
                    // the point on the sphere that hits the plane first
                    const Vec3f d = vec3f::scale(triangle_normal, scalar::sign(normal_dot_direction) * sphere_radius);

                    const Vec3f plane_intersection_temp = vec3f::subtract(rv0, d);
                    const float plane_intersection = vec3f::dot(plane_intersection_temp, triangle_normal) / normal_dot_direction;

                    // check if hit is within sweep range
                    if (plane_intersection * abs_normal_dot_direction >= -sphere_radius && plane_intersection < collector.early_out_fraction &&
                        plane_intersection >= 0.0f) {
                        // contact point on plane
                        Vec3f p = vec3f::scale_and_add(d, direction, plane_intersection);

                        // check if this is an interior point
                        const Vec3f v0_rel = vec3f::subtract(rv0, p);
                        const Vec3f v1_rel = vec3f::subtract(rv1, p);
                        const Vec3f v2_rel = vec3f::subtract(rv2, p);
                        BarycentricCoordinatesResult barycentric = closest_points::create_barycentric_coordinates_result();
                        closest_points::compute_barycentric_coordinates_3d(barycentric, v0_rel, v1_rel, v2_rel, 1e-10f);
                        if (barycentric.is_valid && barycentric.u >= 0.0f && barycentric.v >= 0.0f && barycentric.w >= 0.0f) {
                            // interior hit, all edges active
                            const Vec3f contact_normal = back_facing ? triangle_normal : vec3f::negate(triangle_normal);
                            cast_sphere_vs_triangle_mesh_add_hit(context, rv0, rv1, rv2, back_facing, triangle_normal, 0b111, triangle_index,
                                                                 plane_intersection, p, p, contact_normal);
                            continue;
                        }
                    }
                }

                // case 3: edge and vertex tests
                float fraction = scalar::INF;

                // test 3 edges (swept sphere vs cylinder)
                fraction = scalar::min(fraction, sphere_triangle::ray_cylinder(direction, rv0, rv1, sphere_radius));
                fraction = scalar::min(fraction, sphere_triangle::ray_cylinder(direction, rv1, rv2, sphere_radius));
                fraction = scalar::min(fraction, sphere_triangle::ray_cylinder(direction, rv2, rv0, sphere_radius));

                // test 3 vertices (swept sphere vs sphere)
                fraction = scalar::min(fraction, sphere_triangle::ray_sphere_from_origin(direction, rv0, sphere_radius));
                fraction = scalar::min(fraction, sphere_triangle::ray_sphere_from_origin(direction, rv1, sphere_radius));
                fraction = scalar::min(fraction, sphere_triangle::ray_sphere_from_origin(direction, rv2, sphere_radius));

                // check if we have a valid hit
                if (fraction >= 0.0f && fraction < collector.early_out_fraction) {
                    // sphere center at collision point
                    Vec3f p = vec3f::scale(direction, fraction);

                    // closest point on triangle
                    const Vec3f v0_relative_to_hit = vec3f::subtract(rv0, p);
                    const Vec3f v1_relative_to_hit = vec3f::subtract(rv1, p);
                    const Vec3f v2_relative_to_hit = vec3f::subtract(rv2, p);
                    triangle::get_closest_point_on_triangle(closest_point, v0_relative_to_hit, v1_relative_to_hit, v2_relative_to_hit);

                    // the distance between p and the triangle should be the radius, but floating point accuracy can put p on the
                    // plane with q zero, so fall back to the normal the triangle is hit along
                    const Vec3f q = closest_point.point;
                    Vec3f contact_normal, contact_point_ab;
                    const float q_len_sq = vec3f::squared_length(q);
                    if (q_len_sq > scalar::FLOAT_MIN_NORMAL) (contact_normal = vec3f::scale(q, 1.0f / scalar::sqrt(q_len_sq)));
                    else if (back_facing) contact_normal = triangle_normal;
                    else (contact_normal = vec3f::negate(triangle_normal));
                    contact_point_ab = vec3f::add(p, q);

                    cast_sphere_vs_triangle_mesh_add_hit(context, rv0, rv1, rv2, back_facing, triangle_normal, triangle_active_edges, triangle_index, fraction,
                                                         contact_point_ab, contact_point_ab, contact_normal);
                }
            }
        } else {
            // internal node: distance-order both children along the cast ray, node bounds expanded by the sphere radius
            const int32_t left = bvh::node_left(node);
            const int32_t right = bvh::node_right(nodes, node);

            const float left_dist = cast_utils::ray_distance_to_box3(walk_ray, aabox::expand_by_extents(aabox::load(nodes[left].bounds), walk_radius));
            const float right_dist = cast_utils::ray_distance_to_box3(walk_ray, aabox::expand_by_extents(aabox::load(nodes[right].bounds), walk_radius));

            // floored at FLT_MIN so nodes the cast starts inside survive a hit at fraction 0
            const float positive_early_out = scalar::max(scalar::FLOAT_MIN_NORMAL, collector.early_out_fraction);

            // push farther child first (so closer child is on top of stack), lifo traversal
            if (left_dist <= right_dist) {
                if (right_dist < positive_early_out) push_node(stack_nodes, stack_dist, stack_size, right, right_dist);
                if (left_dist < positive_early_out) push_node(stack_nodes, stack_dist, stack_size, left, left_dist);
            } else {
                if (left_dist < positive_early_out) push_node(stack_nodes, stack_dist, stack_size, left, left_dist);
                if (right_dist < positive_early_out) push_node(stack_nodes, stack_dist, stack_size, right, right_dist);
            }
        }
    }
}

ShapeDef def() {
    ShapeDef shape_def = {};
    shape_def.type = ShapeType::TRIANGLE_MESH;
    shape_def.destroy = destroy;
    shape_def.compute_mass_properties = compute_mass_properties;
    shape_def.get_surface_normal = get_surface_normal;
    shape_def.get_supporting_face = get_supporting_face;
    shape_def.get_material = get_material;
    shape_def.cast_ray = cast_ray_vs_triangle_mesh;
    shape_def.collide_point = collide_point_vs_triangle_mesh;
    return shapes::define_shape(shape_def);
}

}  // namespace triangle_mesh

TUMBLE_NAMESPACE_END
