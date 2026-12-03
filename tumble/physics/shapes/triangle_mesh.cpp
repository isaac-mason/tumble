#include "tumble/physics/shapes/triangle_mesh.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/transform.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/active_edges.h"
#include "tumble/physics/collision/cast_utils.h"
#include "tumble/physics/shapes/container.h"
#include "tumble/physics/shapes/convex.h"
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

/* cast shape */

void cast_convex_vs_triangle_mesh(CastShapeCollector &collector, const CastShapeSettings &settings,
                                  const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                  Vec3f displacement_a, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                                  const Transform &transform_b) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape_b).data;
    const BvhNode *nodes = data.nodes;

    if (data.node_count == 0) return;

    container::CastFrame frame;
    container::make_cast_frame(frame, settings, shape_a, sub_shape_id_a, transform_a, displacement_a, transform_b);
    const Rayf &walk_ray = frame.walk_ray;
    const Vec3f half_extents = frame.half_extents;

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

                Vec3f a, b, c;
                triangle_mesh_data::get_triangle_vertices(a, b, c, data, triangle_index);
                SubShapeIdBuilder triangle_sub_shape_id;
                sub_shape::push_index(triangle_sub_shape_id, sub_shape_id_b, triangle_index, data.triangle_count);
                container::cast_triangle(collector, frame, a, b, c, triangle_mesh_data::get_active_edges(data, triangle_index), triangle_sub_shape_id.value);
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
    container::LeafFrame frame;
    Vec3f center_a;
};

/** the triangle against the convex shape, a hit added when they touch; whether the collector is done */
static bool collide_convex_and_triangle(const ConvexTriangleQuery &query, uint32_t triangle_index) {
    const TriangleMeshShape::Data &data = *query.data;

    Vec3f a, b, c;
    triangle_mesh_data::get_triangle_vertices(a, b, c, data, triangle_index);
    container::OrientedTriangle oriented;
    if (!container::orient_triangle(oriented, query.frame, query.geometry, query.center_a, *query.settings, a, b, c,
                                    triangle_mesh_data::get_active_edges(data, triangle_index))) {
        return false;
    }

    LocalManifold manifold;
    convex::collide_geometry_and_triangle(manifold, query.geometry, oriented.corners, oriented.active_edges, query.settings->max_separation_distance, nullptr);
    if (manifold.count == 0) return false;

    SubShapeIdBuilder triangle_sub_shape_id;
    sub_shape::push_index(triangle_sub_shape_id, *query.sub_shape_id_b, triangle_index, data.triangle_count);
    convex::add_triangle_hit(*query.collector, *query.settings, manifold, query.shape_a, query.sub_shape_id_a, oriented.corners, triangle_sub_shape_id.value,
                             query.frame.shape_to_world, query.frame.shape_scale, 0);
    return collide_shape::should_early_out(*query.collector);
}

void collide_convex_vs_triangle_mesh(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                                     const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                     const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape_b).data;
    const BvhNode *nodes = data.nodes;

    if (data.node_count == 0) return;

    static thread_local PolytopeScratch scratch;
    ConvexTriangleQuery query = {&collector, &settings, &data, shape_a, sub_shape_id_a.value, &sub_shape_id_b, {}, {}, vec3f::zero()};
    container::make_frame(query.frame, settings, shape_a, transform_a, transform_b);
    query.center_a = vec3f::multiply(shape_a->center_of_mass, query.frame.shape_scale);
    if (!convex::get_convex_geometry(query.geometry, shape_a, query.frame.shape_scale, scratch)) return;
    const AABox &query_bounds = query.frame.container_bounds;

    // query shape centre in b's space for the centre-to-centre distance ordering
    const Vec3f query_center = aabox::center(query_bounds);

    int32_t stack_nodes[STACK_SIZE];
    int32_t stack_size = 0;
    if (!bvh::node_intersects_box(nodes, 0, query_bounds)) return;
    push_node(stack_nodes, stack_size, 0);

    while (stack_size > 0) {
        const int32_t node = stack_nodes[--stack_size];

        if (bvh::node_is_leaf(nodes, node)) {
            const uint32_t tri_start = triangle_mesh_bvh::node_tri_start(nodes, node);
            const uint32_t tri_count = triangle_mesh_bvh::node_tri_count(nodes, node);
            for (uint32_t i = 0; i < tri_count; i++) {
                if (collide_convex_and_triangle(query, tri_start + i)) return;
            }
        } else {
            const int32_t left = bvh::node_left(node);
            const int32_t right = bvh::node_right(nodes, node);

            const bool left_overlaps = bvh::node_intersects_box(nodes, left, query_bounds);
            const bool right_overlaps = bvh::node_intersects_box(nodes, right, query_bounds);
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

/* leaves */

static void make_leaf(ShapeLeaf &leaf, const TriangleMeshShape::Data &data, uint32_t triangle_index) {
    leaf.kind = ShapeLeaf::Kind::TRIANGLE;
    leaf.index = triangle_index;
    leaf.count = data.triangle_count;
    Vec3f a, b, c;
    triangle_mesh_data::get_triangle_vertices(a, b, c, data, triangle_index);
    vec3f::store(leaf.corners[0], a);
    vec3f::store(leaf.corners[1], b);
    vec3f::store(leaf.corners[2], c);
    leaf.active_edges = triangle_mesh_data::get_active_edges(data, triangle_index);
}

/** every triangle of a node the box meets, from the bvh, as `visit` takes it */
template <typename Visit>
static void walk_triangles(const TriangleMeshShape::Data &data, const AABox &bounds, Visit visit) {
    if (data.node_count == 0) return;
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
            for (uint32_t i = 0; i < tri_count; i++) {
                if (!visit(tri_start + i)) return;
            }
        } else {
            push_node(stack_nodes, stack_size, bvh::node_right(nodes, node));
            push_node(stack_nodes, stack_size, bvh::node_left(node));
        }
    }
}

static void for_each_leaf(const Shape *shape, const AABox &bounds, LeafVisitor visit, void *context) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape).data;
    walk_triangles(data, bounds, [&](uint32_t index) {
        ShapeLeaf leaf;
        make_leaf(leaf, data, index);
        return visit(context, leaf);
    });
}

static void for_each_leaf_index(const Shape *shape, const AABox &bounds, LeafIndexVisitor visit, void *context) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape).data;
    walk_triangles(data, bounds, [&](uint32_t index) { return visit(context, index, ShapeLeaf::Kind::TRIANGLE); });
}

static bool get_leaf(ShapeLeaf &out, const Shape *shape, uint32_t index) {
    const TriangleMeshShape::Data &data = *shapes::as<TriangleMeshShape>(shape).data;
    if (index >= data.triangle_count) return false;
    make_leaf(out, data, index);
    return true;
}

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
    shape_def.for_each_leaf = for_each_leaf;
    shape_def.for_each_leaf_index = for_each_leaf_index;
    shape_def.get_leaf = get_leaf;
    shape_def.cast_ray = cast_ray_vs_triangle_mesh;
    shape_def.collide_point = collide_point_vs_triangle_mesh;
    return shapes::define_shape(shape_def);
}

}  // namespace triangle_mesh

TUMBLE_NAMESPACE_END
