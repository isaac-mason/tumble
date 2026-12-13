#include "tumble/physics/shapes/static_compound.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/cast_utils.h"
#include "tumble/physics/shapes/child_walk.h"
#include "tumble/util/alloc.h"
#include "tumble/util/assert.h"
#include "tumble/util/mem.h"

TUMBLE_NAMESPACE_BEGIN

namespace static_compound {

using static_compound_bvh::STACK_SIZE;

Shape *create(const StaticCompoundShapeSettings &settings) {
    StaticCompoundShape::Data *data = util::create<StaticCompoundShape::Data>();
    data->bvh_settings.max_leaf_children = settings.bvh_max_leaf_children;
    data->children.reserve(settings.num_children);
    for (uint32_t i = 0; i < settings.num_children; i++) data->children.push(compound::held_child(settings.children[i]));

    StaticCompoundShape *shape = shapes::allocate<StaticCompoundShape>();
    shape->data = data;
    shape->material_id = -1;
    update(shape);
    return shape;
}

static void destroy(Shape *shape) {
    util::destroy(shapes::as<StaticCompoundShape>(shape).data);
    shapes::release<StaticCompoundShape>(shape);
}

void update(Shape *shape) {
    StaticCompoundShape::Data &data = *shapes::as<StaticCompoundShape>(shape).data;

    // rebuild the bvh (reorders the children)
    static_compound_bvh::build(data.bvh, data.children, data.bvh_settings);

    // recompute derived properties
    compound::update(shape);
}

/* cast ray */

void cast_ray(CastRayCollector &collector, const CastRaySettings &settings, const Rayf &ray, const Shape *shape,
              const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    const StaticCompoundShape::Data &data = *shapes::as<StaticCompoundShape>(shape).data;
    const BvhNode *nodes = data.bvh.data;
    if (data.bvh.length == 0) return;

    // ray from world space into the compound's local space
    Quatf inv_quat = quatf::conjugate(transform.quaternion);
    Vec3f local_ray_origin = vec3f::subtract(ray.origin, transform.position);
    local_ray_origin = vec3f::transform_quat(local_ray_origin, inv_quat);
    const Vec3f local_ray_direction = vec3f::transform_quat(ray.direction, inv_quat);

    // walk the bvh in the compound's unscaled local space; the entry fractions are unchanged by it
    const Vec3f local_origin = vec3f::divide(local_ray_origin, transform.scale);
    const Vec3f local_direction = vec3f::divide(local_ray_direction, transform.scale);

    // reciprocals of the local displacement, once per query, for the fraction-space slab tests
    const Vec3f inv_displacement = vec3f::make(cast_utils::safe_reciprocal(vec3f::x(local_direction) * ray.length),
                                    cast_utils::safe_reciprocal(vec3f::y(local_direction) * ray.length),
                                    cast_utils::safe_reciprocal(vec3f::z(local_direction) * ray.length));

    // the collector's early-out fraction, held in a local and refreshed after each child cast
    float early_out = collector.early_out_fraction;

    int32_t stack_nodes[STACK_SIZE];
    float stack_dist[STACK_SIZE];
    uint32_t stack_size = 0;
    stack_nodes[stack_size] = 0;
    stack_dist[stack_size] = -scalar::INF;  // root always visited
    stack_size++;

    while (stack_size > 0) {
        stack_size--;
        const int32_t node = stack_nodes[stack_size];
        const float node_distance = stack_dist[stack_size];

        // a node is only ever pushed with a finite entry fraction, so it needs no re-test of its bounds here
        if (node_distance >= early_out) continue;

        if (bvh::node_is_leaf(nodes, node)) {
            const uint32_t child_start = static_compound_bvh::node_child_start(nodes, node);
            const uint32_t child_count = static_compound_bvh::node_child_count(nodes, node);

            for (uint32_t i = 0; i < child_count; i++) {
                // an any-hit collector drops its early-out to zero: nothing further can qualify
                if (early_out <= 0.0f) break;

                const uint32_t child_index = child_start + i;
                const CompoundShape::Child &child = data.children[child_index];

                SubShapeIdBuilder child_sub_shape_id;
                sub_shape::push_index(child_sub_shape_id, sub_shape_id, child_index, data.children.length);

                // the children are placed in world space, so they get the world ray
                Transform child_world;
                compound::child_transform(child_world, transform, child);

                shapes::def_of(child.shape).cast_ray(collector, settings, ray, child.shape, child_sub_shape_id, child_world);

                early_out = collector.early_out_fraction;
            }
        } else {
            // internal node: push the farther child first so the closer is popped first
            const int32_t left = bvh::node_left(node);
            const int32_t right = bvh::node_right(nodes, node);

            const float left_dist = cast_utils::ray_fraction_to_box3(local_origin, inv_displacement, aabox::load(nodes[left].bounds));
            const float right_dist = cast_utils::ray_fraction_to_box3(local_origin, inv_displacement, aabox::load(nodes[right].bounds));

            TUMBLE_ASSERT(stack_size + 2 <= STACK_SIZE);
            const int32_t near = left_dist <= right_dist ? left : right;
            const int32_t far = left_dist <= right_dist ? right : left;
            const float near_dist = left_dist <= right_dist ? left_dist : right_dist;
            const float far_dist = left_dist <= right_dist ? right_dist : left_dist;
            if (far_dist < early_out) {
                stack_nodes[stack_size] = far;
                stack_dist[stack_size] = far_dist;
                stack_size++;
            }
            if (near_dist < early_out) {
                stack_nodes[stack_size] = near;
                stack_dist[stack_size] = near_dist;
                stack_size++;
            }
        }
    }
}

/* collide point */

void collide_point(CollidePointCollector &collector, const CollidePointSettings &settings, Vec3f point,
                   const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const StaticCompoundShape::Data &data = *shapes::as<StaticCompoundShape>(shape_b).data;
    const BvhNode *nodes = data.bvh.data;
    if (data.bvh.length == 0) return;

    // point into the compound's local space for the bvh walk: inverse(quaternion) * (point - position)
    const Quatf inv_quat_b = quatf::conjugate(transform_b.quaternion);
    Vec3f local_point = vec3f::subtract(point, transform_b.position);
    local_point = vec3f::transform_quat(local_point, inv_quat_b);
    // the bvh is in the compound's unscaled local space
    local_point = vec3f::divide(local_point, transform_b.scale);
    const AABox point_box = {local_point, local_point};

    int32_t stack_nodes[STACK_SIZE];
    uint32_t stack_size = 0;
    stack_nodes[stack_size++] = 0;

    while (stack_size > 0) {
        if (collide_point::should_early_out(collector)) break;

        const int32_t node = stack_nodes[--stack_size];

        if (!bvh::node_intersects_box(nodes, node, point_box)) continue;

        if (bvh::node_is_leaf(nodes, node)) {
            const uint32_t child_start = static_compound_bvh::node_child_start(nodes, node);
            const uint32_t child_count = static_compound_bvh::node_child_count(nodes, node);

            for (uint32_t i = 0; i < child_count; i++) {
                if (collide_point::should_early_out(collector)) break;

                const uint32_t child_index = child_start + i;
                const CompoundShape::Child &child = data.children[child_index];

                SubShapeIdBuilder child_sub_shape_id;
                sub_shape::push_index(child_sub_shape_id, sub_shape_id_b, child_index, data.children.length);

                Transform child_world;
                compound::child_transform(child_world, transform_b, child);

                shapes::def_of(child.shape).collide_point(collector, settings, point, child.shape, child_sub_shape_id, child_world);
            }
        } else {
            // internal node: push both children
            TUMBLE_ASSERT(stack_size + 2 <= STACK_SIZE);
            stack_nodes[stack_size++] = bvh::node_left(node);
            stack_nodes[stack_size++] = bvh::node_right(nodes, node);
        }
    }
}

void for_each_leaf(const Shape *shape, const AABox &bounds, LeafVisitor visit, void *context) {
    const StaticCompoundShape::Data &data = *shapes::as<StaticCompoundShape>(shape).data;
    if (data.bvh.length == 0) return;
    const BvhNode *nodes = data.bvh.data;
    int32_t stack[STACK_SIZE];
    uint32_t size = 0;
    stack[size++] = 0;
    while (size > 0) {
        const int32_t node = stack[--size];
        if (!bvh::node_intersects_box(nodes, node, bounds)) continue;
        if (bvh::node_is_leaf(nodes, node)) {
            const uint32_t start = static_compound_bvh::node_child_start(nodes, node);
            const uint32_t count = static_compound_bvh::node_child_count(nodes, node);
            for (uint32_t i = start; i < start + count; i++) {
                ShapeLeaf leaf = {};
                compound::make_leaf(leaf, data.children[i], i, data.children.length);
                if (!visit(context, leaf)) return;
            }
        } else {
            TUMBLE_ASSERT(size + 2 <= STACK_SIZE);
            stack[size++] = bvh::node_left(node);
            stack[size++] = bvh::node_right(nodes, node);
        }
    }
}

void collide_static_compound_vs_shape(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                                      const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a,
                                      const Transform &transform_a, const Shape *shape_b,
                                      const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    compound::collide_compound_vs_shape(collector, settings, shape_a, sub_shape_id_a, transform_a, shape_b, sub_shape_id_b, transform_b);
}

void collide_shape_vs_static_compound(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                                      const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a,
                                      const Transform &transform_a, const Shape *shape_b,
                                      const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    compound::collide_shape_vs_compound(collector, settings, shape_a, sub_shape_id_a, transform_a, shape_b, sub_shape_id_b, transform_b);
}

void cast_static_compound_vs_shape(CastShapeCollector &collector, const CastShapeSettings &settings,
                                   const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                   Vec3f displacement_a, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                                   const Transform &transform_b) {
    compound::cast_compound_vs_shape(collector, settings, shape_a, sub_shape_id_a, transform_a, displacement_a, shape_b, sub_shape_id_b, transform_b);
}

/** the child's aabb in the compound's local space, through its rotation and position */
static AABox calculate_child_aabb(const CompoundShape::Child &child) {
    const Mat4f matrix = mat4f::from_rotation_translation(quatf::load(child.quaternion), vec3f::load(child.position));
    return aabox::transform_mat4(child.shape->aabb, matrix);
}

void cast_shape_vs_static_compound(CastShapeCollector &collector, const CastShapeSettings &settings,
                                   const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                   Vec3f displacement_a, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                                   const Transform &transform_b) {
    const StaticCompoundShape::Data &data = *shapes::as<StaticCompoundShape>(shape_b).data;
    const BvhNode *nodes = data.bvh.data;

    // early out if there are no children
    if (data.bvh.length == 0) return;

    const container::ChildWalk walk{shape_a, sub_shape_id_a, transform_a, sub_shape_id_b, transform_b, false};
    const Vec3f displacement_in_b = vec3f::divide(vec3f::transform_quat(displacement_a, quatf::conjugate(transform_b.quaternion)), transform_b.scale);
    const AABox swept_aabb = walk.bounds(0.0f);

    // a ray from the base aabb's centre along the normalised displacement
    Rayf ray;
    ray.origin = aabox::center(swept_aabb);
    ray.length = vec3f::length(displacement_in_b);
    const float inv_ray_length = ray.length > 1e-10f ? 1.0f / ray.length : 0.0f;
    ray.direction = vec3f::scale(displacement_in_b, inv_ray_length);

    // half extents of the base aabb and the extra convex radius, which every bound the ray is tested against grows by
    const Vec3f half_extents =
        vec3f::add(aabox::extents(swept_aabb), vec3f::divide(vec3f::splat(settings.extra_radius), vec3f::abs(transform_b.scale)));

    int32_t stack_nodes[STACK_SIZE];
    float stack_dist[STACK_SIZE];
    uint32_t stack_size = 0;
    stack_nodes[stack_size] = 0;
    stack_dist[stack_size] = 0.0f;  // root always visited
    stack_size++;

    while (stack_size > 0) {
        stack_size--;
        const int32_t node = stack_nodes[stack_size];
        const float node_distance = stack_dist[stack_size];

        // early out: if fraction to this node >= closest hit, skip it
        if (node_distance >= scalar::max(scalar::FLOAT_MIN_NORMAL, collector.early_out_fraction)) continue;

        if (bvh::node_is_leaf(nodes, node)) {
            const uint32_t child_start = static_compound_bvh::node_child_start(nodes, node);
            const uint32_t child_count = static_compound_bvh::node_child_count(nodes, node);

            for (uint32_t i = 0; i < child_count; i++) {
                const uint32_t child_index = child_start + i;
                const CompoundShape::Child &child = data.children[child_index];

                // early out: ray x child bounds expanded by the half extents
                if (!cast_utils::ray_hits_box3(ray, aabox::expand_by_extents(calculate_child_aabb(child), half_extents))) continue;

                // stop once the collector wants no more hits
                if (collector.early_out_fraction <= -collector::UNBOUNDED) return;

                walk.cast(collector, settings, displacement_a, child, child_index, data.children.length);
            }
        } else {
            // internal node: the distances along the ray to both children's expanded bounds, nearest popped first
            const int32_t left = bvh::node_left(node);
            const int32_t right = bvh::node_right(nodes, node);

            const float left_dist = cast_utils::ray_distance_to_box3(ray, aabox::expand_by_extents(aabox::load(nodes[left].bounds), half_extents));
            const float right_dist = cast_utils::ray_distance_to_box3(ray, aabox::expand_by_extents(aabox::load(nodes[right].bounds), half_extents));

            // floored at FLT_MIN so nodes the cast starts inside survive a hit at fraction 0
            const float positive_early_out = scalar::max(scalar::FLOAT_MIN_NORMAL, collector.early_out_fraction);

            TUMBLE_ASSERT(stack_size + 2 <= STACK_SIZE);
            const int32_t near = left_dist <= right_dist ? left : right;
            const int32_t far = left_dist <= right_dist ? right : left;
            const float near_dist = left_dist <= right_dist ? left_dist : right_dist;
            const float far_dist = left_dist <= right_dist ? right_dist : left_dist;
            if (far_dist < positive_early_out) {
                stack_nodes[stack_size] = far;
                stack_dist[stack_size] = far_dist;
                stack_size++;
            }
            if (near_dist < positive_early_out) {
                stack_nodes[stack_size] = near;
                stack_dist[stack_size] = near_dist;
                stack_size++;
            }
        }
    }
}

ShapeDef def() {
    ShapeDef shape_def = {};
    shape_def.type = ShapeType::STATIC_COMPOUND;
    shape_def.destroy = destroy;
    shape_def.compute_mass_properties = compound::compute_mass_properties;
    shape_def.get_surface_normal = compound::get_surface_normal;
    shape_def.get_supporting_face = compound::get_supporting_face;
    shape_def.get_material = compound::get_material;
    shape_def.get_inner_radius = compound::get_inner_radius;
    shape_def.get_leaf_shape = compound::get_leaf_shape;
    shape_def.get_sub_shape_transformed_shape = compound::get_sub_shape_transformed_shape;
    shape_def.for_each_leaf = for_each_leaf;
    shape_def.cast_ray = cast_ray;
    shape_def.collide_point = collide_point;
    return shapes::define_shape(shape_def);
}

}  // namespace static_compound

TUMBLE_NAMESPACE_END
