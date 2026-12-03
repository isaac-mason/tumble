#include "tumble/physics/shapes/compound.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/cast_utils.h"
#include "tumble/physics/shapes/static_compound.h"
#include "tumble/util/alloc.h"
#include "tumble/util/assert.h"
#include "tumble/util/mem.h"

TUMBLE_NAMESPACE_BEGIN

namespace compound {

Shape *create(const CompoundShapeSettings &settings) {
    TUMBLE_ASSERT(settings.num_children > 0);

    CompoundShape::Data *data = util::create<CompoundShape::Data>();
    data->children.reserve(settings.num_children);
    data->child_bounds.reserve(settings.num_children);
    for (uint32_t i = 0; i < settings.num_children; i++) data->children.push(compound::held_child(settings.children[i]));

    CompoundShape *shape = shapes::allocate<CompoundShape>();
    shape->data = data;
    shape->material_id = -1;

    update(shape);

    return shape;
}

static void destroy(Shape *shape) {
    util::destroy(shapes::as<CompoundShape>(shape).data);
    shapes::release<CompoundShape>(shape);
}

const collections::Array<CompoundShape::Child> &children_of(const Shape *shape) {
    TUMBLE_ASSERT(shape->type == ShapeType::COMPOUND || shape->type == ShapeType::STATIC_COMPOUND);
    return shape->type == ShapeType::COMPOUND ? shapes::as<CompoundShape>(shape).data->children
                                                 : shapes::as<StaticCompoundShape>(shape).data->children;
}

void child_transform(Transform &out, const Transform &parent, const CompoundShape::Child &child) {
    Vec3f translation = vec3f::multiply(vec3f::load(child.position), parent.scale);
    translation = vec3f::transform_quat(translation, parent.quaternion);
    out.position = vec3f::add(parent.position, translation);
    out.quaternion = quatf::multiply(parent.quaternion, quatf::load(child.quaternion));
    // the child sees the scale in its own space
    out.scale = shapes::transform_scale(quatf::load(child.quaternion), parent.scale);
}

static float compute_compound_volume(const collections::Array<CompoundShape::Child> &children) {
    // sum volumes of all children
    float total_volume = 0.0f;
    for (uint32_t i = 0; i < children.length; i++) total_volume += children[i].shape->volume;
    return total_volume;
}

static AABox compute_compound_local_bounds(const collections::Array<CompoundShape::Child> &children) {
    AABox bounds = aabox::empty();

    for (uint32_t i = 0; i < children.length; i++) {
        const CompoundShape::Child &child = children[i];
        const AABox child_aabb = child.shape->aabb;
        const Quatf rotation = quatf::load(child.quaternion);
        const Vec3f position = vec3f::load(child.position);

        // transform all 8 corners of the child aabb by the child's rotation and position
        for (int x = 0; x < 2; x++) {
            for (int y = 0; y < 2; y++) {
                for (int z = 0; z < 2; z++) {
                    const Vec3f corner = vec3f::make(vec3f::x(x == 0 ? child_aabb.min : child_aabb.max), vec3f::y(y == 0 ? child_aabb.min : child_aabb.max),
                                                     vec3f::z(z == 0 ? child_aabb.min : child_aabb.max));
                    bounds = aabox::expand_by_point(bounds, vec3f::add(vec3f::transform_quat(corner, rotation), position));
                }
            }
        }
    }
    return bounds;
}

/** the child's centre of mass in the compound's space: position + rotate(quaternion, child centre of mass) */
static Vec3f child_center_of_mass(const CompoundShape::Child &child) {
    const Vec3f rotated = vec3f::transform_quat(child.shape->center_of_mass, quatf::load(child.quaternion));
    return vec3f::add(rotated, vec3f::load(child.position));
}

static Vec3f compute_compound_center_of_mass(const collections::Array<CompoundShape::Child> &children) {
    // weighted by child mass
    Vec3f out = vec3f::zero();
    float total_mass = 0.0f;

    MassProperties child_mass;
    for (uint32_t i = 0; i < children.length; i++) {
        const CompoundShape::Child &child = children[i];
        shapes::compute_mass_properties(child_mass, child.shape);

        out = vec3f::scale_and_add(out, child_center_of_mass(child), child_mass.mass);

        total_mass += child_mass.mass;
    }

    if (total_mass > 0.0f) out = vec3f::divide(out, vec3f::splat(total_mass));
    return out;
}

static void compute_compound_child_bounds(collections::Array<Box3f> &out, const collections::Array<CompoundShape::Child> &children) {
    TUMBLE_ASSERT(out.capacity >= children.length);
    out.length = children.length;
    for (uint32_t child_index = 0; child_index < children.length; child_index++) {
        const CompoundShape::Child &child = children[child_index];
        const Mat4f transform = mat4f::from_rotation_translation(quatf::load(child.quaternion), vec3f::load(child.position));
        aabox::store(out[child_index], aabox::transform_mat4(child.shape->aabb, transform));
    }
}

/**
 * bring a box from the compound's scaled local space into its unscaled space, where the child bounds are.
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

/** the bounds of a posed shape in the unscaled space of a posed compound, grown by `expand` on every side */
static AABox bounds_in_compound_space(const Shape *shape, const Transform &transform, const Transform &compound_transform, float expand) {
    Quatf inv_quat = quatf::conjugate(compound_transform.quaternion);
    Vec3f local_position = vec3f::subtract(transform.position, compound_transform.position);
    local_position = vec3f::transform_quat(local_position, inv_quat);
    const Quatf local_quaternion = quatf::multiply(inv_quat, transform.quaternion);

    const Mat4f aabb_transform = mat4f::from_rotation_translation_scale(local_quaternion, local_position, transform.scale);
    const AABox bounds = aabox::expand_by_margin(aabox::transform_mat4(shape->aabb, aabb_transform), expand);
    return divide_box_by_scale(bounds, compound_transform.scale);
}

void update(Shape *shape) {
    const collections::Array<CompoundShape::Child> &children = children_of(shape);
    if (shape->type == ShapeType::COMPOUND) compute_compound_child_bounds(shapes::as<CompoundShape>(shape).data->child_bounds, children);
    shape->aabb = compute_compound_local_bounds(children);
    shape->center_of_mass = compute_compound_center_of_mass(children);
    shape->volume = compute_compound_volume(children);
}

void compute_mass_properties(MassProperties &out, const Shape *shape) {
    const collections::Array<CompoundShape::Child> &children = children_of(shape);
    out.mass = 0.0f;
    out.inertia = mat4f::zero();

    if (children.length == 0) {
        out.inertia.c[3] = v4f::set_lane<3>(out.inertia.c[3], 1.0f);
        return;
    }

    // accumulate mass properties from all children with their transforms
    MassProperties child_mass;
    MassProperties rotated_inertia;
    Mat4f child_rotation;
    for (uint32_t i = 0; i < children.length; i++) {
        const CompoundShape::Child &child = children[i];
        shapes::compute_mass_properties(child_mass, child.shape);

        // child centre of mass relative to the compound's
        const Vec3f child_com_relative = vec3f::subtract(child_center_of_mass(child), shape->center_of_mass);

        out.mass += child_mass.mass;

        // rotate the child's inertia into the compound's space, then the parallel axis theorem
        child_rotation = mat4f::from_quat(quatf::load(child.quaternion));
        mass_properties::rotate(rotated_inertia, child_mass, child_rotation);
        mass_properties::translate(rotated_inertia, rotated_inertia, child_com_relative);

        out.inertia = mat4f::add(out.inertia, rotated_inertia.inertia);
    }

    out.inertia.c[3] = v4f::set_lane<3>(out.inertia.c[3], 1.0f);
}

void get_surface_normal(SurfaceNormalResult &io, const Shape *shape, SubShapeId sub_shape_id) {
    const collections::Array<CompoundShape::Child> &children = children_of(shape);
    SubShapeIdBuilder::PopResult popped;
    sub_shape::pop_index(popped, sub_shape_id, children.length);

    if (popped.value >= children.length) {
        TUMBLE_ASSERT(false);
        return;
    }

    const CompoundShape::Child &child = children[popped.value];

    // transform surface position to the child's local space
    io.position = vec3f::subtract(io.position, vec3f::load(child.position));
    const Quatf inv_rotation = quatf::conjugate(quatf::load(child.quaternion));
    io.position = vec3f::transform_quat(io.position, inv_rotation);

    // get normal from child shape in its local space
    shapes::def_of(child.shape).get_surface_normal(io, child.shape, popped.remainder);

    // the normal comes back in the child's local space; this child's rotation alone takes it to the compound's
    io.normal = vec3f::transform_quat(io.normal, quatf::load(child.quaternion));
}

void get_supporting_face(SupportingFaceResult &io, Vec3f direction, const Shape *shape, SubShapeId sub_shape_id) {
    const collections::Array<CompoundShape::Child> &children = children_of(shape);
    SubShapeIdBuilder::PopResult popped;
    sub_shape::pop_index(popped, sub_shape_id, children.length);

    if (popped.value >= children.length) {
        TUMBLE_ASSERT(false);
        return;
    }

    const CompoundShape::Child &child = children[popped.value];

    // accumulate the child's transform: transform = transform * child transform. the transform carries
    // no scale, so the child's position is scaled here
    const Vec3f scaled_position = vec3f::multiply(vec3f::load(child.position), io.scale);
    const Mat4f child_transform_matrix = mat4f::from_rotation_translation(quatf::load(child.quaternion), scaled_position);
    io.transform = mat4f::multiply(io.transform, child_transform_matrix);

    // direction into the child's space by the inverse (transposed) rotation
    Vec3f local_direction = mat4f::multiply3x3_transposed_vec(child_transform_matrix, direction);

    // the child sees the scale in its own space
    io.scale = shapes::transform_scale(quatf::load(child.quaternion), io.scale);

    shapes::def_of(child.shape).get_supporting_face(io, local_direction, child.shape, popped.remainder);
}

float get_inner_radius(const Shape *shape) {
    const collections::Array<CompoundShape::Child> &children = children_of(shape);
    float inner_radius = scalar::FLOAT_MAX;
    for (uint32_t i = 0; i < children.length; i++) {
        inner_radius = scalar::min(inner_radius, shapes::get_shape_inner_radius(children[i].shape));
    }
    return inner_radius;
}

int32_t get_material(const Shape *shape, SubShapeId sub_shape_id) {
    const collections::Array<CompoundShape::Child> &children = children_of(shape);
    SubShapeIdBuilder::PopResult popped;
    sub_shape::pop_index(popped, sub_shape_id, children.length);
    TUMBLE_ASSERT(popped.value < children.length);
    return shapes::get_shape_material(children[popped.value].shape, popped.remainder);
}

void get_leaf_shape(GetLeafShapeResult &out, const Shape *shape, SubShapeId sub_shape_id) {
    const collections::Array<CompoundShape::Child> &children = children_of(shape);
    SubShapeIdBuilder::PopResult popped;
    sub_shape::pop_index(popped, sub_shape_id, children.length);
    if (popped.value >= children.length) {
        // no longer a valid index
        out.shape = nullptr;
        out.remainder = sub_shape::EMPTY_SUB_SHAPE_ID;
        return;
    }

    const Shape *child_shape = children[popped.value].shape;

    shapes::get_leaf_shape(out, child_shape, popped.remainder);
}

void get_sub_shape_transformed_shape(GetSubShapeTransformedShapeResult &out, const Shape *shape, SubShapeId sub_shape_id) {
    const collections::Array<CompoundShape::Child> &children = children_of(shape);
    SubShapeIdBuilder::PopResult popped;
    sub_shape::pop_index(popped, sub_shape_id, children.length);
    TUMBLE_ASSERT(popped.value < children.length);
    const CompoundShape::Child &child = children[popped.value];

    // apply the child's transform: position += rotate(rotation, scale * child position), rotation = rotation * child rotation
    Vec3f child_position = vec3f::multiply(vec3f::load(child.position), out.scale);
    child_position = vec3f::transform_quat(child_position, out.rotation);
    out.position = vec3f::add(out.position, child_position);
    out.rotation = quatf::multiply(out.rotation, quatf::load(child.quaternion));
    out.scale = shapes::transform_scale(quatf::load(child.quaternion), out.scale);

    shapes::get_sub_shape_transformed_shape(out, child.shape, popped.remainder);
}

/* cast ray */

void cast_ray_vs_compound(CastRayCollector &collector, const CastRaySettings &settings, const Rayf &ray,
                          const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    const collections::Array<CompoundShape::Child> &children = shapes::as<CompoundShape>(shape).data->children;
    const collections::Array<Box3f> &child_bounds = shapes::as<CompoundShape>(shape).data->child_bounds;

    // the ray in the compound's unscaled space, where the child bounds are
    Quatf inv_quat = quatf::conjugate(transform.quaternion);
    Vec3f local_origin = vec3f::subtract(ray.origin, transform.position);
    local_origin = vec3f::transform_quat(local_origin, inv_quat);
    local_origin = vec3f::divide(local_origin, transform.scale);
    Vec3f local_direction = vec3f::transform_quat(ray.direction, inv_quat);
    local_direction = vec3f::divide(local_direction, transform.scale);
    const Vec3f inv_displacement = vec3f::make(cast_utils::safe_reciprocal(vec3f::x(local_direction) * ray.length),
                                               cast_utils::safe_reciprocal(vec3f::y(local_direction) * ray.length),
                                               cast_utils::safe_reciprocal(vec3f::z(local_direction) * ray.length));

    for (uint32_t child_index = 0; child_index < children.length; child_index++) {
        if (collector.early_out_fraction <= 0.0f) break;

        // skip children the ray cannot reach before the closest hit so far
        if (cast_utils::ray_fraction_to_box3(local_origin, inv_displacement, aabox::load(child_bounds[child_index])) >= collector.early_out_fraction) continue;

        const CompoundShape::Child &child = children[child_index];

        SubShapeIdBuilder child_sub_shape_id;
        sub_shape::push_index(child_sub_shape_id, sub_shape_id, child_index, children.length);

        Transform child_world;
        child_transform(child_world, transform, child);

        shapes::def_of(child.shape).cast_ray(collector, settings, ray, child.shape, child_sub_shape_id, child_world);
    }
}

/* collide point */

void collide_point_vs_compound(CollidePointCollector &collector, const CollidePointSettings &settings,
                               Vec3f point, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                               const Transform &transform_b) {
    const collections::Array<CompoundShape::Child> &children = shapes::as<CompoundShape>(shape_b).data->children;
    const collections::Array<Box3f> &child_bounds = shapes::as<CompoundShape>(shape_b).data->child_bounds;

    // the point in the compound's unscaled space, where the child bounds are
    Quatf inv_quat = quatf::conjugate(transform_b.quaternion);
    Vec3f local_point = vec3f::subtract(point, transform_b.position);
    local_point = vec3f::transform_quat(local_point, inv_quat);
    local_point = vec3f::divide(local_point, transform_b.scale);

    for (uint32_t child_index = 0; child_index < children.length; child_index++) {
        if (collide_point::should_early_out(collector)) break;

        // skip children whose bounds do not hold the point
        if (!aabox::contains_point(aabox::load(child_bounds[child_index]), local_point)) continue;

        const CompoundShape::Child &child = children[child_index];

        SubShapeIdBuilder child_sub_shape_id;
        sub_shape::push_index(child_sub_shape_id, sub_shape_id_b, child_index, children.length);

        Transform child_world;
        child_transform(child_world, transform_b, child);

        shapes::def_of(child.shape).collide_point(collector, settings, point, child.shape, child_sub_shape_id, child_world);
    }
}

/* leaves */

void make_leaf(ShapeLeaf &leaf, const CompoundShape::Child &child, uint32_t index, uint32_t count) {
    leaf.kind = ShapeLeaf::Kind::SHAPE;
    leaf.index = index;
    leaf.count = count;
    leaf.shape = child.shape;
    leaf.position = child.position;
    leaf.quaternion = child.quaternion;
}

void for_each_leaf(const Shape *shape, const AABox &bounds, LeafVisitor visit, void *context) {
    const collections::Array<CompoundShape::Child> &children = shapes::as<CompoundShape>(shape).data->children;
    const collections::Array<Box3f> &child_bounds = shapes::as<CompoundShape>(shape).data->child_bounds;
    for (uint32_t child_index = 0; child_index < children.length; child_index++) {
        if (!aabox::intersects(aabox::load(child_bounds[child_index]), bounds)) continue;
        ShapeLeaf leaf = {};
        make_leaf(leaf, children[child_index], child_index, children.length);
        if (!visit(context, leaf)) return;
    }
}

bool get_leaf(ShapeLeaf &out, const Shape *shape, uint32_t index) {
    const collections::Array<CompoundShape::Child> &children = children_of(shape);
    if (index >= children.length) return false;
    make_leaf(out, children[index], index, children.length);
    return true;
}

/* collide shape */

void collide_compound_vs_shape(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                               const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                               const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const collections::Array<CompoundShape::Child> &children = shapes::as<CompoundShape>(shape_a).data->children;
    const collections::Array<Box3f> &child_bounds = shapes::as<CompoundShape>(shape_a).data->child_bounds;

    // b's bounds in a's unscaled space
    const AABox query_bounds = bounds_in_compound_space(shape_b, transform_b, transform_a, settings.max_separation_distance);

    for (uint32_t child_index = 0; child_index < children.length; child_index++) {
        if (collide_shape::should_early_out(collector)) break;

        // skip children whose bounds the other shape's bounds miss
        if (!aabox::intersects(aabox::load(child_bounds[child_index]), query_bounds)) continue;

        const CompoundShape::Child &child = children[child_index];

        SubShapeIdBuilder child_sub_shape_id;
        sub_shape::push_index(child_sub_shape_id, sub_shape_id_a, child_index, children.length);

        Transform child_world;
        child_transform(child_world, transform_a, child);

        const CollideShapeVsShapeFn fn = shapes::collide_fn(child.shape->type, shape_b->type);
        if (fn != nullptr) fn(collector, settings, child.shape, child_sub_shape_id, child_world, shape_b, sub_shape_id_b, transform_b);
    }
}

void collide_shape_vs_compound(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                               const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                               const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const collections::Array<CompoundShape::Child> &children = shapes::as<CompoundShape>(shape_b).data->children;
    const collections::Array<Box3f> &child_bounds = shapes::as<CompoundShape>(shape_b).data->child_bounds;

    // a's bounds in b's unscaled space
    const AABox query_bounds = bounds_in_compound_space(shape_a, transform_a, transform_b, settings.max_separation_distance);

    for (uint32_t child_index = 0; child_index < children.length; child_index++) {
        if (collide_shape::should_early_out(collector)) break;

        // skip children whose bounds the other shape's bounds miss
        if (!aabox::intersects(aabox::load(child_bounds[child_index]), query_bounds)) continue;

        const CompoundShape::Child &child = children[child_index];

        SubShapeIdBuilder child_sub_shape_id;
        sub_shape::push_index(child_sub_shape_id, sub_shape_id_b, child_index, children.length);

        Transform child_world;
        child_transform(child_world, transform_b, child);

        const CollideShapeVsShapeFn fn = shapes::collide_fn(shape_a->type, child.shape->type);
        if (fn != nullptr) fn(collector, settings, shape_a, sub_shape_id_a, transform_a, child.shape, child_sub_shape_id, child_world);
    }
}

/* cast shape */

void cast_compound_vs_shape(CastShapeCollector &collector, const CastShapeSettings &settings, const Shape *shape_a,
                            const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, Vec3f displacement_a,
                            const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const collections::Array<CompoundShape::Child> &children = shapes::as<CompoundShape>(shape_a).data->children;

    for (uint32_t child_index = 0; child_index < children.length; child_index++) {
        if (collector.early_out_fraction <= -collector::UNBOUNDED) break;

        const CompoundShape::Child &child = children[child_index];

        SubShapeIdBuilder child_sub_shape_id;
        sub_shape::push_index(child_sub_shape_id, sub_shape_id_a, child_index, children.length);

        Transform child_world;
        child_transform(child_world, transform_a, child);

        // the displacement is world space, the same for every child
        const CastShapeVsShapeFn fn = shapes::cast_fn(child.shape->type, shape_b->type);
        if (fn != nullptr) {
            fn(collector, settings, child.shape, child_sub_shape_id, child_world, displacement_a, shape_b, sub_shape_id_b, transform_b);
        }
    }
}

void cast_shape_vs_compound(CastShapeCollector &collector, const CastShapeSettings &settings, const Shape *shape_a,
                            const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, Vec3f displacement_a,
                            const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const collections::Array<CompoundShape::Child> &children = shapes::as<CompoundShape>(shape_b).data->children;
    const collections::Array<Box3f> &child_bounds = shapes::as<CompoundShape>(shape_b).data->child_bounds;

    // a's bounds at the start of the cast and its displacement in b's unscaled space: the children are
    // culled by sweeping the centre of those bounds against child bounds grown by their extent
    const AABox query_bounds = bounds_in_compound_space(shape_a, transform_a, transform_b, 0.0f);
    const Vec3f center = aabox::center(query_bounds);
    const Vec3f extent =
        vec3f::add(aabox::extents(query_bounds), vec3f::divide(vec3f::splat(settings.extra_radius), vec3f::abs(transform_b.scale)));
    const Quatf inv_quat = quatf::conjugate(transform_b.quaternion);
    const Vec3f local_displacement = vec3f::divide(vec3f::transform_quat(displacement_a, inv_quat), transform_b.scale);
    const Vec3f inv_displacement = vec3f::make(cast_utils::safe_reciprocal(vec3f::x(local_displacement)), cast_utils::safe_reciprocal(vec3f::y(local_displacement)),
                                               cast_utils::safe_reciprocal(vec3f::z(local_displacement)));

    for (uint32_t child_index = 0; child_index < children.length; child_index++) {
        if (collector.early_out_fraction <= -collector::UNBOUNDED) break;

        // skip children the swept bounds cannot reach before the closest hit so far
        const AABox grown = aabox::expand_by_extents(aabox::load(child_bounds[child_index]), extent);
        const float positive_early_out = scalar::max(scalar::FLOAT_MIN_NORMAL, collector.early_out_fraction);
        if (cast_utils::ray_fraction_to_box3(center, inv_displacement, grown) >= positive_early_out) continue;

        const CompoundShape::Child &child = children[child_index];

        SubShapeIdBuilder child_sub_shape_id;
        sub_shape::push_index(child_sub_shape_id, sub_shape_id_b, child_index, children.length);

        Transform child_world;
        child_transform(child_world, transform_b, child);

        const CastShapeVsShapeFn fn = shapes::cast_fn(shape_a->type, child.shape->type);
        if (fn != nullptr) {
            fn(collector, settings, shape_a, sub_shape_id_a, transform_a, displacement_a, child.shape, child_sub_shape_id, child_world);
        }
    }
}

ShapeDef def() {
    ShapeDef shape_def = {};
    shape_def.type = ShapeType::COMPOUND;
    shape_def.destroy = destroy;
    shape_def.compute_mass_properties = compute_mass_properties;
    shape_def.get_surface_normal = get_surface_normal;
    shape_def.get_supporting_face = get_supporting_face;
    shape_def.get_material = get_material;
    shape_def.get_inner_radius = get_inner_radius;
    shape_def.get_leaf_shape = get_leaf_shape;
    shape_def.get_sub_shape_transformed_shape = get_sub_shape_transformed_shape;
    shape_def.for_each_leaf = for_each_leaf;
    shape_def.get_leaf = get_leaf;
    shape_def.cast_ray = cast_ray_vs_compound;
    shape_def.collide_point = collide_point_vs_compound;
    return shapes::define_shape(shape_def);
}

}  // namespace compound

TUMBLE_NAMESPACE_END
