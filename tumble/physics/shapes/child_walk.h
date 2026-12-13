#pragma once

#include "tumble/math/quatf.h"
#include "tumble/physics/shapes/container.h"

TUMBLE_NAMESPACE_BEGIN

namespace container {

inline AABox child_bounds(const Shape *other, const Transform &other_transform, const Transform &parent, float margin) {
    const Quatf inverse = quatf::conjugate(parent.quaternion);
    const Quatf rotation = quatf::multiply(inverse, other_transform.quaternion);
    const Vec3f position = vec3f::transform_quat(vec3f::subtract(other_transform.position, parent.position), inverse);
    const Mat4f matrix = mat4f::from_rotation_translation_scale(rotation, position, other_transform.scale);
    return divide_box_by_scale(aabox::expand_by_margin(aabox::transform_mat4(other->aabb, matrix), margin), parent.scale);
}

struct ChildWalk {
    const Shape *other;
    const SubShapeIdBuilder &other_id;
    const Transform &other_transform;
    const SubShapeIdBuilder &parent_id;
    const Transform &parent;
    bool parent_is_a;

    AABox bounds(float margin) const { return child_bounds(other, other_transform, parent, margin); }

    template <typename Out>
    void collide(Out &out, const CollideShapeSettings &settings, const Shape *child, uint32_t index, uint32_t count,
                 const Float3 &position, const Float4 &rotation) const {
        const auto fn = parent_is_a ? shapes::Walk<Out>::fn(child->type, other->type) : shapes::Walk<Out>::fn(other->type, child->type);
        if (fn == nullptr) return;
        SubShapeIdBuilder id;
        sub_shape::push_index(id, parent_id, index, count);
        Transform world;
        leaf_transform(world, parent, position, rotation);
        if (parent_is_a) fn(out, settings, child, id, world, other, other_id, other_transform);
        else fn(out, settings, other, other_id, other_transform, child, id, world);
    }

    template <typename Child>
    void cast(CastShapeCollector &out, const CastShapeSettings &settings, Vec3f displacement, const Child &child, uint32_t index, uint32_t count) const {
        const auto fn = parent_is_a ? shapes::cast_fn(child.shape->type, other->type) : shapes::cast_fn(other->type, child.shape->type);
        if (fn == nullptr) return;
        SubShapeIdBuilder id;
        sub_shape::push_index(id, parent_id, index, count);
        Transform world;
        leaf_transform(world, parent, child.position, child.quaternion);
        if (parent_is_a) fn(out, settings, child.shape, id, world, displacement, other, other_id, other_transform);
        else fn(out, settings, other, other_id, other_transform, displacement, child.shape, id, world);
    }
};

}
TUMBLE_NAMESPACE_END
