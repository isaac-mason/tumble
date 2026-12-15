#pragma once

#include "tumble/config.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/simd.h"
#include "tumble/math/types.h"
#include "tumble/math/vec3f.h"

TUMBLE_NAMESPACE_BEGIN

namespace aabox {

inline AABox load(const Box3f &box) { return {vec3f::load(box.min), vec3f::load(box.max)}; }
inline Box3f &store(Box3f &out, const AABox &box) {
    vec3f::store(out.min, box.min);
    vec3f::store(out.max, box.max);
    return out;
}

inline AABox make(Vec3f min, Vec3f max) { return {min, max}; }
inline AABox empty() { return {vec3f::splat(scalar::FLOAT_MAX), vec3f::splat(-scalar::FLOAT_MAX)}; }

/** min above max on any axis. */
inline bool is_empty(const AABox &box) { return (v4f::bitmask(v4f::gt(box.min.v, box.max.v)) & 7u) != 0u; }

inline AABox expand_by_point(const AABox &box, Vec3f point) { return {{v4f::min(box.min.v, point.v)}, {v4f::max(box.max.v, point.v)}}; }

inline AABox from_triangle(Vec3f a, Vec3f b, Vec3f c) {
    AABox box = empty();
    const V128 valid = v4f::eq(a.v, a.v);
    box.min.v = v4f::fmin(box.min.v, v4f::select(a.v, box.min.v, valid));
    box.max.v = v4f::fmax(box.max.v, v4f::select(a.v, box.max.v, valid));
    box = expand_by_point(box, b);
    return expand_by_point(box, c);
}

inline AABox expand_by_extents(const AABox &box, Vec3f extents) { return {vec3f::subtract(box.min, extents), vec3f::add(box.max, extents)}; }
inline AABox expand_by_margin(const AABox &box, float margin) {
    const Vec3f m = vec3f::splat(margin);
    return {vec3f::subtract(box.min, m), vec3f::add(box.max, m)};
}
inline AABox union_(const AABox &a, const AABox &b) { return {{v4f::min(a.min.v, b.min.v)}, {v4f::max(a.max.v, b.max.v)}}; }

inline Vec3f center(const AABox &box) { return vec3f::scale(vec3f::add(box.min, box.max), 0.5f); }
inline Vec3f extents(const AABox &box) { return vec3f::scale(vec3f::subtract(box.max, box.min), 0.5f); }
inline Vec3f size(const AABox &box) { return vec3f::subtract(box.max, box.min); }

inline float surface_area(const AABox &box) {
    const Vec3f s = size(box);
    const float width = vec3f::x(s), height = vec3f::y(s), depth = vec3f::z(s);
    return 2.0f * (width * height + width * depth + height * depth);
}

/** scales about the origin; a negative scale swaps the faces back into order. */
inline AABox scale(const AABox &box, Vec3f s) {
    const Vec3f a = vec3f::multiply(box.min, s);
    const Vec3f b = vec3f::multiply(box.max, s);
    return {vec3f::fmin(a, b), vec3f::fmax(a, b)};
}

inline AABox transform_mat4(const AABox &box, const Mat4f &mat) {
    if (is_empty(box)) return empty();
    const Vec3f translation = mat4f::get_translation(mat);
    AABox bounds = {translation, translation};
    const auto accumulate = [&](Vec3f column, float lo, float hi) {
        const Vec3f a = vec3f::scale(column, lo);
        const Vec3f b = vec3f::scale(column, hi);
        bounds.min = vec3f::add(bounds.min, vec3f::min(a, b));
        bounds.max = vec3f::add(bounds.max, vec3f::max(a, b));
    };
    accumulate(mat4f::axis(mat, 0), vec3f::x(box.min), vec3f::x(box.max));
    accumulate(mat4f::axis(mat, 1), vec3f::y(box.min), vec3f::y(box.max));
    accumulate(mat4f::axis(mat, 2), vec3f::z(box.min), vec3f::z(box.max));
    return bounds;
}

inline bool contains_point(const AABox &box, Vec3f point) {
    const V128 inside = v4f::bit_and(v4f::ge(point.v, box.min.v), v4f::le(point.v, box.max.v));
    return (v4f::bitmask(inside) & 7u) == 7u;
}

inline bool contains(const AABox &container, const AABox &contained) {
    const V128 inside = v4f::bit_and(v4f::ge(contained.min.v, container.min.v), v4f::le(contained.max.v, container.max.v));
    return (v4f::bitmask(inside) & 7u) == 7u;
}

/** closed overlap: touching faces count. */
inline bool intersects(const AABox &a, const AABox &b) {
    const V128 overlap = v4f::bit_and(v4f::le(a.min.v, b.max.v), v4f::ge(a.max.v, b.min.v));
    return (v4f::bitmask(overlap) & 7u) == 7u;
}

}  // namespace aabox

TUMBLE_NAMESPACE_END
