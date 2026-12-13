#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/simd.h"
#include "tumble/math/types.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/polytope.h"

TUMBLE_NAMESPACE_BEGIN

// what gjk evaluates: a shape's fill installs its evaluator beside its parameters. a sphere or capsule is a core, a point
// or a segment, rounded by its radius, which the fill reports and no evaluator adds (the driver passes it on); add_radius
// is added along the direction by the evaluator itself, for a driver that wants the whole surface

namespace support {

constexpr uint32_t MAX_HULL_POINTS = polytope::MAX_VERTICES;

}  // namespace support

struct Support;

/** the support point of `support` in `direction`. */
typedef Vec3f (*SupportFunction)(Support &support, Vec3f direction);

struct Support {
    SupportFunction get_support;
    /** the radius the core is rounded by, 0 for a sharp shape */
    float radius;
    /** extra radius the evaluator adds along the local direction */
    float add_radius;
    bool has_transform;
    /** b-in-a transform, applied when has_transform */
    Mat4f transform;

    /** axis-aligned box: the corner picked by the direction's signs */
    struct {
        Vec3f half_extents;
    } box;
    /** capsule core: a segment of half-length along local y */
    struct {
        float half_height;
    } capsule;
    /** triangle operand: three vertices, copied in by the fill */
    struct {
        Vec3f vertices[3];
    } triangle;
    /** single point operand, copied in by the fill */
    Vec3f point;
    struct {
        const float *soa_points;
        uint32_t point_stride;
        float output_scale;
        alignas(16) float scratch[3 * support::MAX_HULL_POINTS];
    } hull;
    /** a user shape type's operand: what its set_support leaves for its own evaluator */
    struct {
        const void *data;
        Vec3f scale;
    } user;
};

namespace support {

// the steps of every evaluator, a user type's too: the direction into local space, the core's support point there,
// rounded by add_radius along the local direction, and back into the caller's space

/** the direction into local space (inverse rotation = transposed 3x3) */
inline Vec3f to_local_direction(const Support &support, Vec3f direction) {
    return support.has_transform ? mat4f::multiply3x3_transposed_vec(support.transform, direction) : direction;
}

/** rounds `point` by `radius` along the local direction */
inline Vec3f add_radius_along(Vec3f point, Vec3f direction, float radius) {
    if (radius > 0.0f) {
        const float length_sq = vec3f::squared_length(direction);
        if (length_sq > 0.0f) return vec3f::scale_and_add(point, direction, radius / scalar::sqrt(length_sq));
    }
    return point;
}

/** the local point back to the caller's space */
inline Vec3f to_caller_space(const Support &support, Vec3f point) {
    if (!support.has_transform) return point;
    return {vec3f::fix_w(v4f::add(mat4f::combine3(support.transform, point.v), support.transform.c[3]))};
}

/** the corner picked by the sign of the local direction on each axis */
inline Vec3f box_support(Support &support, Vec3f direction) {
    const Vec3f local = to_local_direction(support, direction);
    const Vec3f half_extents = support.box.half_extents;
    const Vec3f point = {v4f::select(half_extents.v, v4f::neg(half_extents.v), v4f::ge(local.v, v4f::zero()))};
    return to_caller_space(support, add_radius_along(point, local, support.add_radius));
}

struct VertexProjection {
    float value;
    uint32_t index;
};

inline VertexProjection project_vertices(const float *x, uint32_t stride, Float3 direction) {
    const float *y = x + stride;
    const float *z = y + stride;
    const V128 dx = v4f::splat(direction.x), dy = v4f::splat(direction.y), dz = v4f::splat(direction.z);
    const auto project = [&](uint32_t i) {
        return v4f::add(v4f::add(v4f::mul(dx, v4f::load4(x + i)), v4f::mul(dy, v4f::load4(y + i))), v4f::mul(dz, v4f::load4(z + i)));
    };
    V128 best = v4f::max(v4f::splat(-scalar::INF), project(0));
    V128 index = v4f::make(0.0f, 1.0f, 2.0f, 3.0f);
    V128 best_index = index;
    for (uint32_t i = 4; i < stride; i += 4) {
        const V128 values = project(i);
        const V128 better = v4f::gt(values, best);
        index = v4f::add(index, v4f::splat(4.0f));
        best_index = v4f::select(index, best_index, better);
        best = v4f::select(values, best, better);
    }
    V128 maximum = v4f::max(best, v4f::shuffle<2, 3, 0, 1>(best));
    maximum = v4f::max(maximum, v4f::shuffle<1, 0, 3, 2>(maximum));
    V128 first = v4f::select(best_index, v4f::splat((float)MAX_HULL_POINTS), v4f::eq(best, maximum));
    first = v4f::min(first, v4f::shuffle<2, 3, 0, 1>(first));
    first = v4f::min(first, v4f::shuffle<1, 0, 3, 2>(first));
    return {v4f::lane<0>(maximum), (uint32_t)v4f::lane<0>(first)};
}

inline Vec3f hull_support(Support &support, Vec3f direction) {
    const Vec3f local = to_local_direction(support, direction);
    const auto &hull = support.hull;
    const float *points = hull.soa_points;
    const uint32_t stride = hull.point_stride;
    Float3 d;
    vec3f::store(d, local);
    const uint32_t i = project_vertices(points, stride, d).index;
    const Vec3f point = vec3f::make(points[i], points[i + stride], points[i + 2 * stride]);
    return to_caller_space(support, add_radius_along(vec3f::scale(point, hull.output_scale), local, support.add_radius));
}

/** the support point, with the common evaluators inlined */
inline Vec3f evaluate(Support &support, Vec3f direction) {
    if (support.get_support == hull_support) return hull_support(support, direction);
    if (support.get_support == box_support) return box_support(support, direction);
    return support.get_support(support, direction);
}

/** a support as a zero-radius sphere at the origin. */
Support create();

// the evaluators, installed by the shape fills (support.cpp)
Vec3f sphere_support(Support &support, Vec3f direction);
Vec3f capsule_support(Support &support, Vec3f direction);
Vec3f triangle_support(Support &support, Vec3f direction);
Vec3f point_support(Support &support, Vec3f direction);

// the fills for operands that are not shapes (support.cpp); shape fills live with their shapes
void set_triangle_support(Support &out, Vec3f a, Vec3f b, Vec3f c);
void set_point_support(Support &out, Vec3f point);
void set_polygon_support(Support &out, const Vec3f *vertices, uint32_t vertex_count);
/** the whole surface: the radius moved into add_radius */
inline void include_radius(Support &support) {
    support.add_radius += support.radius;
    support.radius = 0.0f;
}

}  // namespace support

TUMBLE_NAMESPACE_END
