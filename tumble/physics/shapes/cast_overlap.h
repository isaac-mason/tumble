#pragma once

#include "tumble/math/mat4f.h"
#include "tumble/physics/shapes/convex.h"

TUMBLE_NAMESPACE_BEGIN

namespace convex {

inline uint32_t deepest_point(const LocalManifold &manifold) {
    uint32_t deepest = 0;
    for (uint32_t i = 1; i < manifold.count; i++) {
        if (manifold.points[i].separation < manifold.points[deepest].separation) deepest = i;
    }
    return deepest;
}

template <typename Produce>
void resolve_overlap(GjkCastShapeResult &result, const CastShapeSettings &settings, Vec3f displacement, float radius,
                     const Mat4f *to_target, Produce produce) {
    const bool invalid = vec3f::squared_length(result.separating_axis) < settings.collision_tolerance * settings.collision_tolerance;
    if (settings.return_deepest_point && result.lambda == 0.0f && (radius == 0.0f || invalid)) {
        LocalManifold manifold;
        if (produce(manifold)) {
            if (manifold.count == 0) {
                result.hit = false;
                return;
            }
            const ManifoldPoint &point = manifold.points[deepest_point(manifold)];
            result.separating_axis = vec3f::negate(vec3f::load(manifold.normal));
            surface_witnesses(result.point_a, result.point_b, vec3f::load(point.point), result.separating_axis, point.separation, manifold.points_on_b);
            if (to_target != nullptr) {
                result.separating_axis = mat4f::multiply3x3_vec(*to_target, result.separating_axis);
                result.point_a = mat4f::transform_point3(*to_target, result.point_a);
                result.point_b = mat4f::transform_point3(*to_target, result.point_b);
            }
            return;
        }
    }
    if (invalid) result.separating_axis = displacement;
}

}
TUMBLE_NAMESPACE_END
