#include "tumble/physics/collision/triangle.h"

#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/triangle_region.h"

TUMBLE_NAMESPACE_BEGIN

namespace triangle {

void get_closest_point_on_triangle(ClosestPointOnTriangleResult &out, Vec3f a, Vec3f b, Vec3f c) {
    // edge vectors
    const Vec3f ab = vec3f::subtract(b, a);
    const Vec3f ac = vec3f::subtract(c, a);

    // check for degenerate triangle by computing normal
    const Vec3f n = vec3f::cross(ab, ac);
    const float n_len_sq = vec3f::squared_length(n);

    if (n_len_sq < 1e-10f) {
        out.feature = closest_degenerate(out.point, a, b, c, a, ac, false, scalar::FLOAT_EPSILON * scalar::FLOAT_EPSILON);
    } else {
        out.feature = closest_region(out.point, a, b, c, ab, ac, n, n_len_sq);
    }
    out.distance_sq = vec3f::squared_length(out.point);
}

}  // namespace triangle

TUMBLE_NAMESPACE_END
