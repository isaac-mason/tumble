#include "tumble/physics/collision/cast_utils.h"

#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/segment.h"

TUMBLE_NAMESPACE_BEGIN

namespace cast_utils {

static constexpr float MISS = scalar::FLOAT_MAX;

static void no_hit(RayIntersectsTriangleResult &out) {
    out.hit = false;
    out.fraction = 0.0f;
    out.front_facing = false;
}

void ray_intersects_triangle(RayIntersectsTriangleResult &out, const Rayf &ray, float max_t, Vec3f a, Vec3f b,
                             Vec3f c, bool backface_culling) {
    const Vec3f origin = ray.origin;
    const Vec3f direction = ray.direction;

    const Vec3f edge1 = vec3f::subtract(b, a);
    const Vec3f edge2 = vec3f::subtract(c, a);
    const Vec3f normal = vec3f::cross(edge1, edge2);

    // determine front vs back facing
    float d_dot_n = vec3f::dot(direction, normal);
    float sign;
    if (d_dot_n > 0.0f) {
        // backface
        if (backface_culling) {
            no_hit(out);
            return;
        }
        sign = 1.0f;
    } else if (d_dot_n < 0.0f) {
        // frontface
        sign = -1.0f;
        d_dot_n = -d_dot_n;
    } else {
        // ray is parallel to triangle
        no_hit(out);
        return;
    }

    const Vec3f diff = vec3f::subtract(origin, a);

    // barycentric coordinate b1: sign * D . (diff x edge2)
    const float d_dot_q_cross_e2 = sign * vec3f::dot(direction, vec3f::cross(diff, edge2));
    if (d_dot_q_cross_e2 < 0.0f) {
        no_hit(out);
        return;
    }

    // barycentric coordinate b2: sign * D . (edge1 x diff)
    const float d_dot_e1_cross_q = sign * vec3f::dot(direction, vec3f::cross(edge1, diff));
    if (d_dot_e1_cross_q < 0.0f) {
        no_hit(out);
        return;
    }

    // b1 + b2 must not exceed 1
    if (d_dot_q_cross_e2 + d_dot_e1_cross_q > d_dot_n) {
        no_hit(out);
        return;
    }

    // intersection distance along the ray
    const float q_dot_n = -sign * vec3f::dot(diff, normal);
    if (q_dot_n < 0.0f) {
        no_hit(out);
        return;
    }

    // t = q_dot_n / d_dot_n; reject against the caller's bound before dividing (d_dot_n > 0 here)
    if (q_dot_n > d_dot_n * max_t) {
        no_hit(out);
        return;
    }

    out.hit = true;
    out.fraction = q_dot_n / d_dot_n / ray.length;
    out.front_facing = sign < 0.0f;
}

float safe_reciprocal(float d) { return segment::reciprocal(d); }

float ray_fraction_to_box3(Vec3f origin, Vec3f inv_displacement, const AABox &box) {
    const segment::Ray ray{origin.v, inv_displacement.v, v4f::eq(inv_displacement.v, v4f::zero())};
    const float entry = segment::entry(ray, box.min.v, box.max.v);
    return entry == scalar::INF ? MISS : entry;
}

float ray_distance_to_box3(const Rayf &ray, const AABox &box) {
    return ray_fraction_to_box3(ray.origin, segment::inverse(vec3f::scale(ray.direction, ray.length)), box);
}

bool ray_hits_box3(const Rayf &ray, const AABox &box) { return ray_distance_to_box3(ray, box) != MISS; }

}  // namespace cast_utils

TUMBLE_NAMESPACE_END
