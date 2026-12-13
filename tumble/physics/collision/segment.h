#pragma once

#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"

TUMBLE_NAMESPACE_BEGIN

namespace segment {

struct Ray {
    V128 origin;
    V128 inverse;
    V128 parallel;
};

inline float reciprocal(float d) { return d > 1e-30f || d < -1e-30f ? 1.0f / d : 0.0f; }

inline Vec3f inverse(Vec3f displacement) {
    return vec3f::make(reciprocal(vec3f::x(displacement)), reciprocal(vec3f::y(displacement)), reciprocal(vec3f::z(displacement)));
}

inline Ray make(Vec3f origin, Vec3f displacement) {
    const V128 inv = inverse(displacement).v;
    return {origin.v, inv, v4f::eq(inv, v4f::zero())};
}

struct Interval {
    V128 near;
    V128 far;
    V128 miss;
};

inline Interval slab(const Ray &ray, V128 lo, V128 hi) {
    const V128 outside = v4f::bit_or(v4f::lt(ray.origin, lo), v4f::gt(ray.origin, hi));
    const V128 miss = v4f::bit_or(v4f::gt(lo, hi), v4f::bit_and(ray.parallel, outside));
    const V128 a = v4f::mul(v4f::sub(lo, ray.origin), ray.inverse);
    const V128 b = v4f::mul(v4f::sub(hi, ray.origin), ray.inverse);
    const V128 ordered = v4f::lt(a, b);
    return {v4f::select(v4f::zero(), v4f::select(a, b, ordered), ray.parallel),
            v4f::select(v4f::splat(1.0f), v4f::select(b, a, ordered), ray.parallel), miss};
}

inline float entry(const Ray &ray, V128 lo, V128 hi) {
    const Interval t = slab(ray, lo, hi);
    if (v4f::bitmask(t.miss) & 7u) return scalar::INF;
    const float near = scalar::max(scalar::max(0.0f, v4f::lane<0>(t.near)), scalar::max(v4f::lane<1>(t.near), v4f::lane<2>(t.near)));
    const float far = scalar::min(scalar::min(1.0f, v4f::lane<0>(t.far)), scalar::min(v4f::lane<1>(t.far), v4f::lane<2>(t.far)));
    return far < near ? scalar::INF : near;
}

template <int axis>
inline Ray splat(const Ray &ray) {
    return {v4f::shuffle<axis, axis, axis, axis>(ray.origin), v4f::shuffle<axis, axis, axis, axis>(ray.inverse),
            v4f::shuffle<axis, axis, axis, axis>(ray.parallel)};
}

inline V128 entry4(const Ray &ray, V128 min_x, V128 min_y, V128 min_z, V128 max_x, V128 max_y, V128 max_z) {
    const Interval x = slab(splat<0>(ray), min_x, max_x);
    const Interval y = slab(splat<1>(ray), min_y, max_y);
    const Interval z = slab(splat<2>(ray), min_z, max_z);
    const V128 near = v4f::max(v4f::max(v4f::zero(), x.near), v4f::max(y.near, z.near));
    const V128 far = v4f::min(v4f::min(v4f::splat(1.0f), x.far), v4f::min(y.far, z.far));
    const V128 miss = v4f::bit_or(v4f::bit_or(x.miss, y.miss), v4f::bit_or(z.miss, v4f::lt(far, near)));
    return v4f::select(v4f::splat(scalar::INF), near, miss);
}

}
TUMBLE_NAMESPACE_END
