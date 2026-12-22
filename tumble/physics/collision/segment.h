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

struct Slab4 {
    V128 origin;
    V128 inverse;
    V128 grow;
    V128 whole;
};

struct Ray4 {
    Slab4 axes[3];
    bool reversed[3];
};

struct Planes4 {
    const float *x;
    const float *y;
    const float *z;
};

struct Hits4 {
    V128 entry;
    V128 mask;
};

template <int axis>
inline void set_slab4(Ray4 &out, const Ray &ray, V128 grow) {
    const float inverse = v4f::lane<axis>(ray.inverse);
    const bool reversed = inverse < 0.0f;
    const float reach = v4f::lane<axis>(grow);
    out.reversed[axis] = reversed;
    out.axes[axis] = {v4f::shuffle<axis, axis, axis, axis>(ray.origin), v4f::splat(inverse == 0.0f ? scalar::FLOAT_MAX : inverse),
                      v4f::splat(reversed ? -reach : reach), v4f::splat(inverse == 0.0f ? 1.0f : 0.0f)};
}

inline Ray4 make4(const Ray &ray, V128 grow) {
    Ray4 out;
    set_slab4<0>(out, ray, grow);
    set_slab4<1>(out, ray, grow);
    set_slab4<2>(out, ray, grow);
    return out;
}

inline V128 enter4(const Slab4 &slab, V128 near_plane) {
    return v4f::mul(v4f::sub(v4f::sub(near_plane, slab.grow), slab.origin), slab.inverse);
}

inline V128 leave4(const Slab4 &slab, V128 far_plane) {
    return v4f::add(v4f::mul(v4f::sub(v4f::add(far_plane, slab.grow), slab.origin), slab.inverse), slab.whole);
}

inline Hits4 hits4(const Ray4 &ray, const Planes4 &near, const Planes4 &far, float limit) {
    const V128 x = enter4(ray.axes[0], v4f::load4(near.x)), to_x = leave4(ray.axes[0], v4f::load4(far.x));
    const V128 y = enter4(ray.axes[1], v4f::load4(near.y)), to_y = leave4(ray.axes[1], v4f::load4(far.y));
    const V128 z = enter4(ray.axes[2], v4f::load4(near.z)), to_z = leave4(ray.axes[2], v4f::load4(far.z));
    const V128 entry = v4f::max(v4f::max(v4f::zero(), x), v4f::max(y, z));
    const V128 exit = v4f::min(v4f::min(v4f::splat(1.0f), to_x), v4f::min(to_y, to_z));
    return {entry, v4f::bit_and(v4f::le(entry, exit), v4f::lt(entry, v4f::splat(limit)))};
}

}
TUMBLE_NAMESPACE_END
