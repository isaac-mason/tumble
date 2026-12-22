#pragma once

#include "tumble/math/simd.h"
#include "tumble/physics/constraints/body_state.h"

TUMBLE_NAMESPACE_BEGIN

namespace body_lanes {

struct W3 {
    V128 x;
    V128 y;
    V128 z;
};

inline W3 add(const W3 &a, const W3 &b) { return {v4f::add(a.x, b.x), v4f::add(a.y, b.y), v4f::add(a.z, b.z)}; }
inline W3 sub(const W3 &a, const W3 &b) { return {v4f::sub(a.x, b.x), v4f::sub(a.y, b.y), v4f::sub(a.z, b.z)}; }
inline W3 scale(const W3 &a, V128 s) { return {v4f::mul(a.x, s), v4f::mul(a.y, s), v4f::mul(a.z, s)}; }
inline V128 dot(const W3 &a, const W3 &b) { return v4f::add(v4f::add(v4f::mul(a.x, b.x), v4f::mul(a.y, b.y)), v4f::mul(a.z, b.z)); }
inline W3 cross(const W3 &a, const W3 &b) {
    return {v4f::sub(v4f::mul(a.y, b.z), v4f::mul(a.z, b.y)), v4f::sub(v4f::mul(a.z, b.x), v4f::mul(a.x, b.z)),
            v4f::sub(v4f::mul(a.x, b.y), v4f::mul(a.y, b.x))};
}

struct WQuat {
    W3 xyz;
    V128 w;
};

inline void transpose(V128 r0, V128 r1, V128 r2, V128 r3, V128 &x, V128 &y, V128 &z, V128 &w) {
    const V128 t0 = v4f::shuffle2<0, 1, 4, 5>(r0, r1);
    const V128 t1 = v4f::shuffle2<2, 3, 6, 7>(r0, r1);
    const V128 t2 = v4f::shuffle2<0, 1, 4, 5>(r2, r3);
    const V128 t3 = v4f::shuffle2<2, 3, 6, 7>(r2, r3);
    x = v4f::shuffle2<0, 2, 4, 6>(t0, t2);
    y = v4f::shuffle2<1, 3, 5, 7>(t0, t2);
    z = v4f::shuffle2<0, 2, 4, 6>(t1, t3);
    w = v4f::shuffle2<1, 3, 5, 7>(t1, t3);
}

template <Vec3f BodyState::*FIELD>
inline W3 gather(const BodyState *states, const uint32_t *slots) {
    V128 x, y, z, w;
    transpose((states[slots[0]].*FIELD).v, (states[slots[1]].*FIELD).v, (states[slots[2]].*FIELD).v, (states[slots[3]].*FIELD).v, x, y, z, w);
    return {x, y, z};
}

template <Vec3f BodyState::*FIELD>
inline void scatter(BodyState *states, const uint32_t *slots, const W3 &v) {
    V128 r0, r1, r2, r3;
    transpose(v.x, v.y, v.z, v.z, r0, r1, r2, r3);
    (states[slots[0]].*FIELD).v = r0;
    (states[slots[1]].*FIELD).v = r1;
    (states[slots[2]].*FIELD).v = r2;
    (states[slots[3]].*FIELD).v = r3;
}

inline W3 gather3(Vec3f a, Vec3f b, Vec3f c, Vec3f d) {
    V128 x, y, z, w;
    transpose(a.v, b.v, c.v, d.v, x, y, z, w);
    return {x, y, z};
}

inline W3 mask3(const W3 &a, V128 mask) { return {v4f::bit_and(a.x, mask), v4f::bit_and(a.y, mask), v4f::bit_and(a.z, mask)}; }

template <typename T>
inline V128 gather_scalar(const T *const values[4], float T::*field) {
    return v4f::make(values[0]->*field, values[1]->*field, values[2]->*field, values[3]->*field);
}

template <typename T>
inline W3 gather_vector(const T *const values[4], Float3 T::*field) {
    return gather3(vec3f::load(values[0]->*field), vec3f::load(values[1]->*field), vec3f::load(values[2]->*field), vec3f::load(values[3]->*field));
}

inline WQuat gather_quat(Quatf a, Quatf b, Quatf c, Quatf d) {
    WQuat q;
    transpose(a.v, b.v, c.v, d.v, q.xyz.x, q.xyz.y, q.xyz.z, q.w);
    return q;
}

inline WQuat gather_rotation(const BodyState *states, const uint32_t *slots) {
    return gather_quat(states[slots[0]].rotation, states[slots[1]].rotation, states[slots[2]].rotation, states[slots[3]].rotation);
}

inline void scatter_rotation(BodyState *states, const WQuat &q) {
    transpose(q.xyz.x, q.xyz.y, q.xyz.z, q.w, states[0].rotation.v, states[1].rotation.v, states[2].rotation.v, states[3].rotation.v);
}

}

TUMBLE_NAMESPACE_END
