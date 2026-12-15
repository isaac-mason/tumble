#pragma once

#include "tumble/config.h"
#include "tumble/math/scalar.h"
#include "tumble/math/simd.h"
#include "tumble/math/types.h"

TUMBLE_NAMESPACE_BEGIN

namespace vec4f {

inline Vec4f make(float x, float y, float z, float w) { return {v4f::make(x, y, z, w)}; }

inline float x(Vec4f a) { return v4f::lane<0>(a.v); }
inline float y(Vec4f a) { return v4f::lane<1>(a.v); }
inline float z(Vec4f a) { return v4f::lane<2>(a.v); }
inline float w(Vec4f a) { return v4f::lane<3>(a.v); }

inline float dot(Vec4f a, Vec4f b) { return v4f::dot4(a.v, b.v); }
inline float squared_length(Vec4f a) { return dot(a, a); }
inline float length(Vec4f a) { return scalar::sqrt(squared_length(a)); }
inline Vec4f scale(Vec4f a, float s) { return {v4f::mul(a.v, v4f::splat(s))}; }
inline Vec4f normalize(Vec4f a) { return scale(a, 1.0f / length(a)); }

inline Vec4f normalize_or(Vec4f a, Vec4f fallback) {
    const float inv = 1.0f / length(a);
    return __builtin_isfinite(inv) && inv > 0.0f ? scale(a, inv) : fallback;
}

inline Vec4f normalize_or_zero(Vec4f a) { return normalize_or(a, {v4f::zero()}); }

}  // namespace vec4f

TUMBLE_NAMESPACE_END
