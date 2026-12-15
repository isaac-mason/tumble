#pragma once

#include "tumble/math/vec4f.h"

TUMBLE_NAMESPACE_BEGIN

namespace vec4f {

inline Float4 &store(Float4 &out, V128 v) {
    v4f::store4(&out.x, v);
    return out;
}

inline Float4 &scale(Float4 &out, const Float4 &a, float b) { return store(out, v4f::mul(v4f::load4(&a.x), v4f::splat(b))); }
inline float dot(const Float4 &a, const Float4 &b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }
inline float squared_length(const Float4 &a) { return dot(a, a); }
inline Float4 &normalize(Float4 &out, const Float4 &a) { return scale(out, a, 1.0f / scalar::sqrt(squared_length(a))); }

}  // namespace vec4f

TUMBLE_NAMESPACE_END
