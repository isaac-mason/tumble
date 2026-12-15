#pragma once

#include "tumble/math/mat4f.h"
#include "math/storage/vec3f.h"
#include "math/storage/vec4f.h"
#include "math/storage/quatf.h"

TUMBLE_NAMESPACE_BEGIN

namespace mat4f {

inline Float4x4 create() { return {{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}}; }
inline Float4x4 from_values(float m00, float m01, float m02, float m03, float m10, float m11, float m12, float m13, float m20,
                         float m21, float m22, float m23, float m30, float m31, float m32, float m33) {
    return {{m00, m01, m02, m03, m10, m11, m12, m13, m20, m21, m22, m23, m30, m31, m32, m33}};
}

inline Float4x4 &copy(Float4x4 &out, const Float4x4 &a) {
    out = a;
    return out;
}

inline Float4x4 &set(Float4x4 &out, float m00, float m01, float m02, float m03, float m10, float m11, float m12, float m13,
                  float m20, float m21, float m22, float m23, float m30, float m31, float m32, float m33) {
    out.m[0] = m00;
    out.m[1] = m01;
    out.m[2] = m02;
    out.m[3] = m03;
    out.m[4] = m10;
    out.m[5] = m11;
    out.m[6] = m12;
    out.m[7] = m13;
    out.m[8] = m20;
    out.m[9] = m21;
    out.m[10] = m22;
    out.m[11] = m23;
    out.m[12] = m30;
    out.m[13] = m31;
    out.m[14] = m32;
    out.m[15] = m33;
    return out;
}

inline Float4x4 &identity(Float4x4 &out) { return set(out, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1); }
inline Float4x4 &zero(Float4x4 &out) { return set(out, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0); }

/** column i as a lane. */
inline V128 col(const Float4x4 &a, int i) { return v4f::load4(&a.m[i * 4]); }
inline void set_col(Float4x4 &out, int i, V128 v) { v4f::store4(&out.m[i * 4], v); }

inline Float4x4 &transpose(Float4x4 &out, const Float4x4 &a) {
    if (&out == &a) {
        const float a01 = a.m[1], a02 = a.m[2], a03 = a.m[3];
        const float a12 = a.m[6], a13 = a.m[7], a23 = a.m[11];
        out.m[1] = a.m[4];
        out.m[2] = a.m[8];
        out.m[3] = a.m[12];
        out.m[4] = a01;
        out.m[6] = a.m[9];
        out.m[7] = a.m[13];
        out.m[8] = a02;
        out.m[9] = a12;
        out.m[11] = a.m[14];
        out.m[12] = a03;
        out.m[13] = a13;
        out.m[14] = a23;
        return out;
    }
    return set(out, a.m[0], a.m[4], a.m[8], a.m[12], a.m[1], a.m[5], a.m[9], a.m[13], a.m[2], a.m[6], a.m[10], a.m[14],
               a.m[3], a.m[7], a.m[11], a.m[15]);
}

/** false, out untouched, for a singular matrix. */
inline bool invert(Float4x4 &out, const Float4x4 &a) {
    Float4x4 inv;
    for (int i = 0; i < 4; i++) {
        const float *x = &a.m[i == 0 ? 4 : 0];
        const float *y = &a.m[i <= 1 ? 8 : 4];
        const float *z = &a.m[i <= 2 ? 12 : 8];
        const auto minor = [&](int j, int k) { return y[j] * z[k] - z[j] * y[k]; };
        const float sign = i % 2 == 0 ? 1.0f : -1.0f;
        inv.m[i] = sign * (x[1] * minor(2, 3) - x[2] * minor(1, 3) + x[3] * minor(1, 2));
        inv.m[i + 4] = -sign * (x[0] * minor(2, 3) - x[2] * minor(0, 3) + x[3] * minor(0, 2));
        inv.m[i + 8] = sign * (x[0] * minor(1, 3) - x[1] * minor(0, 3) + x[3] * minor(0, 1));
        inv.m[i + 12] = -sign * (x[0] * minor(1, 2) - x[1] * minor(0, 2) + x[2] * minor(0, 1));
    }
    const float det = a.m[0] * inv.m[0] + a.m[1] * inv.m[4] + a.m[2] * inv.m[8] + a.m[3] * inv.m[12];
    if (det == 0.0f) return false;
    const float inv_det = 1.0f / det;
    for (int i = 0; i < 16; i++) out.m[i] = inv.m[i] * inv_det;
    return true;
}

/** inverts the upper 3x3 and clears the rest to identity; false, out untouched, when singular. */
inline bool invert3x3(Float4x4 &out, const Float4x4 &a) {
    const float a00 = a.m[0], a01 = a.m[1], a02 = a.m[2];
    const float a10 = a.m[4], a11 = a.m[5], a12 = a.m[6];
    const float a20 = a.m[8], a21 = a.m[9], a22 = a.m[10];
    const float b01 = a22 * a11 - a12 * a21;
    const float b11 = -a22 * a10 + a12 * a20;
    const float b21 = a21 * a10 - a11 * a20;
    float det = a00 * b01 + a01 * b11 + a02 * b21;
    if (det == 0.0f) return false;
    det = 1.0f / det;
    set(out, b01 * det, (-a22 * a01 + a02 * a21) * det, (a12 * a01 - a02 * a11) * det, 0, b11 * det,
        (a22 * a00 - a02 * a20) * det, (-a12 * a00 + a02 * a10) * det, 0, b21 * det, (-a21 * a00 + a01 * a20) * det,
        (a11 * a00 - a01 * a10) * det, 0, 0, 0, 0, 1);
    return true;
}

inline float determinant(const Float4x4 &a) {
    const float m00 = a.m[0], m01 = a.m[1], m02 = a.m[2], m03 = a.m[3];
    const float m10 = a.m[4], m11 = a.m[5], m12 = a.m[6], m13 = a.m[7];
    const float m20 = a.m[8], m21 = a.m[9], m22 = a.m[10], m23 = a.m[11];
    const float m30 = a.m[12], m31 = a.m[13], m32 = a.m[14], m33 = a.m[15];
    const float a2323 = m22 * m33 - m23 * m32;
    const float a1323 = m21 * m33 - m23 * m31;
    const float a1223 = m21 * m32 - m22 * m31;
    const float a0323 = m20 * m33 - m23 * m30;
    const float a0223 = m20 * m32 - m22 * m30;
    const float a0123 = m20 * m31 - m21 * m30;
    return m00 * (m11 * a2323 - m12 * a1323 + m13 * a1223) - m01 * (m10 * a2323 - m12 * a0323 + m13 * a0223) +
           m02 * (m10 * a1323 - m11 * a0323 + m13 * a0123) - m03 * (m10 * a1223 - m11 * a0223 + m12 * a0123);
}

/** a * b; out may alias either. */
inline Float4x4 &multiply(Float4x4 &out, const Float4x4 &a, const Float4x4 &b) {
    const V128 a0 = col(a, 0), a1 = col(a, 1), a2 = col(a, 2), a3 = col(a, 3);
    for (int j = 0; j < 4; j++) {
        const float *bj = &b.m[j * 4];
        V128 r = v4f::mul(a0, v4f::splat(bj[0]));
        r = v4f::mul_add(a1, v4f::splat(bj[1]), r);
        r = v4f::mul_add(a2, v4f::splat(bj[2]), r);
        r = v4f::mul_add(a3, v4f::splat(bj[3]), r);
        set_col(out, j, r);
    }
    return out;
}

/** the upper 3x3 of a times the upper 3x3 of b, the rest identity. */
inline Float4x4 &multiply3x3(Float4x4 &out, const Float4x4 &a, const Float4x4 &b) {
    const V128 a0 = col(a, 0), a1 = col(a, 1), a2 = col(a, 2);
    for (int j = 0; j < 3; j++) {
        const float *bj = &b.m[j * 4];
        V128 r = v4f::mul(a0, v4f::splat(bj[0]));
        r = v4f::mul_add(a1, v4f::splat(bj[1]), r);
        r = v4f::mul_add(a2, v4f::splat(bj[2]), r);
        set_col(out, j, v4f::set_lane<3>(r, 0.0f));
    }
    set_col(out, 3, v4f::make(0, 0, 0, 1));
    return out;
}

/** the upper 3x3 of a times the transpose of the upper 3x3 of b, the rest identity. */
inline Float4x4 &multiply3x3_right_transposed(Float4x4 &out, const Float4x4 &a, const Float4x4 &b) {
    const V128 a0 = col(a, 0), a1 = col(a, 1), a2 = col(a, 2);
    for (int j = 0; j < 3; j++) {
        V128 r = v4f::mul(a0, v4f::splat(b.m[j]));
        r = v4f::mul_add(a1, v4f::splat(b.m[4 + j]), r);
        r = v4f::mul_add(a2, v4f::splat(b.m[8 + j]), r);
        set_col(out, j, v4f::set_lane<3>(r, 0.0f));
    }
    set_col(out, 3, v4f::make(0, 0, 0, 1));
    return out;
}

/** the transpose of the upper 3x3 of mat times vec. */
inline Float3 &multiply3x3_transposed_vec(Float3 &out, const Float4x4 &mat, const Float3 &vec) {
    out.x = mat.m[0] * vec.x + mat.m[1] * vec.y + mat.m[2] * vec.z;
    out.y = mat.m[4] * vec.x + mat.m[5] * vec.y + mat.m[6] * vec.z;
    out.z = mat.m[8] * vec.x + mat.m[9] * vec.y + mat.m[10] * vec.z;
    return out;
}

/** the upper 3x3 of mat times vec. */
inline Float3 &multiply3x3_vec(Float3 &out, const Float4x4 &mat, const Float3 &vec) {
    V128 r = v4f::mul(col(mat, 0), v4f::splat(vec.x));
    r = v4f::mul_add(col(mat, 1), v4f::splat(vec.y), r);
    r = v4f::mul_add(col(mat, 2), v4f::splat(vec.z), r);
    v4f::store3(&out.x, r);
    return out;
}

/** a translated by v (a * T(v)). */
inline Float4x4 &translate(Float4x4 &out, const Float4x4 &a, const Float3 &v) {
    const Float4x4 t = from_values(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, v.x, v.y, v.z, 1);
    return multiply(out, a, t);
}

inline Float4x4 &from_scaling(Float4x4 &out, const Float3 &v) {
    return set(out, v.x, 0, 0, 0, 0, v.y, 0, 0, 0, 0, v.z, 0, 0, 0, 0, 1);
}

/** a scaled by v (a * S(v)). */
inline Float4x4 &scale(Float4x4 &out, const Float4x4 &a, const Float3 &v) {
    Float4x4 s;
    return multiply(out, a, from_scaling(s, v));
}

inline Float4x4 &from_rotation_translation(Float4x4 &out, const Float4 &q, const Float3 &v) {
    const float x2 = q.x + q.x, y2 = q.y + q.y, z2 = q.z + q.z;
    const float xx = q.x * x2, xy = q.x * y2, xz = q.x * z2;
    const float yy = q.y * y2, yz = q.y * z2, zz = q.z * z2;
    const float wx = q.w * x2, wy = q.w * y2, wz = q.w * z2;
    return set(out, 1.0f - (yy + zz), xy + wz, xz - wy, 0, xy - wz, 1.0f - (xx + zz), yz + wx, 0, xz + wy, yz - wx,
               1.0f - (xx + yy), 0, v.x, v.y, v.z, 1);
}

inline Float3 &get_translation(Float3 &out, const Float4x4 &mat) {
    out.x = mat.m[12];
    out.y = mat.m[13];
    out.z = mat.m[14];
    return out;
}

inline Float4x4 &from_rotation_translation_scale(Float4x4 &out, const Float4 &q, const Float3 &v, const Float3 &s) {
    from_rotation_translation(out, q, v);
    for (int i = 0; i < 3; i++) {
        out.m[i] *= s.x;
        out.m[i + 4] *= s.y;
        out.m[i + 8] *= s.z;
    }
    return out;
}

inline Float4x4 &from_quat(Float4x4 &out, const Float4 &q) { return from_rotation_translation(out, q, {}); }

inline Float4 point4(const Float4x4 &m, const Float3 &v) {
    const auto row = [&](int i) { return m.m[i] * v.x + m.m[4 + i] * v.y + m.m[8 + i] * v.z + m.m[12 + i]; };
    return {row(0), row(1), row(2), row(3)};
}

inline Float4x4 &add(Float4x4 &out, const Float4x4 &a, const Float4x4 &b) {
    for (int i = 0; i < 4; i++) set_col(out, i, v4f::add(col(a, i), col(b, i)));
    return out;
}

inline Float4x4 &subtract(Float4x4 &out, const Float4x4 &a, const Float4x4 &b) {
    for (int i = 0; i < 4; i++) set_col(out, i, v4f::sub(col(a, i), col(b, i)));
    return out;
}

inline Float4x4 &multiply_scalar(Float4x4 &out, const Float4x4 &a, float b) {
    const V128 s = v4f::splat(b);
    for (int i = 0; i < 4; i++) set_col(out, i, v4f::mul(col(a, i), s));
    return out;
}

inline bool exact_equals(const Float4x4 &a, const Float4x4 &b) {
    for (int i = 0; i < 16; i++) {
        if (a.m[i] != b.m[i]) return false;
    }
    return true;
}

}  // namespace mat4f

TUMBLE_NAMESPACE_END
