#pragma once

#include <stdint.h>
#include "tumble/config.h"
#ifdef TUMBLE_SIMD_NEON
#include <arm_neon.h>
#endif

TUMBLE_NAMESPACE_BEGIN

namespace scalar {

constexpr float PI = 3.14159265358979323846f;
constexpr float DEGREES_TO_RADIANS = PI / 180.0f;
constexpr float FLOAT_MAX = __FLT_MAX__;
constexpr float INF = __builtin_inff();
constexpr float FLOAT_MIN_NORMAL = __FLT_MIN__;
constexpr float FLOAT_EPSILON = __FLT_EPSILON__;

inline float sqrt(float x) { return __builtin_sqrtf(x); }
inline float abs(float x) { return __builtin_fabsf(x); }
inline float floor(float x) { return __builtin_floorf(x); }
inline float ceil(float x) { return __builtin_ceilf(x); }
// nan propagates and -0 orders below +0; fminf / fmaxf would drop the nan
#ifdef __wasm__
inline float min(float a, float b) { return __builtin_wasm_min_f32(a, b); }
inline float max(float a, float b) { return __builtin_wasm_max_f32(a, b); }
#elif defined(TUMBLE_SIMD_NEON)
inline float min(float a, float b) { return vget_lane_f32(vmin_f32(vdup_n_f32(a), vdup_n_f32(b)), 0); }
inline float max(float a, float b) { return vget_lane_f32(vmax_f32(vdup_n_f32(a), vdup_n_f32(b)), 0); }
#else
inline float min(float a, float b) {
    if (a != a || b != b) return a + b;
    if (a == b) return __builtin_bit_cast(uint32_t, a) >> 31 ? a : b;
    return a < b ? a : b;
}
inline float max(float a, float b) {
    if (a != a || b != b) return a + b;
    if (a == b) return __builtin_bit_cast(uint32_t, a) >> 31 ? b : a;
    return a < b ? b : a;
}
#endif
inline float sign(float x) { return x > 0.0f ? 1.0f : (x < 0.0f ? -1.0f : 0.0f); }

// musl's, the same bits on every host
float sin(float x);
float cos(float x);
float atan(float x);
float atan2(float y, float x);
float acos(float x);

inline float clamp(float value, float lo, float hi) { return min(max(value, lo), hi); }

/** the angle of (x, y) in [-pi, pi] from a minimax polynomial, within 0.0023 degrees of atan2, the same bits on every host; 0 at the origin */
inline float atan2_approximate(float y, float x) {
    if (x == 0.0f && y == 0.0f) return 0.0f;
    const float ax = abs(x);
    const float ay = abs(y);
    const float ratio = (ay < ax ? ay : ax) / (ay > ax ? ay : ax);
    const float s = ratio * ratio;
    const float c = s * ratio;
    const float q = s * s;
    float angle = ((0.024840285f * q + 0.18681418f) * s + (-0.094097948f * q - 0.33213072f)) * c + ratio;
    if (ay > ax) angle = 1.57079637f - angle;
    if (x < 0.0f) angle = 3.14159274f - angle;
    return y < 0.0f ? -angle : angle;
}

}  // namespace scalar

TUMBLE_NAMESPACE_END
