#pragma once

#include "tumble/config.h"
#include "tumble/math/scalar.h"

TUMBLE_NAMESPACE_BEGIN

// a soft constraint's scales for one substep (catto, "solver2d" and box2d v3's b2Softness): the impulse is
// mass_scale * (the rigid impulse + the impulse closing bias_rate * C) - impulse_scale * the accumulated impulse

struct Softness {
    /** 1/s: the velocity that closes the position error C is bias_rate * C */
    float bias_rate;
    float mass_scale;
    float impulse_scale;
};

namespace softness {

inline Softness rigid() { return {0.0f, 1.0f, 0.0f}; }

/** hertz 0 is rigid */
inline Softness make(float hertz, float damping_ratio, float substep_time) {
    if (hertz == 0.0f) return rigid();
    const float omega = 2.0f * scalar::PI * hertz;
    const float a1 = 2.0f * damping_ratio + substep_time * omega;
    const float a2 = substep_time * omega * a1;
    const float a3 = 1.0f / (1.0f + a2);
    return {omega / a1, a2 * a3, a3};
}

}  // namespace softness

TUMBLE_NAMESPACE_END
