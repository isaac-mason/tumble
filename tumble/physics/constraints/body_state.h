#pragma once

#include "tumble/config.h"
#include "tumble/math/quatf.h"
#include "tumble/math/types.h"
#include "tumble/math/vec3f.h"

TUMBLE_NAMESPACE_BEGIN

/**
 * an awake body's velocities and its motion so far this step, one cache line, which the solver reads and writes in place: the
 * awake solver set holds one per body, parallel to its sims
 */
struct BodyState {
    Vec3f linear_velocity;
    Vec3f angular_velocity;
    Vec3f position;
    Quatf rotation;
};

namespace body_state {

inline void clear_motion(BodyState &state) {
    state.position = vec3f::zero();
    state.rotation = quatf::identity();
}

/** no velocity and no motion yet this step */
inline BodyState at_rest() { return {vec3f::zero(), vec3f::zero(), vec3f::zero(), quatf::identity()}; }

}  // namespace body_state

TUMBLE_NAMESPACE_END
