#pragma once

#include "tumble/config.h"
#include "tumble/math/types.h"

TUMBLE_NAMESPACE_BEGIN

/** a body's velocities and its motion so far this step, one cache line, which the solver reads and writes in place of the body */
struct BodyState {
    Vec3f linear_velocity;
    Vec3f angular_velocity;
    Vec3f position;
    Quatf rotation;
};

TUMBLE_NAMESPACE_END
