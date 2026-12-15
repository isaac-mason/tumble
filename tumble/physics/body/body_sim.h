#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/aabox.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/motion_properties.h"

TUMBLE_NAMESPACE_BEGIN

/** what the step reads of a body, whichever solver set it is in */
struct BodySim {
    /** at the shape's origin, world space */
    Vec3f position;

    Quatf quaternion;

    /** world space */
    Vec3f center_of_mass_position;

    /** per axis, how far its shape reaches from its centre of mass in its own frame */
    Vec3f max_extent;

    /** world space */
    AABox aabb;

    /** how far its shape reaches from the body's origin when it collides by the convex manifolds, -1 when it does not */
    float convex_reach;

    /** its place in the step's ccd bodies, -1 when it has none */
    int32_t ccd_body_index;

    /** the body's index in Bodies::pool */
    uint32_t body_index;

    MotionProperties motion;
};

namespace body_sim {

/** a body at the origin with no shape: bounds empty, no ccd entry, no mass */
BodySim create(uint32_t body_index);

}  // namespace body_sim

TUMBLE_NAMESPACE_END
