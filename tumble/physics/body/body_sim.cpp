#include "tumble/physics/body/body_sim.h"

#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"

TUMBLE_NAMESPACE_BEGIN

namespace body_sim {

BodySim create(uint32_t body_index) {
    BodySim out;
    out.position = vec3f::zero();
    out.quaternion = quatf::identity();
    out.center_of_mass_position = vec3f::zero();
    out.max_extent = vec3f::zero();
    out.aabb = aabox::empty();
    out.convex_reach = -1.0f;
    out.ccd_body_index = -1;
    out.body_index = body_index;
    out.motion = motion_properties::create();
    return out;
}

}  // namespace body_sim

TUMBLE_NAMESPACE_END
