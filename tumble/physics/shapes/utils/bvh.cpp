#include "tumble/physics/shapes/utils/bvh.h"
#include "tumble/physics/collision/cast_utils.h"

TUMBLE_NAMESPACE_BEGIN

namespace bvh {

bool node_intersects_ray(const BvhNode *nodes, int32_t node, Vec3f origin, Vec3f direction, float near, float far) {
    return near <= far && cast_utils::ray_hits_box3({vec3f::scale_and_add(origin, direction, near), direction, far - near},
                                                   aabox::load(nodes[node].bounds));
}

}  // namespace bvh

TUMBLE_NAMESPACE_END
