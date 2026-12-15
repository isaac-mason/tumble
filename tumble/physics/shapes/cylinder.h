#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/shapes/shapes.h"

TUMBLE_NAMESPACE_BEGIN

// a cylinder about the y axis as a convex hull: a prism of `sides` sides, which collides as every polytope does

namespace cylinder {

constexpr uint32_t MIN_SIDES = 3;
constexpr uint32_t MAX_SIDES = 32;
constexpr uint32_t DEFAULT_SIDES = 16;

}  // namespace cylinder

struct CylinderShapeSettings {
    float half_height;
    float radius;
    /** clamped to [cylinder::MIN_SIDES, cylinder::MAX_SIDES] */
    uint32_t sides = cylinder::DEFAULT_SIDES;
    float density = shapes::DEFAULT_SHAPE_DENSITY;
    int32_t material_id = -1;
};

namespace cylinder {

/** a convex hull shape, its vertices on the rims of the caps; null when the cylinder is degenerate */
Shape *create(const CylinderShapeSettings &settings);

}  // namespace cylinder

TUMBLE_NAMESPACE_END
