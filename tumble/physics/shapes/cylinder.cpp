#include "tumble/physics/shapes/cylinder.h"

#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/shapes/convex_hull.h"

TUMBLE_NAMESPACE_BEGIN

namespace cylinder {

Shape *create(const CylinderShapeSettings &settings) {
    const uint32_t sides = settings.sides < MIN_SIDES ? MIN_SIDES : settings.sides > MAX_SIDES ? MAX_SIDES : settings.sides;
    Vec3f points[2 * MAX_SIDES];
    const float step = 2.0f * scalar::PI / (float)sides;
    for (uint32_t i = 0; i < sides; i++) {
        const float x = settings.radius * scalar::cos(step * (float)i);
        const float z = settings.radius * scalar::sin(step * (float)i);
        points[2 * i] = vec3f::make(x, -settings.half_height, z);
        points[2 * i + 1] = vec3f::make(x, settings.half_height, z);
    }
    ConvexHullShapeSettings hull = {};
    hull.positions = points;
    hull.num_positions = 2 * sides;
    hull.density = settings.density;
    hull.material_id = settings.material_id;
    return convex_hull::create(hull);
}

}  // namespace cylinder

TUMBLE_NAMESPACE_END
