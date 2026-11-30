#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/collision/polytope.h"
#include "tumble/physics/shapes/shapes.h"

TUMBLE_NAMESPACE_BEGIN

// an axis-aligned box about its centre

struct BoxShape : Shape {
    static constexpr ShapeType TYPE = ShapeType::BOX;
    Vec3f half_extents;
    float density;
    /** the box at unit scale */
    Polytope polytope;
};

struct BoxShapeSettings {
    Vec3f half_extents;
    float density = shapes::DEFAULT_SHAPE_DENSITY;
    int32_t material_id = -1;
};

namespace box {

Shape *create(const BoxShapeSettings &settings);
/** after the fields changed: the bounds, volume and polytope recomputed */
void update(Shape *shape);

void compute_mass_properties(MassProperties &out, const Shape *shape);
void get_surface_normal(SurfaceNormalResult &io, const Shape *shape, SubShapeId sub_shape_id);
/** the face whose outward normal is most opposed to `direction` */
void get_supporting_face(SupportingFaceResult &io, Vec3f direction, const Shape *shape, SubShapeId sub_shape_id);
float get_inner_radius(const Shape *shape);
void set_support(Support &out, const Shape *shape, Vec3f scale);

/**
 * analytic ray vs box (slab test) against the sharp box of |scale| * half extents, the geometry the gjk ray casts against;
 * reports the entry behind treat_convex_as_solid, the exit when collide_with_backfaces_convex
 */
void cast_ray_vs_box(CastRayCollector &collector, const CastRaySettings &settings, const Rayf &ray,
                     const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform);
void collide_point_vs_box(CollidePointCollector &collector, const CollidePointSettings &settings,
                          Vec3f point, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                          const Transform &transform_b);

ShapeDef def();

}  // namespace box

TUMBLE_NAMESPACE_END
