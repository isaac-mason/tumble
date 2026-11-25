#pragma once

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/collision/cast_ray_vs_shape.h"
#include "tumble/physics/collision/cast_shape_vs_shape.h"
#include "tumble/physics/collision/collide_point_vs_shape.h"
#include "tumble/physics/collision/collide_shape_vs_shape.h"

TUMBLE_NAMESPACE_BEGIN

struct Shape;
struct InternalEdgeRemovingCollector;

// the query entry points: a ray or a point goes to the shape's own def, a pair of shapes to the pair's entry in the
// collide or cast table; a pair with no entry is no collision

namespace narrowphase {

void cast_ray_vs_shape(CastRayCollector &collector, const CastRaySettings &settings, const Rayf &ray,
                       const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform);

/** sweeps a by displacement_a (world space) against b */
void cast_shape_vs_shape(CastShapeCollector &collector, const CastShapeSettings &settings, const Shape *shape_a,
                         const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, Vec3f displacement_a,
                         const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b);

void collide_shape_vs_shape(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                            const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                            const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b);

/**
 * collide_shape_vs_shape with enhanced internal edge removal, against the ghost collisions a shape sliding across the
 * internal edges of a mesh or compound gets: the settings are copied with collect_faces on and active edges only off
 * (the algorithm needs every edge and the faces), the collector is wrapped by an InternalEdgeRemovingCollector, and the
 * held back hits are flushed into it after the collision
 */
void collide_shape_vs_shape_with_internal_edge_removal(CollideShapeCollector &collector,
                                                       const CollideShapeSettings &settings, const Shape *shape_a,
                                                       const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                                       const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                                                       const Transform &transform_b);

/** as above through a wrapper the caller keeps, which `set`s it for this collision: one that lives on keeps what it grew to */
void collide_shape_vs_shape_with_internal_edge_removal(InternalEdgeRemovingCollector &wrapper, CollideShapeCollector &collector,
                                                       const CollideShapeSettings &settings, const Shape *shape_a,
                                                       const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                                                       const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                                                       const Transform &transform_b);

void collide_point_vs_shape(CollidePointCollector &collector, const CollidePointSettings &settings,
                            Vec3f point, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                            const Transform &transform_b);

}  // namespace narrowphase

TUMBLE_NAMESPACE_END
