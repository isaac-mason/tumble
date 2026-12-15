#pragma once

#include "tumble/physics/ccd.h"
#include "tumble/physics/collision/cast_shape_vs_shape.h"

TUMBLE_NAMESPACE_BEGIN

namespace ccd {

void add_toi_hit(CastShapeCollector &collector, const CastShapeHit &hit, uint32_t ordinal);

}

namespace linear_angular_cast {

constexpr float SAFETY_FACTOR = 0.5f;

bool fast_body(const BodySim &sim, const BodyState &state, Vec3f travel, float dt, float inner_radius, float sleep_speed);
bool fast_shape(const Shape *shape, const toi::Sweep &sweep);
bool supports_mover(const Shape *shape);
float angular_reach(float radius, Quatf start, Quatf end);
AABox translated_bounds(const AABox &start, Vec3f displacement, float padding);
AABox sweep_bounds(const toi::Sweep &sweep, const AABox &start, float radius, float reach);
bool visit_pair(CastShapeCollector &collector, CCD::Result &result, const CastShapeSettings &settings, float tolerance,
                const Shape *shape_a, const CCD::Path &a, const Shape *shape_b, const CCD::Path &b);

}

TUMBLE_NAMESPACE_END
