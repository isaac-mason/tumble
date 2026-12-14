#pragma once

#include "tumble/physics/collision/time_of_impact.h"

TUMBLE_NAMESPACE_BEGIN

namespace toi {

struct VertexPair {
    Vec3f a;
    Vec3f b;
};

struct DistanceCache {
    VertexPair pairs[3];
    uint32_t size;
    float metric;
};

struct Distance {
    Vec3f point_a, point_b, normal;
    float distance;
};

Vec3f extremum(const ToiProxy &proxy, Vec3f direction);
Distance distance_between(DistanceCache &cache, const ToiProxy &a, const ToiProxy &b, const Mat4f &relative);

}

TUMBLE_NAMESPACE_END
