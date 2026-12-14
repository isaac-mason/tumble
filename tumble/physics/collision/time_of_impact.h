#pragma once

#include "tumble/math/transform.h"
#include "tumble/physics/collision/convex_manifold.h"

TUMBLE_NAMESPACE_BEGIN

namespace toi {

constexpr float TOLERANCE = 0.25f * convex_manifold::LINEAR_SLOP;
constexpr float PADDING = convex_manifold::LINEAR_SLOP + TOLERANCE;

struct Sweep {
    Vec3f center;
    Vec3f displacement;
    Quatf start;
    Quatf end;
};

struct ToiProxy {
    Support &core;
    uint32_t count;
    Transform local = transform::identity();
};

enum class State { FAILED, OVERLAPPED, SEPARATED, HIT };

struct ToiResult {
    State state;
    float fraction;
    float distance;
    Vec3f normal;
    Vec3f point_a;
    Vec3f point_b;
    uint32_t distances;
    uint32_t roots;
    uint32_t push_backs;
};

Quatf rotation_at(const Sweep &sweep, float t);
Transform pose_at(const Sweep &sweep, const Transform &local, float t);
Vec3f point_motion(const Sweep &sweep, Vec3f point, float t);
ToiResult time_of_impact(const Sweep &a, const ToiProxy &proxy_a, const Sweep &b, const ToiProxy &proxy_b, float limit = 1.0f);
ToiResult cast_plane(const Sweep &a, const ToiProxy &proxy_a, Plane plane);

}

TUMBLE_NAMESPACE_END
