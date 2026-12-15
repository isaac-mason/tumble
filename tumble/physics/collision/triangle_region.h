#pragma once

#include "tumble/math/scalar.h"
#include "tumble/physics/collision/triangle.h"

TUMBLE_NAMESPACE_BEGIN

namespace triangle {

struct Projection {
    float ab, ac;
};

struct Region {
    uint32_t feature;
    float fraction;
    float va, vb, vc;
};

template <typename Project>
inline Region classify(Project project) {
    const auto a = project(0);
    if (a.ab <= 0.0f && a.ac <= 0.0f) return {VERTEX_A, 0, 0, 0, 0};
    const auto b = project(1);
    if (b.ab >= 0.0f && b.ac <= b.ab) return {VERTEX_B, 0, 0, 0, 0};
    if (a.ab * b.ac <= b.ab * a.ac && a.ab >= 0.0f && b.ab <= 0.0f) return {EDGE_AB, a.ab / (a.ab - b.ab), 0, 0, 0};
    const auto c = project(2);
    if (c.ac >= 0.0f && c.ab <= c.ac) return {VERTEX_C, 0, 0, 0, 0};
    if (c.ab * a.ac <= a.ab * c.ac && a.ac >= 0.0f && c.ac <= 0.0f) return {EDGE_AC, a.ac / (a.ac - c.ac), 0, 0, 0};
    const float u = b.ac - b.ab;
    const float v = c.ab - c.ac;
    if (b.ab * c.ac <= c.ab * b.ac && u >= 0.0f && v >= 0.0f) return {EDGE_BC, u / (u + v), 0, 0, 0};
    return {FACE, 0, b.ab * c.ac - c.ab * b.ac, c.ab * a.ac - a.ab * c.ac, a.ab * b.ac - b.ab * a.ac};
}

inline uint32_t closest_region(Vec3f &point, Vec3f a, Vec3f b, Vec3f c, Vec3f ab, Vec3f ac, Vec3f normal, float normal_sq) {
    const Region r = classify([&](int i) {
        const Vec3f relative = vec3f::negate(i == 0 ? a : i == 1 ? b : c);
        return Projection{vec3f::dot(ab, relative), vec3f::dot(ac, relative)};
    });
    switch (r.feature) {
        case VERTEX_A: point = a; break;
        case VERTEX_B: point = b; break;
        case VERTEX_C: point = c; break;
        case EDGE_AB: point = vec3f::scale_and_add(a, ab, r.fraction); break;
        case EDGE_AC: point = vec3f::scale_and_add(a, ac, r.fraction); break;
        case EDGE_BC: point = vec3f::scale_and_add(b, vec3f::subtract(c, b), r.fraction); break;
        default: {
            const Vec3f sum = vec3f::add(vec3f::add(a, b), c);
            point = vec3f::scale(normal, vec3f::dot(sum, normal) / (3.0f * normal_sq));
            break;
        }
    }
    return r.feature;
}

inline uint32_t closest_degenerate(Vec3f &point, Vec3f a, Vec3f b, Vec3f c, Vec3f ac_start, Vec3f ac, bool require_c, float tolerance_sq) {
    point = c;
    float best = vec3f::squared_length(c);
    uint32_t feature = VERTEX_C;
    auto consider = [&](Vec3f candidate, uint32_t id) {
        const float d = vec3f::squared_length(candidate);
        if (d < best) {
            point = candidate;
            feature = id;
            best = d;
        }
    };
    auto edge = [&](Vec3f start, Vec3f delta, uint32_t id) {
        const float length_sq = vec3f::squared_length(delta);
        if (length_sq > tolerance_sq) {
            const float t = scalar::clamp(-vec3f::dot(start, delta) / length_sq, 0.0f, 1.0f);
            consider(vec3f::scale_and_add(start, delta, t), id);
        }
    };
    if (!require_c) {
        consider(a, VERTEX_A);
        consider(b, VERTEX_B);
    }
    edge(ac_start, ac, EDGE_AC);
    edge(b, vec3f::subtract(c, b), EDGE_BC);
    if (!require_c) edge(a, vec3f::subtract(b, a), EDGE_AB);
    return feature;
}

}
TUMBLE_NAMESPACE_END
