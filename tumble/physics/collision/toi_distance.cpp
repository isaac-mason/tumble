#include "tumble/physics/collision/toi_distance.h"

TUMBLE_NAMESPACE_BEGIN

namespace toi {

static Vec3f vertex(const Support &core, uint32_t i) {
    if (core.get_support == support::triangle_support) return core.triangle.vertices[i];
    const float *p = core.hull.soa_points + i;
    const uint32_t n = core.hull.point_stride;
    return vec3f::scale(vec3f::make(*p, p[n], p[2 * n]), core.hull.output_scale);
}

static Vec3f first(const ToiProxy &proxy) {
    const auto &core = proxy.core;
    if (core.get_support == support::hull_support || core.get_support == support::triangle_support) return vertex(core, 0);
    return support::evaluate(proxy.core, vec3f::splat(-1.0f));
}

static uint32_t support_index(const Support &core, Vec3f axis) {
    const auto &hull = core.hull;
    const uint32_t stride = hull.point_stride;
    const float *x = hull.soa_points, *y = x + stride, *z = y + stride;
    const V128 scale = v4f::splat(hull.output_scale);
    const Vec3f origin = vertex(core, 0);
    const V128 ox = v4f::splat(vec3f::x(origin)), oy = v4f::splat(vec3f::y(origin)), oz = v4f::splat(vec3f::z(origin));
    const V128 dx = v4f::splat(vec3f::x(axis)), dy = v4f::splat(vec3f::y(axis)), dz = v4f::splat(vec3f::z(axis));
    V128 maximum = v4f::zero(), indices = v4f::zero();
    V128 index = v4f::make(0, 1, 2, 3);
    for (uint32_t i = 0; i < stride; i += 4) {
        const V128 px = v4f::sub(v4f::mul(v4f::load4(x + i), scale), ox);
        const V128 py = v4f::sub(v4f::mul(v4f::load4(y + i), scale), oy);
        const V128 pz = v4f::sub(v4f::mul(v4f::load4(z + i), scale), oz);
        const V128 value = v4f::add(v4f::add(v4f::mul(px, dx), v4f::mul(py, dy)), v4f::mul(pz, dz));
        indices = v4f::select(index, indices, v4f::gt(value, maximum));
        maximum = v4f::max(maximum, value);
        index = v4f::add(index, v4f::splat(4));
    }
    V128 best = v4f::max(maximum, v4f::shuffle<2, 3, 0, 1>(maximum));
    best = v4f::max(best, v4f::shuffle<1, 0, 3, 2>(best));
    V128 winner = v4f::select(indices, v4f::splat((float)support::MAX_HULL_POINTS), v4f::eq(maximum, best));
    winner = v4f::min(winner, v4f::shuffle<2, 3, 0, 1>(winner));
    return (uint32_t)v4f::lane<0>(v4f::min(winner, v4f::shuffle<1, 0, 3, 2>(winner)));
}

Vec3f extremum(const ToiProxy &proxy, Vec3f direction) {
    const auto &core = proxy.core;
    if (core.get_support == support::hull_support) return vertex(core, support_index(core, direction));
    if (core.get_support == support::triangle_support) {
        const Vec3f *v = core.triangle.vertices;
        const float b = vec3f::dot(direction, vec3f::subtract(v[1], v[0]));
        const float c = vec3f::dot(direction, vec3f::subtract(v[2], v[0]));
        return c > b && c > 0 ? v[2] : b > 0 ? v[1] : v[0];
    }
    return support::evaluate(proxy.core, direction);
}

struct Vertex {
    VertexPair pair;
    Vec3f w;
    float weight;
};

struct Edge {
    float u, v, divisor;

    Edge(Vec3f a, Vec3f b) {
        const Vec3f ab = vec3f::subtract(b, a);
        u = vec3f::dot(b, ab);
        v = -vec3f::dot(a, ab);
        divisor = vec3f::dot(ab, ab);
    }

    bool interior() const { return u > 0 && v > 0; }
};

static float triple(Vec3f a, Vec3f b, Vec3f c) { return vec3f::dot(a, vec3f::cross(b, c)); }

struct Triangle {
    float u, v, w, divisor;

    Triangle(Vec3f a, Vec3f b, Vec3f c) {
        const Vec3f n = vec3f::cross(vec3f::subtract(b, a), vec3f::subtract(c, a));
        u = triple(n, b, c);
        v = triple(n, c, a);
        w = triple(n, a, b);
        divisor = vec3f::dot(n, n);
    }

    bool interior() const { return u > 0 && v > 0 && w > 0; }
};

struct DistanceSimplex {
    Vertex vertices[4];
    uint32_t size;

    bool point(Vertex a) {
        size = 1;
        vertices[0] = {a.pair, a.w, 1};
        return true;
    }

    bool edge(Vertex a, Vertex b, const Edge &e) {
        if (e.divisor <= 0) return false;
        size = 2;
        vertices[0] = {a.pair, a.w, e.u / e.divisor};
        vertices[1] = {b.pair, b.w, e.v / e.divisor};
        return true;
    }

    bool face(Vertex a, Vertex b, Vertex c, const Triangle &t) {
        if (t.divisor <= 0) return false;
        size = 3;
        vertices[0] = {a.pair, a.w, t.u / t.divisor};
        vertices[1] = {b.pair, b.w, t.v / t.divisor};
        vertices[2] = {c.pair, c.w, t.w / t.divisor};
        return true;
    }

    bool reduce() {
        const Vertex &a = vertices[0], &b = vertices[1], &c = vertices[2], &d = vertices[3];
        if (size == 1) return point(a);
        const Edge ab(a.w, b.w);
        if (size == 2) {
            if (ab.v <= 0) return point(a);
            if (ab.u <= 0) return point(b);
            if (ab.divisor <= 0) return false;
            const float inv = 1.0f / ab.divisor;
            vertices[0].weight = ab.u * inv;
            vertices[1].weight = ab.v * inv;
            return true;
        }
        const Edge bc(b.w, c.w);
        if (size == 3) {
            const Edge ca(c.w, a.w);
            if (ab.v <= 0 && ca.u <= 0) return point(a);
            if (bc.v <= 0 && ab.u <= 0) return point(b);
            if (ca.v <= 0 && bc.u <= 0) return point(c);
            const Triangle abc(a.w, b.w, c.w);
            if (abc.w <= 0 && ab.interior()) return edge(a, b, ab);
            if (abc.u <= 0 && bc.interior()) return edge(b, c, bc);
            if (abc.v <= 0 && ca.interior()) return edge(c, a, ca);
            return face(a, b, c, abc);
        }
        const Edge ac(a.w, c.w), ad(a.w, d.w), cd(c.w, d.w), db(d.w, b.w);
        if (ab.v <= 0 && ac.v <= 0 && ad.v <= 0) return point(a);
        if (ab.u <= 0 && db.u <= 0 && bc.v <= 0) return point(b);
        if (ac.u <= 0 && bc.u <= 0 && cd.v <= 0) return point(c);
        if (ad.u <= 0 && cd.u <= 0 && db.v <= 0) return point(d);
        const Triangle acb(a.w, c.w, b.w), abd(a.w, b.w, d.w), adc(a.w, d.w, c.w), bcd(b.w, c.w, d.w);
        if (abd.w <= 0 && acb.v <= 0 && ab.interior()) return edge(a, b, ab);
        if (acb.w <= 0 && adc.v <= 0 && ac.interior()) return edge(a, c, ac);
        if (adc.w <= 0 && abd.v <= 0 && ad.interior()) return edge(a, d, ad);
        if (acb.u <= 0 && bcd.w <= 0 && bc.interior()) return edge(b, c, bc);
        if (adc.u <= 0 && bcd.u <= 0 && cd.interior()) return edge(c, d, cd);
        if (abd.u <= 0 && bcd.v <= 0 && db.interior()) return edge(d, b, db);
        const float det = triple(vec3f::subtract(b.w, a.w), vec3f::subtract(c.w, a.w), vec3f::subtract(d.w, a.w));
        const float sign = det < 0 ? -1.0f : 1.0f;
        if (sign * triple(a.w, c.w, b.w) < 0 && acb.interior()) return face(a, c, b, acb);
        if (sign * triple(a.w, b.w, d.w) < 0 && abd.interior()) return face(a, b, d, abd);
        if (sign * triple(a.w, d.w, c.w) < 0 && adc.interior()) return face(a, d, c, adc);
        if (sign * triple(b.w, c.w, d.w) < 0 && bcd.interior()) return face(b, c, d, bcd);
        return det != 0;
    }

    Vec3f direction() const {
        const Vec3f a = vertices[0].w;
        if (size == 1) return vec3f::negate(a);
        const Vec3f ab = vec3f::subtract(vertices[1].w, a);
        if (size == 2) return vec3f::cross(vec3f::cross(ab, vec3f::negate(a)), ab);
        const Vec3f n = vec3f::cross(ab, vec3f::subtract(vertices[2].w, a));
        return vec3f::dot(n, a) < 0 ? n : vec3f::negate(n);
    }

    float metric() const {
        if (size < 2) return 0;
        const Vec3f ab = vec3f::subtract(vertices[1].w, vertices[0].w);
        if (size == 2) return vec3f::length(ab);
        return vec3f::length(vec3f::cross(ab, vec3f::subtract(vertices[2].w, vertices[0].w))) * 0.5f;
    }

    void append(VertexPair pair, const Mat4f &relative) {
        vertices[size++] = {pair, vec3f::subtract(mat4f::transform_point3(relative, pair.b), pair.a), 0};
    }
};

Distance distance_between(DistanceCache &cache, const ToiProxy &a, const ToiProxy &b, const Mat4f &relative) {
    DistanceSimplex simplex = {}, previous = {};
    for (uint32_t i = 0; i < cache.size; i++) simplex.append(cache.pairs[i], relative);
    const float metric = simplex.metric();
    if (metric < 0.5f * cache.metric || metric > 2.0f * cache.metric || metric < scalar::FLOAT_EPSILON) simplex.size = 0;
    if (!simplex.size) simplex.append({first(a), first(b)}, relative);
    float distance_sq = scalar::FLOAT_MAX;
    Vec3f normal = {};
    for (uint32_t step = 0; step < 32; step++) {
        if (!simplex.reduce()) break;
        if (simplex.size == 4) return {};
        Vec3f closest = {};
        for (uint32_t i = 0; i < simplex.size; i++) closest = vec3f::scale_and_add(closest, simplex.vertices[i].w, simplex.vertices[i].weight);
        const float next = vec3f::squared_length(closest);
        if (next >= distance_sq) break;
        distance_sq = next;
        const Vec3f direction = simplex.direction();
        if (vec3f::squared_length(direction) < 1000.0f * scalar::FLOAT_MIN_NORMAL) return {};
        normal = vec3f::negate(direction);
        const VertexPair pair{extremum(a, normal), extremum(b, mat4f::multiply3x3_transposed_vec(relative, direction))};
        previous = simplex;
        bool duplicate = false;
        for (uint32_t i = 0; i < simplex.size; i++) {
            const auto &p = simplex.vertices[i].pair;
            if (vec3f::exact_equals(pair.a, p.a) && vec3f::exact_equals(pair.b, p.b)) duplicate = true;
        }
        if (duplicate) break;
        simplex.append(pair, relative);
    }
    Distance result = {};
    result.normal = vec3f::normalize_or_zero(normal);
    cache.size = previous.size;
    cache.metric = previous.metric();
    for (uint32_t i = 0; i < previous.size; i++) {
        const auto &v = previous.vertices[i];
        cache.pairs[i] = v.pair;
        result.point_a = vec3f::scale_and_add(result.point_a, v.pair.a, v.weight);
        result.point_b = vec3f::scale_and_add(result.point_b, mat4f::transform_point3(relative, v.pair.b), v.weight);
    }
    result.distance = vec3f::distance(result.point_a, result.point_b);
    return result;
}

}

TUMBLE_NAMESPACE_END
