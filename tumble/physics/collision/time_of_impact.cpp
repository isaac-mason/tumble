#include "tumble/physics/collision/time_of_impact.h"

#include "tumble/math/plane3f.h"
#include "tumble/physics/collision/toi_distance.h"

TUMBLE_NAMESPACE_BEGIN

namespace toi {

static Quatf hemisphere(const Sweep &s) {
    return quatf::dot(s.start, s.end) < 0.0f ? quatf::scale(s.start, -1.0f) : s.start;
}

static Quatf interpolate(Quatf start, Quatf end, float t) {
    return {v4f::add(quatf::scale(start, 1.0f - t).v, quatf::scale(end, t).v)};
}

static Quatf normalized_rotation(const Sweep &s, float t) {
    const Quatf q = interpolate(hemisphere(s), s.end, t);
    const float w = quatf::w(q);
    return quatf::scale(q, 1.0f / scalar::sqrt(vec3f::squared_length(quatf::xyz(q)) + w * w));
}

Quatf rotation_at(const Sweep &s, float t) {
    if (t == 0.0f) return s.start;
    if (t == 1.0f) return s.end;
    return normalized_rotation(s, t);
}

Transform pose_at(const Sweep &s, const Transform &local, float t) {
    const Quatf rotation = rotation_at(s, t);
    const Vec3f center = vec3f::scale_and_add(s.center, s.displacement, t);
    return transform::make(vec3f::add(center, vec3f::transform_quat(local.position, rotation)),
                           quatf::multiply(rotation, local.quaternion), local.scale);
}

Vec3f point_motion(const Sweep &s, Vec3f point, float t) {
    const Quatf start = hemisphere(s);
    const Quatf q = interpolate(start, s.end, t);
    const Quatf delta = {v4f::sub(s.end.v, start.v)};
    const Vec3f spin = vec3f::scale(quatf::xyz(quatf::multiply(delta, quatf::conjugate(q))), 2.0f / quatf::dot(q, q));
    const Vec3f center = vec3f::scale_and_add(s.center, s.displacement, t);
    return vec3f::add(s.displacement, vec3f::cross(spin, vec3f::subtract(point, center)));
}

static Vec3f rotate(Quatf q, Vec3f v) {
    const Vec3f axis = quatf::xyz(q);
    const Vec3f t = vec3f::scale_and_add(vec3f::cross(axis, v), v, quatf::w(q));
    return vec3f::scale_and_add(v, vec3f::cross(axis, t), 2);
}

struct Pose {
    Vec3f position;
    Quatf rotation;

    Vec3f vector(Vec3f v) const { return rotate(rotation, v); }
    Vec3f inverse_vector(Vec3f v) const { return rotate(quatf::conjugate(rotation), v); }
    Vec3f point(Vec3f v) const { return vec3f::add(position, vector(v)); }

    Mat4f relative(const Pose &b) const {
        const Vec3f u = quatf::xyz(rotation), v = quatf::xyz(b.rotation);
        const Vec3f t = vec3f::scale_and_add(vec3f::cross(v, u), v, quatf::w(rotation));
        const Vec3f axis = vec3f::scale_and_add(t, u, -quatf::w(b.rotation));
        const float x = vec3f::x(axis), y = vec3f::y(axis), z = vec3f::z(axis);
        const float w = quatf::w(rotation) * quatf::w(b.rotation) + vec3f::dot(u, v);
        const Vec3f d = inverse_vector(vec3f::subtract(b.position, position));
        return {{v4f::make(1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w), 0),
                 v4f::make(2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w), 0),
                 v4f::make(2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y), 0),
                 v4f::set_lane<3>(d.v, 1.0f)}};
    }
};

struct Operand {
    Sweep sweep;
    const ToiProxy &proxy;

    Pose at(float t) const {
        const Quatf q = normalized_rotation(sweep, t);
        const Vec3f end = vec3f::add(sweep.center, sweep.displacement);
        const Vec3f center = vec3f::scale_and_add(vec3f::scale(sweep.center, 1.0f - t), end, t);
        return {vec3f::add(center, rotate(q, proxy.local.position)), quatf::multiply(q, proxy.local.quaternion)};
    }
};

struct Features {
    Vec3f points[3];
    uint32_t count = 0;

    void add(Vec3f point) {
        for (uint32_t i = 0; i < count; i++) {
            if (vec3f::exact_equals(points[i], point)) return;
        }
        points[count++] = point;
    }
};

enum class Kind { FIXED, EDGES, FACE_A, FACE_B };

struct Separation {
    Kind kind;
    Vec3f first;
    Vec3f second;

    Vec3f axis(const Pose &a, const Pose &b) const {
        if (kind == Kind::FIXED) return first;
        if (kind == Kind::FACE_A) return a.vector(first);
        if (kind == Kind::FACE_B) return b.vector(first);
        return vec3f::normalize(vec3f::cross(a.vector(first), b.vector(second)));
    }
};

static Vec3f difference(const Pose &a, Vec3f pa, const Pose &b, Vec3f pb) {
    return vec3f::add(vec3f::subtract(b.vector(pb), a.vector(pa)),
                      vec3f::subtract(b.position, a.position));
}

static Separation make_separation(const DistanceCache &cache, const Operand &a, const Pose &ma, const Operand &b, const Pose &mb, Vec3f normal) {
    const Separation fixed{Kind::FIXED, normal, {}};
    Features fa, fb;
    for (uint32_t i = 0; i < cache.size; i++) {
        fa.add(cache.pairs[i].a);
        fb.add(cache.pairs[i].b);
    }
    if (fa.count == 3 || fb.count == 3) {
        const bool face_a = fa.count == 3;
        const Vec3f *p = face_a ? fa.points : fb.points;
        Vec3f axis = vec3f::normalize(vec3f::cross(vec3f::subtract(p[1], p[0]), vec3f::subtract(p[2], p[0])));
        if (!(vec3f::squared_length(axis) > 0.0f)) return fixed;
        const Vec3f center = vec3f::scale(vec3f::add(vec3f::add(p[0], p[1]), p[2]), 1.0f / 3.0f);
        const Vec3f delta = difference(ma, face_a ? center : fa.points[0], mb, face_a ? fb.points[0] : center);
        if (vec3f::dot(delta, (face_a ? ma : mb).vector(axis)) < 0.0f) axis = vec3f::negate(axis);
        return {face_a ? Kind::FACE_A : Kind::FACE_B, axis, center};
    }
    if (fa.count != 2 || fb.count != 2) return fixed;
    const Vec3f ea = vec3f::normalize(vec3f::subtract(fa.points[1], fa.points[0]));
    Vec3f eb = vec3f::normalize(vec3f::subtract(fb.points[1], fb.points[0]));
    Vec3f axis = vec3f::cross(ma.vector(ea), mb.vector(eb));
    const float tolerance = cache.size == 2 ? 0.05f : 0.005f;
    if (vec3f::squared_length(axis) < tolerance * tolerance) return fixed;
    if (vec3f::dot(axis, difference(ma, fa.points[0], mb, fb.points[0])) < 0.0f) {
        axis = vec3f::negate(axis);
        eb = vec3f::negate(eb);
    }
    const Separation edges{Kind::EDGES, ea, eb};
    if (vec3f::dot(axis, edges.axis(a.at(1), b.at(1))) < 0.0f) return {Kind::FIXED, vec3f::normalize(axis), {}};
    return edges;
}

struct Witnesses {
    Vec3f a;
    Vec3f b;
};

static float find_min_separation(Witnesses &points, const Separation &s, const Operand &a, const Operand &b, float t) {
    const Pose ma = a.at(t), mb = b.at(t);
    const Vec3f n = s.axis(ma, mb);
    if (!(vec3f::squared_length(n) > 0.0f)) return scalar::INF;
    points.a = s.kind == Kind::FACE_A ? s.second : extremum(a.proxy, ma.inverse_vector(n));
    points.b = s.kind == Kind::FACE_B ? s.second : extremum(b.proxy, mb.inverse_vector(vec3f::negate(n)));
    if (s.kind == Kind::FACE_A || s.kind == Kind::FACE_B)
        return vec3f::dot(n, vec3f::subtract(mb.point(points.b), ma.point(points.a)));
    return vec3f::dot(n, difference(ma, points.a, mb, points.b));
}

static float evaluate_separation(const Witnesses &points, const Separation &s, const Operand &a, const Operand &b, float t) {
    const Pose ma = a.at(t), mb = b.at(t);
    const Vec3f n = s.axis(ma, mb);
    if (!(vec3f::squared_length(n) > 0.0f)) return scalar::INF;
    return vec3f::dot(n, vec3f::subtract(mb.point(points.b), ma.point(points.a)));
}

static bool advance(ToiResult &out, Separation s, const Operand &a, const Operand &b, float target, float limit) {
    const float lower = out.fraction;
    float upper = limit;
    for (uint32_t push = 0; push < a.proxy.count + b.proxy.count; push++) {
        Witnesses points;
        float s2 = find_min_separation(points, s, a, b, upper);
        if (!__builtin_isfinite(s2)) return false;
        if (s2 - target > TOLERANCE) {
            out.state = State::SEPARATED;
            out.fraction = limit;
            return false;
        }
        if (s2 >= target - TOLERANCE) {
            out.fraction = upper;
            return true;
        }
        float s1 = evaluate_separation(points, s, a, b, lower);
        if (!__builtin_isfinite(s1) || s1 < target - TOLERANCE) return false;
        if (s1 <= target + TOLERANCE) {
            out.state = State::HIT;
            return false;
        }
        float lo = lower, hi = upper;
        constexpr uint32_t MAX_ROOTS = 50;
        uint32_t roots = 0;
        for (;;) {
            const float t = (roots & 1) ? lo + (target - s1) * (hi - lo) / (s2 - s1) : 0.5f * (lo + hi);
            roots++;
            out.roots++;
            const float value = evaluate_separation(points, s, a, b, t);
            if (!__builtin_isfinite(value)) return false;
            if (scalar::abs(value - target) <= TOLERANCE) {
                upper = t;
                break;
            }
            if (roots == MAX_ROOTS) break;
            if (value > target) {
                lo = t;
                s1 = value;
            } else {
                hi = t;
                s2 = value;
            }
        }
        if (roots == MAX_ROOTS - 1 && s.kind == Kind::EDGES) {
            upper = limit;
            s = {Kind::FIXED, s.axis(a.at(lower), b.at(lower)), {}};
        }
        out.push_backs++;
    }
    return true;
}

static bool finished(ToiResult &out, float target) {
    out.distances++;
    if (!__builtin_isfinite(out.distance)) return true;
    if (out.distance <= 0.0f) {
        out.state = State::OVERLAPPED;
        out.fraction = 0;
        return true;
    }
    if (!(vec3f::squared_length(out.normal) > 0.0f) ||
        !__builtin_isfinite(vec3f::squared_length(out.point_a)) || !__builtin_isfinite(vec3f::squared_length(out.point_b))) return true;
    if (out.distance <= target + TOLERANCE) {
        out.state = State::HIT;
        return true;
    }
    return out.distances == 25;
}

ToiResult time_of_impact(const Sweep &sa, const ToiProxy &pa, const Sweep &sb, const ToiProxy &pb, float limit) {
    Operand a{sa, pa}, b{sb, pb};
    const Vec3f origin = sa.center;
    a.sweep.center = vec3f::zero();
    b.sweep.center = vec3f::subtract(sb.center, origin);
    const float target = scalar::max(convex_manifold::LINEAR_SLOP, pa.core.radius + pb.core.radius);
    DistanceCache cache = {};
    ToiResult out = {};
    pa.core.has_transform = false;
    pb.core.has_transform = false;
    pa.core.add_radius = pb.core.add_radius = 0.0f;
    do {
        const Pose ma = a.at(out.fraction), mb = b.at(out.fraction);
        const Distance closest = distance_between(cache, pa, pb, ma.relative(mb));
        out.distance = closest.distance;
        out.normal = ma.vector(closest.normal);
        out.point_a = vec3f::add(origin, ma.point(closest.point_a));
        out.point_b = vec3f::add(origin, ma.point(closest.point_b));
        if (finished(out, target)) break;
        if (!advance(out, make_separation(cache, a, ma, b, mb, out.normal), a, b, target, limit)) break;
    } while (true);
    return out;
}

ToiResult cast_plane(const Sweep &sa, const ToiProxy &pa, Plane plane) {
    const Vec3f origin = sa.center;
    Operand a{sa, pa};
    a.sweep.center = vec3f::zero();
    pa.core.has_transform = false;
    pa.core.add_radius = 0.0f;
    const ToiProxy surface{pa.core, 1};
    const Operand b{{{}, {}, quatf::identity(), quatf::identity()}, surface};
    const float target = scalar::max(convex_manifold::LINEAR_SLOP, pa.core.radius);
    ToiResult out = {};
    out.normal = vec3f::negate(plane3f::normal(plane));
    const Separation axis{Kind::FACE_B, out.normal, vec3f::scale(out.normal, plane3f::distance_to_point(plane, origin))};
    do {
        Witnesses points;
        out.distance = find_min_separation(points, axis, a, b, out.fraction);
        out.point_a = vec3f::add(origin, a.at(out.fraction).point(points.a));
        out.point_b = vec3f::scale_and_add(out.point_a, out.normal, out.distance);
        if (finished(out, target)) break;
    } while (advance(out, axis, a, b, target, 1.0f));
    return out;
}

}

TUMBLE_NAMESPACE_END
