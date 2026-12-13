#include "tumble/physics/collision/time_of_impact.h"

#include "tumble/math/plane3f.h"

TUMBLE_NAMESPACE_BEGIN

namespace toi {

static Quatf hemisphere(const Sweep &s) {
    return quatf::dot(s.start, s.end) < 0.0f ? quatf::scale(s.start, -1.0f) : s.start;
}

static Quatf interpolate(Quatf start, Quatf end, float t) {
    return {v4f::add(quatf::scale(start, 1.0f - t).v, quatf::scale(end, t).v)};
}

Quatf rotation_at(const Sweep &s, float t) {
    if (t == 0.0f) return s.start;
    if (t == 1.0f) return s.end;
    return quatf::normalize(interpolate(hemisphere(s), s.end, t));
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

struct Operand {
    Sweep sweep;
    const ToiProxy &proxy;

    Mat4f at(float t) const {
        const Transform pose = pose_at(sweep, proxy.local, t);
        return mat4f::from_rotation_translation(pose.quaternion, pose.position);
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

static Vec3f vertex(const Support &core, uint32_t i) {
    if (core.get_support == support::triangle_support) return core.triangle.vertices[i];
    const float *v = core.hull.soa_points + i;
    const uint32_t stride = core.hull.point_stride;
    return vec3f::scale(vec3f::make(*v, v[stride], v[stride * 2]), core.hull.output_scale);
}

static bool local_vertex(Vec3f &out, const ToiProxy &proxy, Vec3f p) {
    Support &core = proxy.core;
    if (core.get_support == support::sphere_support) out = vec3f::zero();
    else if (core.get_support == support::point_support) out = core.point;
    else if (core.get_support == support::box_support || core.get_support == support::capsule_support)
        out = support::evaluate(core, p);
    else {
        float best = scalar::FLOAT_MAX;
        bool unique = false;
        for (uint32_t i = 0; i < proxy.count; i++) {
            const Vec3f v = vertex(core, i);
            const float d = vec3f::squared_distance(p, v);
            if (d < best) {
                best = d;
                out = v;
                unique = true;
            } else if (d == best) {
                unique = false;
            }
        }
        return unique;
    }
    return true;
}

enum class Kind { FIXED, EDGES, FACE_A, FACE_B };

struct Separation {
    Kind kind;
    Vec3f first;
    Vec3f second;

    Vec3f axis(const Mat4f &a, const Mat4f &b) const {
        if (kind == Kind::FIXED) return first;
        if (kind == Kind::FACE_A) return mat4f::multiply3x3_vec(a, first);
        if (kind == Kind::FACE_B) return mat4f::multiply3x3_vec(b, first);
        return vec3f::normalize(vec3f::cross(mat4f::multiply3x3_vec(a, first), mat4f::multiply3x3_vec(b, second)));
    }
};

static Vec3f difference(const Mat4f &a, Vec3f pa, const Mat4f &b, Vec3f pb) {
    return vec3f::add(vec3f::subtract(mat4f::multiply3x3_vec(b, pb), mat4f::multiply3x3_vec(a, pa)),
                      vec3f::subtract(mat4f::get_translation(b), mat4f::get_translation(a)));
}

static Separation make_separation(GjkCache &cache, const Operand &a, const Mat4f &ma, const Operand &b, const Mat4f &mb, Vec3f normal) {
    const Separation fixed{Kind::FIXED, normal, {}};
    Features fa, fb;
    for (uint32_t i = 0; i < cache.size; i++) {
        Vec3f pa, pb;
        if (!local_vertex(pa, a.proxy, vec3f::load(cache.points_a[i])) ||
            !local_vertex(pb, b.proxy, vec3f::load(cache.points_b[i]))) return fixed;
        vec3f::store(cache.points_a[i], pa);
        vec3f::store(cache.points_b[i], pb);
        fa.add(pa);
        fb.add(pb);
    }
    if (fa.count == 3 || fb.count == 3) {
        const bool face_a = fa.count == 3;
        const Vec3f *p = face_a ? fa.points : fb.points;
        Vec3f axis = vec3f::normalize(vec3f::cross(vec3f::subtract(p[1], p[0]), vec3f::subtract(p[2], p[0])));
        if (!(vec3f::squared_length(axis) > 0.0f)) return fixed;
        const Vec3f center = vec3f::scale(vec3f::add(vec3f::add(p[0], p[1]), p[2]), 1.0f / 3.0f);
        const Vec3f delta = difference(ma, face_a ? center : fa.points[0], mb, face_a ? fb.points[0] : center);
        if (vec3f::dot(delta, mat4f::multiply3x3_vec(face_a ? ma : mb, axis)) < 0.0f) axis = vec3f::negate(axis);
        return {face_a ? Kind::FACE_A : Kind::FACE_B, axis, center};
    }
    if (fa.count != 2 || fb.count != 2) return fixed;
    const Vec3f ea = vec3f::normalize(vec3f::subtract(fa.points[1], fa.points[0]));
    Vec3f eb = vec3f::normalize(vec3f::subtract(fb.points[1], fb.points[0]));
    Vec3f axis = vec3f::cross(mat4f::multiply3x3_vec(ma, ea), mat4f::multiply3x3_vec(mb, eb));
    const float tolerance = cache.size == 2 ? 0.05f : 0.005f;
    if (vec3f::squared_length(axis) < tolerance * tolerance) return fixed;
    if (vec3f::dot(axis, difference(ma, fa.points[0], mb, fb.points[0])) < 0.0f) {
        axis = vec3f::negate(axis);
        eb = vec3f::negate(eb);
    }
    const Separation edges{Kind::EDGES, ea, eb};
    if (vec3f::dot(axis, edges.axis(a.at(1), b.at(1))) <= 0.0f) return {Kind::FIXED, vec3f::normalize(axis), {}};
    return edges;
}

struct Witnesses {
    Vec3f a;
    Vec3f b;
};

static float find_min_separation(Witnesses &points, const Separation &s, const Operand &a, const Operand &b, float t) {
    const Mat4f ma = a.at(t), mb = b.at(t);
    const Vec3f n = s.axis(ma, mb);
    if (!(vec3f::squared_length(n) > 0.0f)) return scalar::INF;
    points.a = s.kind == Kind::FACE_A ? s.second : support::evaluate(a.proxy.core, mat4f::multiply3x3_transposed_vec(ma, n));
    points.b = s.kind == Kind::FACE_B ? s.second : support::evaluate(b.proxy.core, mat4f::multiply3x3_transposed_vec(mb, vec3f::negate(n)));
    return vec3f::dot(n, difference(ma, points.a, mb, points.b));
}

static float evaluate_separation(const Witnesses &points, const Separation &s, const Operand &a, const Operand &b, float t) {
    const Mat4f ma = a.at(t), mb = b.at(t);
    const Vec3f n = s.axis(ma, mb);
    if (!(vec3f::squared_length(n) > 0.0f)) return scalar::INF;
    return vec3f::dot(n, vec3f::subtract(mat4f::multiply_vec3(mb, points.b), mat4f::multiply_vec3(ma, points.a)));
}

static bool advance(ToiResult &out, Separation s, const Operand &a, const Operand &b, float target) {
    const float lower = out.fraction;
    float upper = 1.0f;
    for (uint32_t push = 0; push < a.proxy.count + b.proxy.count; push++) {
        Witnesses points;
        float s2 = find_min_separation(points, s, a, b, upper);
        if (!__builtin_isfinite(s2)) return false;
        if (s2 - target > TOLERANCE) {
            out.state = State::SEPARATED;
            out.fraction = 1.0f;
            return false;
        }
        if (s2 >= target - TOLERANCE) {
            if (!(upper > lower)) return false;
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
            if (!(lo < t && t < hi)) return false;
            roots++;
            out.roots++;
            const float value = evaluate_separation(points, s, a, b, t);
            if (!__builtin_isfinite(value)) return false;
            if (scalar::abs(value - target) <= TOLERANCE) {
                upper = t;
                break;
            }
            if (roots == MAX_ROOTS) return false;
            if (value > target) {
                lo = t;
                s1 = value;
            } else {
                hi = t;
                s2 = value;
            }
        }
        if (roots == MAX_ROOTS - 1 && s.kind == Kind::EDGES) {
            upper = 1.0f;
            s = {Kind::FIXED, s.axis(a.at(lower), b.at(lower)), {}};
        }
        out.push_backs++;
    }
    return false;
}

static bool finished(ToiResult &out, float target) {
    out.distances++;
    if (!__builtin_isfinite(out.distance)) return true;
    if (out.distance <= 0.0f) {
        if (out.fraction == 0.0f) out.state = State::OVERLAPPED;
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

ToiResult time_of_impact(const Sweep &sa, const ToiProxy &pa, const Sweep &sb, const ToiProxy &pb) {
    Operand a{sa, pa}, b{sb, pb};
    const Vec3f origin = sa.center;
    a.sweep.center = vec3f::zero();
    b.sweep.center = vec3f::subtract(sb.center, origin);
    const float target = scalar::max(convex_manifold::LINEAR_SLOP, pa.core.radius + pb.core.radius);
    GjkCache cache = {};
    ToiResult out = {};
    pa.core.has_transform = false;
    pa.core.add_radius = pb.core.add_radius = 0.0f;
    do {
        const Mat4f ma = a.at(out.fraction), mb = b.at(out.fraction);
        pb.core.transform = mat4f::multiply(mat4f::invert_rotation_translation(ma), mb);
        pb.core.has_transform = true;
        Simplex start;
        gjk::restore_cache(start, cache, pb.core.transform);
        Vec3f direction = mat4f::get_translation(pb.core.transform);
        if (vec3f::squared_length(direction) == 0.0f) direction = vec3f::axis_x();
        GjkClosestPoints closest;
        const bool converged = gjk::closest_points_for_toi(closest, pa.core, pb.core, direction, start);
        pb.core.has_transform = false;
        if (!converged || !(closest.squared_distance < scalar::FLOAT_MAX)) break;
        out.distance = scalar::sqrt(closest.squared_distance);
        out.normal = mat4f::multiply3x3_vec(ma, vec3f::normalize(closest.penetration_axis));
        out.point_a = vec3f::add(origin, mat4f::multiply_vec3(ma, closest.point_a));
        out.point_b = vec3f::add(origin, mat4f::multiply_vec3(ma, closest.point_b));
        if (finished(out, target)) break;
        gjk::store_cache(cache, closest.simplex, pb.core.transform);
        if (!advance(out, make_separation(cache, a, ma, b, mb, out.normal), a, b, target)) break;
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
        out.point_a = vec3f::add(origin, mat4f::multiply_vec3(a.at(out.fraction), points.a));
        out.point_b = vec3f::scale_and_add(out.point_a, out.normal, out.distance);
        if (finished(out, target)) break;
    } while (advance(out, axis, a, b, target));
    return out;
}

}

TUMBLE_NAMESPACE_END
