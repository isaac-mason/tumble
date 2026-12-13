#include "tumble/physics/collision/time_of_impact.h"
#include "tumble/math/plane3f.h"
#include "test.h"
#include "test_math.h"

namespace {

toi::Sweep stationary(Vec3f center = vec3f::zero()) {
    return {center, {}, quatf::identity(), quatf::identity()};
}

float rod_height(float t) {
    const float z = t * scalar::sin(0.25f);
    const float w = 1.0f - t + t * scalar::cos(0.25f);
    return 0.6f - (4.0f * z * w + 0.025f * (w * w - z * z)) / (w * w + z * z);
}

}

void test_toi_square_and_segment(TestCtx &ctx) {
    const Vec3f square[] = {vec3f::make(-1, -1, 0), vec3f::make(1, -1, 0), vec3f::make(1, 1, 0), vec3f::make(-1, 1, 0)};
    const Vec3f edge[] = {vec3f::make(2, -1, 0), vec3f::make(2, 1, 0)};
    Support a, b;
    support::set_polygon_support(a, square, 4);
    support::set_polygon_support(b, edge, 2);
    toi::Sweep s = stationary();
    s.displacement = vec3f::make(-2, 0, 0);
    const auto hit = toi::time_of_impact(stationary(), {a, 4}, s, {b, 2});
    CHECK(ctx, hit.state == toi::State::HIT);
    CHECK_NEAR(ctx, hit.fraction, 0.4975f, 1e-5f);
    CHECK_NEAR(ctx, vec3f::x(hit.point_a), 1.0f, 1e-5f);
    CHECK_NEAR(ctx, vec3f::x(hit.point_b), 1.005f, 1e-5f);
    CHECK(ctx, near3(hit.normal, 1, 0, 0, 1e-5f));
    CHECK(ctx, hit.distances == 2 && hit.roots > 0 && hit.push_backs == 1);
}

void test_toi_rounded_cores_and_endpoint_states(TestCtx &ctx) {
    Support a = support::create(), b = support::create();
    a.radius = 0.25f;
    b.radius = 0.75f;
    toi::Sweep first = stationary(vec3f::splat(100000.0f));
    toi::Sweep second = first;
    second.center = vec3f::add(first.center, vec3f::make(3, 0, 0));
    first.end = quatf::scale(first.start, -1);
    const auto cast = [&]() { return toi::time_of_impact(first, {a, 1}, second, {b, 1}); };
    CHECK(ctx, cast().state == toi::State::SEPARATED);
    first.displacement = vec3f::axis_x();
    second.displacement = vec3f::make(-1, 0, 0);
    CHECK(ctx, cast().state == toi::State::HIT && cast().fraction == 1);
    first.displacement = vec3f::make(3, 0, 0);
    const auto hit = cast();
    CHECK(ctx, hit.state == toi::State::HIT);
    CHECK_NEAR(ctx, hit.fraction, 0.5f, 1e-5f);
    CHECK_NEAR(ctx, vec3f::distance(hit.point_a, hit.point_b), 1.0f, 1e-5f);
    second.center = vec3f::add(first.center, vec3f::axis_x());
    CHECK(ctx, cast().state == toi::State::HIT && cast().fraction == 0);
    second.center = first.center;
    CHECK(ctx, cast().state == toi::State::OVERLAPPED);
}

void test_toi_spinning_rod_plane(TestCtx &ctx) {
    Support rod = support::create();
    rod.get_support = support::box_support;
    rod.box.half_extents = vec3f::make(2, 0.025f, 0.025f);
    toi::Sweep spin = stationary(vec3f::make(0, 0.6f, 0));
    spin.end = quatf::set_axis_angle(vec3f::axis_z(), 0.5f);
    const auto hit = toi::cast_plane(spin, {rod, 8}, plane3f::make(vec3f::axis_y(), 0));
    float lo = 0, hi = 1;
    for (int i = 0; i < 24; i++) {
        const float mid = 0.5f * (lo + hi);
        if (rod_height(mid) > 0.005f) lo = mid;
        else hi = mid;
    }
    CHECK(ctx, hit.state == toi::State::HIT);
    CHECK_NEAR(ctx, hit.fraction, hi, 0.0014f);
    CHECK_NEAR(ctx, rod_height(hit.fraction), 0.005f, toi::TOLERANCE);
    CHECK_NEAR(ctx, vec3f::y(hit.point_b), 0.0f, 1e-6f);
    CHECK(ctx, vec3f::y(toi::point_motion(spin, hit.point_a, hit.fraction)) < 0.0f);
}

void test_toi_transient_crossing_with_separated_end_axis(TestCtx &ctx) {
    Support sphere = support::create();
    sphere.radius = 0.02f;
    toi::Sweep spin = stationary();
    spin.start = quatf::set_axis_angle(vec3f::axis_z(), -0.35f);
    spin.end = quatf::set_axis_angle(vec3f::axis_z(), 0.35f);
    const Transform tip = transform::make(vec3f::make(2, 0, 0), quatf::identity());
    const Plane wall = plane3f::make(vec3f::make(-1, 0, 0), 2.0f);
    uint32_t crossings = 0;
    bool inside = false;
    for (uint32_t i = 0; i <= 1000; i++) {
        const bool contact = 2.0f * scalar::cos(-0.35f + 0.0007f * (float)i) + sphere.radius >= 2.0f;
        if (contact != inside) crossings++;
        inside = contact;
    }
    CHECK(ctx, crossings == 2);
    const auto result = toi::cast_plane(spin, {sphere, 1, tip}, wall);
    CHECK(ctx, result.state == toi::State::SEPARATED && result.distances == 1);
}
