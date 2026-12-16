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

void test_toi_rotation_matches_quaternion_transform(TestCtx &ctx) {
    const Vec3f point = vec3f::make(1, 2, 3);
    const Quatf rotation = quatf::set_axis_angle(vec3f::axis_z(), 1.0f);
    Support core = support::create();
    support::set_point_support(core, point);
    const Transform local = transform::make(vec3f::zero(), rotation);
    const auto result = toi::cast_plane(stationary(), {core, 1, local}, plane3f::make(vec3f::axis_z(), -3.0f));
    CHECK(ctx, vec3f::exact_equals(result.point_a, vec3f::transform_quat(point, rotation)));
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
    const auto before = toi::time_of_impact(stationary(), {a, 4}, s, {b, 2}, 0.4f);
    CHECK(ctx, before.state == toi::State::SEPARATED && before.fraction == 0.4f);
    const auto after = toi::time_of_impact(stationary(), {a, 4}, s, {b, 2}, 0.6f);
    CHECK(ctx, after.state == toi::State::HIT);
    CHECK_NEAR(ctx, after.fraction, hit.fraction, 1e-5f);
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

void test_toi_invalid_plane_normal_fails_without_witnesses(TestCtx &ctx) {
    Support core = support::create();
    support::set_point_support(core, vec3f::axis_x());
    toi::Sweep sweep = stationary(vec3f::make(1, 2, 3));
    sweep.displacement = vec3f::make(0, -4, 0);
    const Vec3f normals[] = {vec3f::zero(), vec3f::make(0, __builtin_nanf(""), 0)};
    for (Vec3f normal : normals) {
        const auto result = toi::cast_plane(sweep, {core, 1}, plane3f::make(normal, 0));
        CHECK(ctx, result.state == toi::State::FAILED);
        CHECK(ctx, result.fraction == 0.0f && result.distances == 1 && result.roots == 0);
        CHECK(ctx, vec3f::exact_equals(result.point_a, vec3f::zero()));
        CHECK(ctx, vec3f::exact_equals(result.point_b, vec3f::zero()));
    }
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

void test_toi_long_hull_near_triangle_edge(TestCtx &ctx) {
    const Vec3f points[] = {
        vec3f::make(0.37499994f, 0.25f, -0.649519086f), vec3f::make(0.75f, 0.25f, 0),
        vec3f::make(0.37499997f, 0.25f, 0.649519086f), vec3f::make(-0.37500006f, 0.25f, 0.649519026f),
        vec3f::make(-0.75f, 0.25f, -6.55670789e-08f), vec3f::make(-0.37499994f, 0.25f, -0.649519086f),
        vec3f::make(-0.255421162f, 54.0385666f, -2.23296279e-08f), vec3f::make(-0.127710596f, 54.0385666f, 0.221201211f),
        vec3f::make(0.127710566f, 54.0385666f, 0.221201226f), vec3f::make(0.255421162f, 54.0385666f, 0),
        vec3f::make(0.127710551f, 54.0385666f, -0.221201226f), vec3f::make(-0.127710551f, 54.0385666f, -0.221201226f),
        vec3f::make(-0.37499994f, 3.25f, -0.649519086f), vec3f::make(0.37499994f, 3.25f, -0.649519086f),
        vec3f::make(-0.37500006f, 3.25f, 0.649519026f), vec3f::make(-0.75f, 3.25f, -6.55670789e-08f),
        vec3f::make(0.37499997f, 3.25f, 0.649519086f), vec3f::make(0.75f, 3.25f, 0),
    };
    Support hull, triangle;
    support::set_polygon_support(hull, points, 18);
    const Transform local = transform::make(vec3f::make(-1.72037284e-09f, -18.8567944f, -3.87083876e-09f), quatf::identity());
    {
        const toi::Sweep sweep{vec3f::make(-25.7328358f, 3.95561075f, 65.157608f), vec3f::make(-0.184992671f, -0.269036055f, 0.00151547405f),
                               quatf::make(0.153510898f, -0.198196948f, 0.613979638f, 0.748452723f),
                               quatf::make(0.154586539f, -0.196607679f, 0.619724631f, 0.743901789f)};
        support::set_triangle_support(triangle, vec3f::make(-11, 0.23511374f, 65),
                                      vec3f::make(-11, 0.2322191f, 64.5f), vec3f::make(-11.5f, 0.319622457f, 64.5f));
        const auto hit = toi::time_of_impact(stationary(), {triangle, 3}, sweep, {hull, 18, local});
        CHECK(ctx, hit.state == toi::State::FAILED && hit.distances == 25);
        CHECK_NEAR(ctx, hit.fraction, 0.734089732f, 1e-6f);
        CHECK(ctx, vec3f::squared_length(hit.normal) > 0);
    }
    {
        const toi::Sweep sweep{vec3f::make(28.1143894f, 1.13471878f, 73.7663498f), vec3f::make(0.162791312f, -0.273583025f, -0.00222965563f),
                               quatf::make(-0.240731165f, -0.251876801f, -0.663306177f, 0.662292659f),
                               quatf::make(-0.248514563f, -0.255032271f, -0.66716665f, 0.654284179f)};
        support::set_triangle_support(triangle, vec3f::make(51, 0.209488839f, 73.5f),
                                      vec3f::make(51, 0.22360757f, 74), vec3f::make(51.5f, 0.307769924f, 74));
        const auto hit = toi::time_of_impact(stationary(), {triangle, 3}, sweep, {hull, 18, local});
        CHECK(ctx, hit.state == toi::State::HIT && hit.distances == 6);
        CHECK_NEAR(ctx, hit.fraction, 0.821026325f, 1e-6f);
        CHECK(ctx, vec3f::squared_length(hit.normal) > 0);
    }
}
