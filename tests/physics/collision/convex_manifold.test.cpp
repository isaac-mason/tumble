#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/convex_manifold.h"
#include "tumble/physics/collision/polytope.h"
#include "tumble/physics/shapes/convex_hull.h"
#include "test.h"
#include "test_math.h"
#include "test_rng.h"

static constexpr float SPECULATIVE = 0.02f;

static Mat4f at(float x, float y, float z) { return mat4f::from_rotation_translation(quatf::identity(), vec3f::make(x, y, z)); }

static float min_separation(const LocalManifold &m) {
    float s = 1e9f;
    for (uint32_t i = 0; i < m.count; i++) s = m.points[i].separation < s ? m.points[i].separation : s;
    return s;
}

void test_convex_manifold_box_on_box_is_a_face_of_four(TestCtx &ctx) {
    Polytope a, b;
    polytope::create_box(a, {1.0f, 1.0f, 1.0f});
    polytope::create_box(b, {0.5f, 0.5f, 0.5f});
    SatCache cache = convex_manifold::create_sat_cache();
    LocalManifold m;
    convex_manifold::collide_polytopes(m, a, b, at(0.2f, 1.49f, -0.1f), SPECULATIVE, cache);
    CHECK(ctx, m.count == 4);
    CHECK_NEAR(ctx, m.normal.y, 1.0f, 1e-6f);
    CHECK_NEAR(ctx, min_separation(m), -0.01f, 1e-5f);
    CHECK(ctx, cache.type == convex_manifold::Axis::FACE_A || cache.type == convex_manifold::Axis::FACE_B);

    convex_manifold::collide_polytopes(m, a, b, at(0.2f, 1.49f, -0.1f), SPECULATIVE, cache);
    CHECK(ctx, cache.hit == 1);
    CHECK(ctx, m.count == 4);

    convex_manifold::collide_polytopes(m, a, b, at(0.2f, 1.6f, -0.1f), SPECULATIVE, cache);
    CHECK(ctx, m.count == 0);
    polytope::destroy(a);
    polytope::destroy(b);
}

void test_convex_manifold_edge_on_edge_is_one_point(TestCtx &ctx) {
    Polytope a, b;
    polytope::create_box(a, {0.5f, 0.5f, 0.5f});
    polytope::create_box(b, {0.5f, 0.5f, 0.5f});
    const Quatf turn_x = quatf::set_axis_angle(vec3f::make(1.0f, 0.0f, 0.0f), 0.25f * 3.14159265f);
    const Quatf turn_y = quatf::set_axis_angle(vec3f::make(0.0f, 0.0f, 1.0f), 0.25f * 3.14159265f);
    const Quatf rot_a_inv = quatf::conjugate(turn_x);
    const Mat4f b_in_a = mat4f::multiply(mat4f::from_rotation_translation(rot_a_inv, vec3f::zero()),
                                         mat4f::from_rotation_translation(turn_y, vec3f::make(0.0f, 2.0f * 0.70710678f - 0.005f, 0.0f)));
    SatCache cache = convex_manifold::create_sat_cache();
    LocalManifold m;
    convex_manifold::collide_polytopes(m, a, b, b_in_a, SPECULATIVE, cache);
    CHECK(ctx, m.count == 1);
    CHECK(ctx, cache.type == convex_manifold::Axis::EDGE_PAIR);
    CHECK(ctx, min_separation(m) < 0.0f && min_separation(m) > -0.01f);
    polytope::destroy(a);
    polytope::destroy(b);
}

void test_convex_manifold_sphere_and_capsule_on_box(TestCtx &ctx) {
    Polytope box;
    polytope::create_box(box, {1.0f, 1.0f, 1.0f});
    LocalManifold m;
    GjkCache cache = gjk::create_cache();
    const SphereGeometry sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
    convex_manifold::collide_polytope_and_sphere(m, box, sphere, at(0.3f, 1.49f, 0.0f), SPECULATIVE, &cache);
    CHECK(ctx, m.count == 1);
    CHECK_NEAR(ctx, m.normal.y, 1.0f, 1e-5f);
    CHECK_NEAR(ctx, m.points[0].separation, -0.01f, 1e-5f);

    convex_manifold::collide_polytope_and_sphere(m, box, sphere, at(0.3f, 0.9f, 0.0f), SPECULATIVE, &cache);
    CHECK(ctx, m.count == 1);
    CHECK_NEAR(ctx, m.normal.y, 1.0f, 1e-5f);
    CHECK_NEAR(ctx, m.points[0].separation, -0.6f, 1e-5f);

    const CapsuleGeometry capsule = {{-0.5f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f}, 0.25f};
    convex_manifold::collide_polytope_and_capsule(m, box, capsule, at(0.0f, 1.24f, 0.0f), SPECULATIVE, nullptr);
    CHECK(ctx, m.count == 2);
    CHECK_NEAR(ctx, m.normal.y, 1.0f, 1e-5f);
    CHECK_NEAR(ctx, min_separation(m), -0.01f, 1e-5f);
    polytope::destroy(box);
}

void test_convex_manifold_capsules_and_spheres(TestCtx &ctx) {
    LocalManifold m;
    const CapsuleGeometry capsule = {{-0.5f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f}, 0.25f};
    convex_manifold::collide_capsules(m, capsule, capsule, at(0.1f, 0.49f, 0.0f), SPECULATIVE);
    CHECK(ctx, m.count == 2);
    CHECK_NEAR(ctx, min_separation(m), -0.01f, 1e-5f);

    const SphereGeometry sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
    convex_manifold::collide_spheres(m, sphere, sphere, at(0.0f, 0.0f, 0.99f), SPECULATIVE);
    CHECK(ctx, m.count == 1);
    CHECK_NEAR(ctx, m.normal.z, 1.0f, 1e-6f);
    CHECK_NEAR(ctx, m.points[0].separation, -0.01f, 1e-5f);

    convex_manifold::collide_capsule_and_sphere(m, capsule, sphere, at(0.7f, 0.0f, 0.0f), SPECULATIVE);
    CHECK(ctx, m.count == 1);
    CHECK_NEAR(ctx, m.normal.x, 1.0f, 1e-6f);
    CHECK_NEAR(ctx, m.points[0].separation, -0.55f, 1e-5f);
}

void test_convex_manifold_box_on_triangle(TestCtx &ctx) {
    Polytope box;
    polytope::create_box(box, {0.5f, 0.5f, 0.5f});
    const Float3 triangle[3] = {{-5.0f, -0.51f, -5.0f}, {0.0f, -0.51f, 5.0f}, {5.0f, -0.51f, -5.0f}};
    SatCache cache = convex_manifold::create_sat_cache();
    LocalManifold m;
    convex_manifold::collide_triangle_and_polytope(m, triangle, box, SPECULATIVE, cache);
    CHECK(ctx, m.count == 4);
    CHECK_NEAR(ctx, m.normal.y, 1.0f, 1e-5f);
    CHECK_NEAR(ctx, min_separation(m), 0.01f, 1e-5f);

    const Float3 behind[3] = {{-5.0f, 0.6f, -5.0f}, {0.0f, 0.6f, 5.0f}, {5.0f, 0.6f, -5.0f}};
    SatCache behind_cache = convex_manifold::create_sat_cache();
    convex_manifold::collide_triangle_and_polytope(m, behind, box, SPECULATIVE, behind_cache);
    CHECK(ctx, m.count == 0);

    const SphereGeometry sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
    convex_manifold::collide_triangle_and_sphere(m, triangle, sphere, SPECULATIVE);
    CHECK(ctx, m.count == 1);
    CHECK(ctx, m.triangle_feature == convex_manifold::TriangleFeature::FACE);

    const CapsuleGeometry capsule = {{-0.5f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f}, 0.5f};
    convex_manifold::collide_triangle_and_capsule(m, triangle, capsule, SPECULATIVE);
    CHECK(ctx, m.count == 2);
    CHECK_NEAR(ctx, m.normal.y, 1.0f, 1e-5f);

    // Each edge can win, including the closing edge. The closest point on the capsule axis is its first endpoint.
    const Float3 corner[3] = {{0, 0, 0}, {2, 0, 0}, {0, 2, 0}};
    const Float3 outside[3] = {{1, -0.25f, 0}, {1.125f, 1.125f, 0}, {-0.25f, 1, 0}};
    const convex_manifold::TriangleFeature edges[3] = {convex_manifold::TriangleFeature::EDGE_1, convex_manifold::TriangleFeature::EDGE_2,
                                                       convex_manifold::TriangleFeature::EDGE_3};
    for (int i = 0; i < 3; ++i) {
        const CapsuleGeometry upright = {outside[i], {outside[i].x, outside[i].y, 1.0f}, 0.5f};
        convex_manifold::collide_triangle_and_capsule(m, corner, upright, SPECULATIVE);
        CHECK(ctx, m.count == 1 && m.triangle_feature == edges[i]);
    }
    polytope::destroy(box);
}

void test_convex_manifold_mirrored_polytope_collides_as_the_mirror(TestCtx &ctx) {
    Polytope box;
    polytope::create_box(box, {0.5f, 0.25f, 0.75f});
    alignas(16) uint8_t block[4096];
    Polytope mirrored;
    polytope::scale(mirrored, box, {-2.0f, 1.0f, 1.0f}, block);
    Polytope ground;
    polytope::create_box(ground, {5.0f, 0.5f, 5.0f});
    SatCache cache = convex_manifold::create_sat_cache();
    LocalManifold m;
    convex_manifold::collide_polytopes(m, ground, mirrored, at(0.0f, 0.74f, 0.0f), SPECULATIVE, cache);
    CHECK(ctx, m.count == 4);
    CHECK_NEAR(ctx, min_separation(m), -0.01f, 1e-5f);
    for (uint32_t i = 0; i < m.count; i++) CHECK_NEAR(ctx, m.points[i].point.x < 0.0f ? -m.points[i].point.x : m.points[i].point.x, 1.0f, 1e-5f);
    polytope::destroy(box);
    polytope::destroy(ground);
}

/** a sphere at random poses about a box, in front of every face, edge and corner, inside and out of reach: the box's closed form and the general polytope's distance agree */
void test_convex_manifold_sphere_on_box_matches_the_general_polytope(TestCtx &ctx) {
    uint32_t rng = 0x0badc0deu;
    const auto between = [&rng](float low, float high) { return low + (high - low) * mulberry32_unit(rng); };
    alignas(16) uint8_t block[polytope::required_bytes(8, 6, 24)];
    uint32_t touching = 0;
    uint32_t inside = 0;
    uint32_t apart = 0;
    uint32_t mismatches = 0;
    for (uint32_t trial = 0; trial < 20000; trial++) {
        const Float3 half_extents = {between(0.05f, 1.0f), between(0.05f, 1.0f), between(0.05f, 1.0f)};
        Polytope closed_form_box, general_box;
        polytope::make_box(closed_form_box, half_extents, block);
        polytope::create_box(general_box, half_extents);

        const SphereGeometry sphere = {{between(-0.2f, 0.2f), between(-0.2f, 0.2f), between(-0.2f, 0.2f)}, between(0.02f, 0.6f)};
        Vec3f axis = vec3f::make(between(-1.0f, 1.0f), between(-1.0f, 1.0f), between(-1.0f, 1.0f));
        if (vec3f::squared_length(axis) < 1e-4f) axis = vec3f::make(0.0f, 1.0f, 0.0f);
        const Quatf turn = quatf::set_axis_angle(vec3f::normalize(axis), between(0.0f, 6.2831853f));
        const float spread = (trial % 4 == 0) ? 0.3f : 1.8f;
        const Mat4f sphere_in_box = mat4f::from_rotation_translation(turn, vec3f::make(between(-spread, spread), between(-spread, spread), between(-spread, spread)));

        LocalManifold expected, actual;
        GjkCache cache = gjk::create_cache();
        convex_manifold::collide_polytope_and_sphere(expected, general_box, sphere, sphere_in_box, SPECULATIVE, &cache);
        convex_manifold::collide_polytope_and_sphere(actual, closed_form_box, sphere, sphere_in_box, SPECULATIVE, nullptr);

        bool agrees = expected.count == actual.count;
        if (agrees && actual.count == 1) {
            const float normal_dot = expected.normal.x * actual.normal.x + expected.normal.y * actual.normal.y + expected.normal.z * actual.normal.z;
            agrees = normal_dot > 0.9999f && scalar::abs(expected.points[0].separation - actual.points[0].separation) < 1e-4f &&
                     scalar::abs(expected.points[0].point.x - actual.points[0].point.x) < 1e-3f &&
                     scalar::abs(expected.points[0].point.y - actual.points[0].point.y) < 1e-3f &&
                     scalar::abs(expected.points[0].point.z - actual.points[0].point.z) < 1e-3f && expected.points[0].feature_id == actual.points[0].feature_id;
            if (actual.points[0].separation < -sphere.radius) inside++;
            else touching++;
        } else if (actual.count == 0) {
            apart++;
        }
        if (!agrees) mismatches++;
        polytope::destroy(general_box);
    }
    CHECK(ctx, touching > 1000);
    CHECK(ctx, inside > 100);
    CHECK(ctx, apart > 1000);
    CHECK(ctx, mismatches == 0);
}

static bool same_manifold(const LocalManifold &a, const LocalManifold &b) {
    if (a.count != b.count) return false;
    if (a.count > 0 && (a.normal.x != b.normal.x || a.normal.y != b.normal.y || a.normal.z != b.normal.z)) return false;
    for (uint32_t i = 0; i < a.count; i++) {
        const ManifoldPoint &p = a.points[i];
        const ManifoldPoint &q = b.points[i];
        if (p.point.x != q.point.x || p.point.y != q.point.y || p.point.z != q.point.z || p.separation != q.separation || p.feature_id != q.feature_id) return false;
    }
    return true;
}

void test_convex_manifold_polytopes_after_a_cache_miss_match_a_cold_search(TestCtx &ctx) {
    uint32_t rng = 0x5eed1234u;
    const auto between = [&rng](float low, float high) { return low + (high - low) * mulberry32_unit(rng); };
    const uint32_t point_counts[] = {9, 12, 16, 24, 48, 90};

    Shape *shapes_made[6];
    Polytope box_polytope;
    polytope::create_box(box_polytope, {0.6f, 0.4f, 0.5f});
    for (int k = 0; k < 6; k++) {
        Vec3f points[90];
        for (uint32_t i = 0; i < point_counts[k]; i++) {
            const Vec3f direction = vec3f::normalize(vec3f::make(between(-1.0f, 1.0f), between(-1.0f, 1.0f), between(-1.0f, 1.0f)));
            points[i] = vec3f::scale(direction, between(0.5f, 0.75f));
        }
        shapes_made[k] = convex_hull::create({.positions = points, .num_positions = point_counts[k]});
        CHECK(ctx, shapes_made[k] != nullptr);
    }

    int misses = 0;
    int mismatches = 0;
    for (int trial = 0; trial < 3000; trial++) {
        const bool a_is_box = trial % 5 == 0;
        const bool b_is_box = trial % 7 == 0;
        const Polytope &a = a_is_box ? box_polytope : shapes::as<ConvexHullShape>(shapes_made[trial % 6]).data->polytope;
        const Polytope &b = b_is_box ? box_polytope : shapes::as<ConvexHullShape>(shapes_made[(trial / 6) % 6]).data->polytope;

        const auto random_pose = [&](float spread) {
            Vec3f axis = vec3f::make(between(-1.0f, 1.0f), between(-1.0f, 1.0f), between(-1.0f, 1.0f));
            if (vec3f::squared_length(axis) < 1e-4f) axis = vec3f::make(0.0f, 1.0f, 0.0f);
            const Quatf turn = quatf::set_axis_angle(vec3f::normalize(axis), between(0.0f, 6.2831853f));
            return mat4f::from_rotation_translation(turn, vec3f::make(between(-spread, spread), between(-spread, spread), between(-spread, spread)));
        };

        const Mat4f first = random_pose(1.0f);
        SatCache stale = convex_manifold::create_sat_cache();
        LocalManifold scratch;
        convex_manifold::collide_polytopes(scratch, a, b, first, SPECULATIVE, stale);

        const Mat4f second = random_pose(1.0f);
        SatCache warm = stale;
        SatCache cold = convex_manifold::create_sat_cache();
        LocalManifold from_warm, from_cold;
        convex_manifold::collide_polytopes(from_warm, a, b, second, SPECULATIVE, warm);
        convex_manifold::collide_polytopes(from_cold, a, b, second, SPECULATIVE, cold);
        if (warm.hit == 1) continue;

        misses++;
        const bool same_cache = warm.type == cold.type && warm.index_a == cold.index_a && warm.index_b == cold.index_b && warm.separation == cold.separation;
        if (!same_manifold(from_warm, from_cold) || !same_cache) mismatches++;
    }
    CHECK(ctx, misses > 1000);
    CHECK(ctx, mismatches == 0);

    for (Shape *shape : shapes_made) release_ref(shape);
    polytope::destroy(box_polytope);
}
