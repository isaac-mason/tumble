#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/convex_manifold.h"
#include "tumble/physics/collision/polytope.h"
#include "test.h"
#include "test_math.h"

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
