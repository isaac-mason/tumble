#include "tumble/physics/shapes/container.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/capsule.h"
#include "tumble/physics/shapes/convex_hull.h"
#include "tumble/physics/shapes/dispatch.h"
#include "tumble/physics/shapes/sphere.h"
#include "test.h"
#include "test_math.h"
#include "test_rng.h"

static const SubShapeIdBuilder NO_SUB_SHAPE = {sub_shape::EMPTY_SUB_SHAPE_ID, 0};

static float between(uint32_t &rng, float low, float high) { return low + (high - low) * mulberry32_unit(rng); }

static Vec3f random_vector(uint32_t &rng, float half) { return vec3f::make(between(rng, -half, half), between(rng, -half, half), between(rng, -half, half)); }

static Float4 random_rotation(uint32_t &rng) {
    Vec3f axis = random_vector(rng, 1.0f);
    if (vec3f::squared_length(axis) < 1e-4f) axis = vec3f::make(0.0f, 1.0f, 0.0f);
    return stored_axis_angle(vec3f::normalize(axis), between(rng, 0.0f, 6.2831853f));
}

static Float3 stored(Vec3f v) {
    Float3 out;
    vec3f::store(out, v);
    return out;
}

static Shape *random_convex(uint32_t &rng, uint32_t kind) {
    switch (kind) {
        case 0:
            return box::create({.half_extents = vec3f::make(between(rng, 0.02f, 0.6f), between(rng, 0.02f, 0.6f), between(rng, 0.02f, 0.6f))});
        case 1:
            return sphere::create({.radius = between(rng, 0.05f, 0.5f)});
        case 2:
            return capsule::create({.half_height_of_cylinder = between(rng, 0.05f, 0.5f), .radius = between(rng, 0.03f, 0.3f)});
        default: {
            Vec3f points[12];
            for (Vec3f &p : points) p = random_vector(rng, between(rng, 0.1f, 0.6f));
            return convex_hull::create({.positions = points, .num_positions = 12});
        }
    }
}

/** the cull in front of the gjk cast never drops a triangle the cast reaches: whenever gjk alone reports a hit, the container's cast reports one too */
void test_container_cast_triangle_never_culls_a_hit(TestCtx &ctx) {
    dispatch::init();
    uint32_t rng = 0x5eed1234u;
    uint32_t reached = 0;
    uint32_t missed = 0;
    uint32_t lost = 0;
    for (uint32_t trial = 0; trial < 6000; trial++) {
        Ref<Shape> shape = random_convex(rng, trial % 4);
        if (shape == nullptr) continue;

        CastShapeSettings settings = cast_shape::default_settings();
        settings.collide_with_backfaces_triangles = true;
        settings.collide_only_with_active_edges = false;
        settings.extra_radius = (trial % 5 == 0) ? between(rng, 0.0f, 0.05f) : 0.0f;
        settings.collision_tolerance = (trial % 7 == 0) ? 1e-2f : 1e-4f;

        const Float3 scale = (trial % 3 == 0) ? stored(vec3f::make(between(rng, 0.5f, 2.0f), between(rng, 0.5f, 2.0f), between(rng, 0.5f, 2.0f))) : Float3{1.0f, 1.0f, 1.0f};
        const Transform shape_pose = pose(stored(random_vector(rng, 1.5f)), random_rotation(rng), (trial % 4 == 0 || trial % 4 == 3) ? Float3{1.0f, 1.0f, 1.0f} : scale);
        const Float3 container_scale = (trial % 5 == 1) ? stored(vec3f::make(between(rng, 0.5f, 2.0f), between(rng, 0.5f, 2.0f), between(rng, 0.5f, 2.0f))) : Float3{1.0f, 1.0f, 1.0f};
        const Transform container_pose = pose(stored(random_vector(rng, 1.0f)), random_rotation(rng), container_scale);
        const Vec3f displacement = (trial % 11 == 0) ? vec3f::zero() : random_vector(rng, 2.0f);

        container::CastFrame frame;
        container::make_cast_frame(frame, settings, shape, NO_SUB_SHAPE, shape_pose, displacement, container_pose);

        const float size = between(rng, 0.05f, 3.0f);
        const Vec3f a = random_vector(rng, 2.0f);
        const Vec3f b = vec3f::add(a, random_vector(rng, size));
        const Vec3f c = vec3f::add(a, random_vector(rng, size));

        Support triangle_support;
        support::set_triangle_support(triangle_support, vec3f::multiply(a, frame.container_scale), vec3f::multiply(b, frame.container_scale),
                                      vec3f::multiply(c, frame.container_scale));
        Support shape_support = frame.support;
        GjkCastShapeResult reference = gjk::create_gjk_cast_shape_result();
        gjk::cast_shape(reference, frame.shape_in_container, shape_support, triangle_support, frame.displacement, settings.collision_tolerance, frame.radius, 0.0f,
                        collector::INITIAL_EARLY_OUT_FRACTION);

        CastShapeCollector collector = cast_shape::create_collector(CollectorKind::ALL);
        container::cast_triangle(collector, frame, a, b, c, 0b111, 0);

        if (reference.hit) {
            reached++;
            if (collector.hits.length == 0) lost++;
        } else {
            missed++;
        }
    }
    CHECK(ctx, reached > 300);
    CHECK(ctx, missed > 300);
    CHECK(ctx, lost == 0);
}

void test_container_cast_short_tilted_capsule(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> shape = capsule::create({.half_height_of_cylinder = 0.005f, .radius = 0.1f});
    CastShapeSettings settings = cast_shape::default_settings();
    settings.collect_faces = true;
    const Transform start = pose({0, 1, 0}, stored_axis_angle(vec3f::axis_z(), scalar::PI / 6.0f));
    container::CastFrame frame;
    container::make_cast_frame(frame, settings, shape, NO_SUB_SHAPE, start, vec3f::make(0, -2, 0), pose({0, 0, 0}));
    CastShapeCollector collector = cast_shape::create_collector(CollectorKind::CLOSEST);
    container::cast_triangle(collector, frame, vec3f::make(-2, 0, -2), vec3f::make(0, 0, 2), vec3f::make(2, 0, -2), 0b111, 0);
    CHECK(ctx, collector.has_hit);
    if (!collector.has_hit) return;
    const CastShapeHit &hit = collector.hits[0];
    CHECK(ctx, hit.face_a.num_vertices == 2);
    CHECK(ctx, near3(hit.face_a.vertices[1], hit.point_a, 1e-4f));
    CHECK_NEAR(ctx, vec3f::y(hit.face_a.vertices[1]), 0.0f, 1e-4f);
}
