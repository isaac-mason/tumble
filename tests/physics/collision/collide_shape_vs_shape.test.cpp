#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/collide_shape_vs_shape.h"
#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/convex_hull.h"
#include "tumble/physics/shapes/cylinder.h"
#include "tumble/physics/shapes/dispatch.h"
#include "tumble/physics/shapes/sphere.h"
#include "test.h"
#include "test_math.h"


static const SubShapeIdBuilder NO_SUB_SHAPE = {sub_shape::EMPTY_SUB_SHAPE_ID, 0};

/** collides a against b through the collide table, as the narrowphase dispatches it */
static void collide(CollideShapeCollector &collector, const CollideShapeSettings &settings, const Shape *a, const Transform &transform_a,
                    const Shape *b, const Transform &transform_b) {
    const CollideShapeVsShapeFn fn = shapes::collide_fn(a->type, b->type);
    if (fn != nullptr) fn(collector, settings, a, NO_SUB_SHAPE, transform_a, b, NO_SUB_SHAPE, transform_b);
}

/** the hits of a at the origin against b at `position`, into a fresh all collector the caller releases */
static CollideShapeCollector hits_at(const Shape *a, const Shape *b, const Float3 &position,
                                     const CollideShapeSettings &settings = collide_shape::default_settings(),
                                     const Transform &transform_a = pose({0, 0, 0})) {
    CollideShapeCollector collector = collide_shape::create_collector(CollectorKind::ALL);
    collide(collector, settings, a, transform_a, b, pose(position));
    return collector;
}

/** the single penetration of a at the origin against b at `position`, or -1 when there is not exactly one hit */
static float penetration_at(const Shape *a, const Shape *b, const Float3 &position, const Transform &transform_a = pose({0, 0, 0}),
                            const Float4 &rotation_b = {0, 0, 0, 1}) {
    CollideShapeCollector collector = collide_shape::create_collector(CollectorKind::ALL);
    collide(collector, collide_shape::default_settings(), a, transform_a, b, pose(position, rotation_b));
    const float penetration = collector.hits.length == 1 ? collector.hits[0].penetration : -1.0f;
    return penetration;
}

static uint32_t hit_count_at(const Shape *a, const Shape *b, const Float3 &position) {
    CollideShapeCollector collector = hits_at(a, b, position);
    const uint32_t count = collector.hits.length;
    return count;
}

static Shape *hull(const Vec3f *positions, uint32_t count, float convex_radius) {
    return convex_hull::create({.positions = positions, .num_positions = count});
}

void test_collide_shape_vs_shape_default_settings(TestCtx &ctx) {
    // back faces off by default
    const CollideShapeSettings settings = collide_shape::default_settings();
    CHECK(ctx, !settings.collide_with_backfaces);
    CHECK(ctx, settings.collide_only_with_active_edges && !settings.collect_faces);
    CHECK(ctx, settings.max_separation_distance == 0.0f);
}

void test_collide_shape_vs_shape_sphere_vs_sphere(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> one = sphere::create({.radius = 1.0f});
    Ref<Shape> two = sphere::create({.radius = 2.0f});
    Ref<Shape> small = sphere::create({.radius = 1.8f});

    CHECK(ctx, hit_count_at(one, one, {10, 0, 0}) == 0);
    CHECK_NEAR(ctx, penetration_at(one, one, {1.5f, 0, 0}), 0.5f, 1e-5f);
    CHECK_NEAR(ctx, penetration_at(one, one, {1.99f, 0, 0}), 0.01f, 1e-5f);
    // a scaled by 2 is radius 2
    CHECK_NEAR(ctx, penetration_at(one, one, {2.5f, 0, 0}, pose({0, 0, 0}, {0, 0, 0, 1}, {2, 2, 2})), 0.5f, 1e-5f);
    // coincident: the worst case, the full diameter
    CHECK_NEAR(ctx, penetration_at(two, two, {1, 2, 3}, pose({1, 2, 3})), 4.0f, 1e-4f);
    // nearly coincident: r1 + r2 - distance
    CHECK_NEAR(ctx, penetration_at(two, small, {1.1f, 2, 3}, pose({1, 2, 3})), 2.0f + 1.8f - 0.1f, 1e-4f);

    one = nullptr;
    two = nullptr;
    small = nullptr;
}

void test_collide_shape_vs_shape_box_vs_box(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> unit = box::create({.half_extents = vec3f::splat(1.0f)});
    Ref<Shape> big = box::create({.half_extents = vec3f::splat(2.0f)});
    Ref<Shape> small = box::create({.half_extents = vec3f::splat(0.5f)});

    CHECK(ctx, hit_count_at(unit, unit, {10, 0, 0}) == 0);
    CHECK_NEAR(ctx, penetration_at(unit, unit, {1.5f, 0, 0}), 0.5f, 1e-4f);
    CHECK_NEAR(ctx, penetration_at(unit, unit, {1.99f, 0, 0}), 0.01f, 1e-4f);
    {
        CollideShapeCollector collector = hits_at(unit, unit, {1.5f, 0, 0});
        // the axis points from a to b
        CHECK(ctx, vec3f::x(vec3f::normalize(collector.hits[0].penetration_axis)) > 0.9999f);
    }
    // b turned 45 degrees about z at x = 0.8: deep enough for epa, which runs on the full boxes, so b's corner reaches
    // sqrt 2 back along x, the shallowest way out
    Float4 rotation = stored_axis_angle(vec3f::make(0, 0, 1), scalar::PI / 4.0f);
    CHECK_NEAR(ctx, penetration_at(unit, unit, {0.8f, 0, 0}, pose({0, 0, 0}), rotation), 1.0f + scalar::sqrt(2.0f) - 0.8f, 1e-3f);
    // a stretched to x in [-2, 2]
    CHECK_NEAR(ctx, penetration_at(unit, unit, {2.5f, 0, 0}, pose({0, 0, 0}, {0, 0, 0, 1}, {2, 1, 1})), 0.5f, 1e-4f);
    // one inside the other: the small box spans [0, 1] on each axis, 2 from the big one's faces the near way
    CHECK_NEAR(ctx, penetration_at(big, small, {0.5f, 0.5f, 0.5f}), 2.0f, 1e-3f);

    unit = nullptr;
    big = nullptr;
    small = nullptr;
}

void test_collide_shape_vs_shape_sphere_vs_box(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> ball = sphere::create({.radius = 1.0f});
    Ref<Shape> unit = box::create({.half_extents = vec3f::splat(1.0f)});

    CHECK(ctx, hit_count_at(ball, unit, {10, 0, 0}) == 0);
    CHECK_NEAR(ctx, penetration_at(ball, unit, {1.5f, 0, 0}), 0.5f, 1e-5f);
    // the centre inside the box, 0.7 from its nearest faces: radius + 0.7
    CHECK_NEAR(ctx, penetration_at(ball, unit, {0.3f, 0.3f, 0.3f}), 1.7f, 1e-5f);

    ball = nullptr;
    unit = nullptr;
}

void test_collide_shape_vs_shape_supporting_faces(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> ball = sphere::create({.radius = 1.0f});
    Ref<Shape> unit = box::create({.half_extents = vec3f::splat(1.0f)});
    CollideShapeSettings with_faces = collide_shape::default_settings();
    with_faces.collect_faces = true;

    // spheres have no polygonal faces
    CollideShapeCollector spheres = hits_at(ball, ball, {1.5f, 0, 0}, with_faces);
    CHECK(ctx, spheres.hits.length == 1);
    CHECK(ctx, spheres.hits[0].face_a.num_vertices == 0 && spheres.hits[0].face_b.num_vertices == 0);

    // boxes without faces asked for
    CollideShapeCollector bare = hits_at(unit, unit, {1.5f, 0, 0});
    CHECK(ctx, bare.hits.length == 1);
    CHECK(ctx, bare.hits[0].face_a.num_vertices == 0 && bare.hits[0].face_b.num_vertices == 0);

    // with faces: a's +x face at x = 1 and b's -x face at x = 0.5, world space
    CollideShapeCollector boxes = hits_at(unit, unit, {1.5f, 0, 0}, with_faces);
    CHECK(ctx, boxes.hits.length == 1);
    const CollideShapeHit &hit = boxes.hits[0];
    CHECK(ctx, hit.face_a.num_vertices == 4 && hit.face_b.num_vertices == 4);
    CHECK(ctx, vec3f::x(hit.penetration_axis) > 0.0f);
    bool faces_placed = true;
    for (uint32_t i = 0; i < 4; i++) {
        faces_placed = faces_placed && scalar::abs(vec3f::x(hit.face_a.vertices[i]) - 1.0f) < 1e-5f;
        faces_placed = faces_placed && scalar::abs(vec3f::x(hit.face_b.vertices[i]) - 0.5f) < 1e-5f;
        faces_placed = faces_placed && scalar::abs(scalar::abs(vec3f::y(hit.face_a.vertices[i])) - 1.0f) < 1e-5f;
        faces_placed = faces_placed && scalar::abs(scalar::abs(vec3f::z(hit.face_b.vertices[i])) - 1.0f) < 1e-5f;
    }
    CHECK(ctx, faces_placed);

    // a stretched along x: its face at x = 2, y and z still within 1
    CollideShapeCollector scaled = hits_at(unit, unit, {2.5f, 0, 0}, with_faces, pose({0, 0, 0}, {0, 0, 0, 1}, {2, 1, 1}));
    CHECK(ctx, scaled.hits.length == 1 && scaled.hits[0].face_a.num_vertices == 4 && scaled.hits[0].face_b.num_vertices == 4);
    bool stretched = true;
    for (uint32_t i = 0; i < 4; i++) {
        const Vec3f v = scaled.hits[0].face_a.vertices[i];
        stretched = stretched && scalar::abs(vec3f::x(v) - 2.0f) < 1e-5f && scalar::abs(vec3f::y(v)) <= 1.0f && scalar::abs(vec3f::z(v)) <= 1.0f;
    }
    CHECK(ctx, stretched);

    ball = nullptr;
    unit = nullptr;
}

void test_collide_shape_vs_shape_convex_hulls(TestCtx &ctx) {
    dispatch::init();
    const Vec3f box_points[] = {vec3f::make(-1, -1, -1), vec3f::make(1, -1, -1), vec3f::make(-1, -1, 1), vec3f::make(1, -1, 1),
                                vec3f::make(-1, 1, -1),  vec3f::make(1, 1, -1),  vec3f::make(-1, 1, 1),  vec3f::make(1, 1, 1)};
    const Vec3f tetrahedron_points[] = {vec3f::make(-1, 0, -1), vec3f::make(0, 0, 1), vec3f::make(1, 0, -1), vec3f::make(0, -1, 0)};
    Ref<Shape> sharp = hull(box_points, 8, 0.0f);
    Ref<Shape> rounded = hull(box_points, 8, 0.1f);
    Ref<Shape> tetrahedron = hull(tetrahedron_points, 4, 0.0f);
    CHECK(ctx, sharp != nullptr && rounded != nullptr && tetrahedron != nullptr);

    // vs spheres: just into a face, deep into a face, just into an edge, just into a vertex
    Ref<Shape> face_ball = sphere::create({.radius = 1.51f});
    Ref<Shape> ball = sphere::create({.radius = 1.0f});
    Ref<Shape> edge_ball = sphere::create({.radius = scalar::sqrt(2.0f) + 0.01f});
    Ref<Shape> vertex_ball = sphere::create({.radius = scalar::sqrt(3.0f) + 0.01f});
    CHECK_NEAR(ctx, penetration_at(sharp, face_ball, {2.5f, 0, 0}), 0.01f, 1e-4f);
    CHECK_NEAR(ctx, penetration_at(sharp, ball, {1.5f, 0, 0}), 0.5f, 1e-3f);
    CHECK_NEAR(ctx, penetration_at(sharp, edge_ball, {2, 2, 0}), 0.01f, 1e-4f);
    CHECK_NEAR(ctx, penetration_at(sharp, vertex_ball, {2, 2, 2}), 0.01f, 1e-4f);

    // vs boxes: overlapping by 0.5; a small box at [0, 0.6] inside, out the near way by 1
    Ref<Shape> unit = box::create({.half_extents = vec3f::splat(1.0f)});
    Ref<Shape> small = box::create({.half_extents = vec3f::splat(0.3f)});
    CHECK_NEAR(ctx, penetration_at(sharp, unit, {1.5f, 0, 0}), 0.5f, 1e-3f);
    CHECK_NEAR(ctx, penetration_at(sharp, small, {0.3f, 0.3f, 0.3f}), 1.0f, 1e-3f);

    // vs hulls: box by box, box by tetrahedron, two rounded boxes 0.2 into each other
    CHECK_NEAR(ctx, penetration_at(sharp, sharp, {1.5f, 0, 0}), 0.5f, 1e-3f);
    CHECK(ctx, penetration_at(sharp, tetrahedron, {0.5f, 0, 0}) > 0.0f);
    CHECK_NEAR(ctx, penetration_at(rounded, rounded, {1.8f, 0, 0}), 0.2f, 1e-3f);

    face_ball = nullptr;
    ball = nullptr;
    edge_ball = nullptr;
    vertex_ball = nullptr;
    unit = nullptr;
    small = nullptr;
    sharp = nullptr;
    rounded = nullptr;
    tetrahedron = nullptr;
}

void test_collide_shape_vs_shape_cylinders(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> ball = sphere::create({.radius = 1.0f});
    Ref<Shape> unit = box::create({.half_extents = vec3f::splat(1.0f)});
    Ref<Shape> tall = cylinder::create({.half_height = 2.0f, .radius = 1.0f});
    Ref<Shape> thin = cylinder::create({.half_height = 1.0f, .radius = 0.5f});

    CHECK_NEAR(ctx, penetration_at(ball, tall, {1.5f, 0, 0}), 0.5f, 1e-3f);
    CHECK_NEAR(ctx, penetration_at(unit, tall, {1.5f, 0, 0}), 0.5f, 1e-3f);
    // the prisms' nearest faces lean 1/32 of a turn off the line between them
    const float lean = scalar::cos(scalar::PI / 16.0f);
    CHECK_NEAR(ctx, penetration_at(thin, thin, {0.8f, 0, 0}), 0.2f * lean, 1e-3f);
    CHECK(ctx, hit_count_at(thin, thin, {5, 0, 0}) == 0);

    ball = nullptr;
    unit = nullptr;
    tall = nullptr;
    thin = nullptr;
}

void test_collide_shape_vs_shape_reversed_pair_materials(TestCtx &ctx) {
    dispatch::init();
    // sphere vs box runs the specialised handler; box vs sphere runs it reversed, and the hit's sub shape ids must follow
    // the shape order like its points do, so each names its own shape's material
    Ref<Shape> ball = sphere::create({.radius = 1.0f, .material_id = 3});
    Ref<Shape> unit = box::create({.half_extents = vec3f::splat(1.0f), .material_id = 5});
    CollideShapeSettings with_faces = collide_shape::default_settings();
    with_faces.collect_faces = true;

    CollideShapeCollector forward = hits_at(ball, unit, {1.5f, 0, 0}, with_faces);
    CHECK(ctx, forward.hits.length == 1);
    CHECK(ctx, shapes::get_shape_material(ball, forward.hits[0].sub_shape_id_a) == 3 && shapes::get_shape_material(unit, forward.hits[0].sub_shape_id_b) == 5);
    CHECK(ctx, vec3f::x(forward.hits[0].penetration_axis) > 0.0f);

    CollideShapeCollector reversed = hits_at(unit, ball, {1.5f, 0, 0}, with_faces);
    CHECK(ctx, reversed.hits.length == 1);
    const CollideShapeHit &hit = reversed.hits[0];
    CHECK(ctx, shapes::get_shape_material(unit, hit.sub_shape_id_a) == 5 && shapes::get_shape_material(ball, hit.sub_shape_id_b) == 3);
    CHECK(ctx, vec3f::x(hit.penetration_axis) > 0.0f);
    CHECK_NEAR(ctx, hit.penetration, 0.5f, 1e-5f);
    // a's point on the box face at x = 1, b's on the sphere at x = 0.5; the box face moves to face_a
    CHECK_NEAR(ctx, vec3f::x(hit.point_a), 1.0f, 1e-5f);
    CHECK_NEAR(ctx, vec3f::x(hit.point_b), 0.5f, 1e-5f);
    CHECK(ctx, hit.face_a.num_vertices == 4 && hit.face_b.num_vertices == 0);

    ball = nullptr;
    unit = nullptr;
}

namespace {

struct CountingCollector {
    CollideShapeCollector collector;
    CollideShapeCollector inner;
    uint32_t hit_count;
};

}  // namespace

static void counting_add_hit(CollideShapeCollector &c, const CollideShapeHit &h) {
    CountingCollector &counting = *static_cast<CountingCollector *>(c.context);
    counting.hit_count++;
    collide_shape::add_hit(counting.inner, h);
    c.early_out_fraction = counting.inner.early_out_fraction;
}

/** counts the hits that get past a shape's early-out check and reach `kind` */
static void init_counting(CountingCollector &counting, CollectorKind kind) {
    counting.inner = collide_shape::create_collector(kind);
    counting.collector = collide_shape::create_collector(CollectorKind::CUSTOM);
    counting.collector.custom_add_hit = counting_add_hit;
    counting.collector.context = &counting;
    counting.hit_count = 0;
}

void test_collide_shape_vs_shape_closest_collector_early_out(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> unit = box::create({.half_extents = vec3f::splat(1.0f)});
    CountingCollector counting;
    init_counting(counting, CollectorKind::CLOSEST);
    // unit boxes overlapping along x by the given penetration depth
    const auto collide_boxes = [&](float penetration) {
        collide(counting.collector, collide_shape::default_settings(), unit, pose({0, 0, 0}), unit, pose({2 - penetration, 0, 0}));
    };

    collide_boxes(0.2f);
    CHECK(ctx, counting.hit_count == 1);
    CHECK_NEAR(ctx, collide_shape::hit(counting.inner)->penetration, 0.2f, 1e-4f);
    CHECK_NEAR(ctx, counting.collector.early_out_fraction, -0.2f, 1e-4f);

    // shallower: rejected by the convex early-out check before reaching the collector
    collide_boxes(0.1f);
    CHECK(ctx, counting.hit_count == 1);
    CHECK_NEAR(ctx, counting.collector.early_out_fraction, -0.2f, 1e-4f);

    // deeper: passes the check and becomes the closest hit
    collide_boxes(0.3f);
    CHECK(ctx, counting.hit_count == 2);
    CHECK_NEAR(ctx, collide_shape::hit(counting.inner)->penetration, 0.3f, 1e-4f);
    CHECK_NEAR(ctx, counting.collector.early_out_fraction, -0.3f, 1e-4f);

    unit = nullptr;
}

void test_collide_shape_vs_shape_any_collector_early_out(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> thin = cylinder::create({.half_height = 1.0f, .radius = 0.5f});
    CountingCollector counting;
    init_counting(counting, CollectorKind::ANY);
    // two upright 16 sided prisms of radius 0.5 whose axes are `distance` apart overlap by (1 - distance) cos(pi / 16)
    const float lean = scalar::cos(scalar::PI / 16.0f);
    const auto collide_at = [&](float distance) {
        collide(counting.collector, collide_shape::default_settings(), thin, pose({0, 0, 0}), thin, pose({distance, 0, 0}));
    };

    collide_at(0.9f);
    CHECK(ctx, counting.hit_count == 1);
    CHECK_NEAR(ctx, collide_shape::hit(counting.inner)->penetration, 0.1f * lean, 1e-3f);
    CHECK(ctx, collide_shape::should_early_out(counting.collector));

    // after the first hit, a deeper candidate is pruned before it reaches the collector
    collide_at(0.5f);
    CHECK(ctx, counting.hit_count == 1);
    CHECK_NEAR(ctx, collide_shape::hit(counting.inner)->penetration, 0.1f * lean, 1e-3f);

    thin = nullptr;
}

void test_collide_shape_vs_shape_sort(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> shape = sphere::create({.radius = 1.0f});
    CollideShapeCollector collector = collide_shape::create_collector(CollectorKind::ALL);

    // spheres overlapping the one at the origin by 0.2, 0.6 and 0.4
    const float centers[3] = {1.8f, 1.4f, 1.6f};
    for (float x : centers) collide(collector, collide_shape::default_settings(), shape, pose({0, 0, 0}), shape, pose({x, 0, 0}));
    CHECK(ctx, collector.hits.length == 3);

    collide_shape::sort(collector);
    CHECK_NEAR(ctx, collector.hits[0].penetration, 0.6f, 1e-5f);
    CHECK_NEAR(ctx, collector.hits[1].penetration, 0.4f, 1e-5f);
    CHECK_NEAR(ctx, collector.hits[2].penetration, 0.2f, 1e-5f);

    shape = nullptr;
}
