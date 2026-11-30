#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/shapes/convex_hull.h"
#include "tumble/physics/shapes/cylinder.h"
#include "tumble/physics/shapes/dispatch.h"
#include "test.h"
#include "test_math.h"

void test_cylinder_is_a_hull_of_sides(TestCtx &ctx) {
    dispatch::init();

    Ref<Shape> c = cylinder::create({.half_height = 1.0f, .radius = 0.5f, .density = 2.0f, .material_id = 3});
    CHECK(ctx, c != nullptr && c->type == ShapeType::CONVEX_HULL);
    const ConvexHullShape::Data &data = *shapes::as<ConvexHullShape>(c).data;
    const uint32_t sides = cylinder::DEFAULT_SIDES;
    CHECK(ctx, data.points.length == 2 * sides);
    CHECK(ctx, data.faces.length == sides + 2);
    CHECK(ctx, data.polytope.vertex_count == 2 * sides && data.polytope.face_count == sides + 2 && data.polytope.half_edge_count == 6 * sides);
    CHECK(ctx, shapes::as<ConvexHullShape>(c).density == 2.0f && c->material_id == 3);

    // the prism's volume: the polygon's area, 1/2 n r^2 sin(2 pi / n), by the height
    const float area = 0.5f * (float)sides * 0.25f * scalar::sin(2.0f * scalar::PI / (float)sides);
    CHECK_NEAR(ctx, c->volume, area * 2.0f, 1e-4f);
    CHECK(ctx, near3(c->aabb.min, -0.5f, -1.0f, -0.5f, 1e-5f) && near3(c->aabb.max, 0.5f, 1.0f, 0.5f, 1e-5f));
}

void test_cylinder_sides_are_clamped(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> few = cylinder::create({.half_height = 1.0f, .radius = 1.0f, .sides = 1});
    CHECK(ctx, few != nullptr && shapes::as<ConvexHullShape>(few).data->points.length == 2 * cylinder::MIN_SIDES);
    Ref<Shape> many = cylinder::create({.half_height = 1.0f, .radius = 1.0f, .sides = 1000});
    CHECK(ctx, many != nullptr && shapes::as<ConvexHullShape>(many).data->points.length == 2 * cylinder::MAX_SIDES);
}
