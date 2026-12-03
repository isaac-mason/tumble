#include "tumble/physics/collision/pair_manifold.h"

#include "test.h"
#include "test_math.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/transform.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/dispatch.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/physics/shapes/triangle_mesh.h"

namespace {

/** a pair's narrowphase run by hand: the scratch, the walk and polytope room it needs, and the context over them */
struct PairRun {
    PairScratch scratch;
    MeshContactCache walk;
    PolytopeScratch polytopes[2];
    PairContext context;
    CollideShapeSettings settings;
};

void start_run(PairRun &run, bool merge, bool ghost_edges) {
    run.context = pair::create(run.scratch, vec3f::zero());
    run.context.polytopes = run.polytopes;
    run.context.mesh_walk = &run.walk;
    run.context.merge = merge;
    run.context.ghost_edges = ghost_edges;
    run.context.merge_cos = 0.996f;
    run.settings = collide_shape::default_settings();
    run.settings.relative_witnesses = true;
    run.settings.max_separation_distance = 0.02f;
    pair::clear(run.scratch);
}

void collide(PairRun &run, const Shape *shape_a, const Transform &transform_a, const Shape *shape_b, const Transform &transform_b) {
    const CollidePairFn fn = shapes::pair_fn(shape_a->type, shape_b->type);
    if (fn != nullptr) fn(run.context, run.settings, shape_a, sub_shape::builder(), transform_a, shape_b, sub_shape::builder(), transform_b);
}

Transform at(float x, float y, float z) { return transform::make(vec3f::make(x, y, z), quatf::identity()); }

/** two coplanar triangles of a unit square on the floor plane, the shared edge along z = x */
Shape *make_square() {
    static const float positions[] = {-1, 0, -1, -1, 0, 1, 1, 0, 1, 1, 0, -1};
    static const uint32_t indices[] = {0, 1, 2, 0, 2, 3};
    TriangleMeshShapeSettings settings;
    settings.positions = positions;
    settings.num_positions = 4;
    settings.indices = indices;
    settings.num_indices = 6;
    return triangle_mesh::create(settings);
}

}  // namespace

void test_pair_manifold_reduce_keeps_the_extent_of_the_points(TestCtx &ctx) {
    // the square's corners and edge midpoints: the four corners span the most
    PairPoint points[8] = {};
    const float square[][2] = {{0, -1}, {1, 0}, {0, 1}, {-1, 0}, {-1, -1}, {-1, 1}, {1, 1}, {1, -1}};
    for (uint32_t i = 0; i < 8; i++) {
        points[i].on_a = {square[i][0], square[i][1], 0.0f};
        points[i].on_b = {square[i][0], square[i][1], 0.02f};
        points[i].feature = i;
    }
    uint32_t count = 8;
    pair::reduce_points(points, count, vec3f::make(0, 0, 1), vec3f::make(0, 0, 1));
    CHECK(ctx, count == 4);
    for (uint32_t i = 0; i < count; i++) CHECK(ctx, points[i].feature >= 4);
}

void test_pair_manifold_reduce_keeps_the_deepest_of_a_tie(TestCtx &ctx) {
    // two points on the same spot, one deeper: the deeper is kept
    PairPoint points[6] = {};
    const float xy[][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}, {1.0001f, 1.0001f}, {0, 0}};
    for (uint32_t i = 0; i < 6; i++) {
        points[i].on_a = {xy[i][0], xy[i][1], 0.0f};
        points[i].on_b = {xy[i][0], xy[i][1], i == 4 ? -0.03f : 0.02f};
        points[i].feature = i;
    }
    uint32_t count = 6;
    pair::reduce_points(points, count, vec3f::make(0, 0, 1), vec3f::make(0, 0, 1));
    bool deepest_kept = false;
    for (uint32_t i = 0; i < count; i++) deepest_kept = deepest_kept || points[i].feature == 4;
    CHECK(ctx, count == 4 && deepest_kept);
}

void test_pair_manifold_reduce_counts(TestCtx &ctx) {
    // collinear points have no area: the two ends are kept, with those that tie the area
    PairPoint line[5] = {};
    for (uint32_t i = 0; i < 5; i++) {
        line[i].on_a = {-1.0f + 0.5f * (float)i, 0.0f, 0.0f};
        line[i].on_b = {-1.0f + 0.5f * (float)i, 0.0f, 0.01f};
    }
    uint32_t count = 5;
    pair::reduce_points(line, count, vec3f::make(0, 0, 1), vec3f::make(0, 0, 1));
    CHECK(ctx, count >= 2 && count <= 4);
    CHECK(ctx, scalar::abs(line[0].on_a.x) == 1.0f && scalar::abs(line[1].on_a.x) == 1.0f && line[0].on_a.x != line[1].on_a.x);

    // points on one spot are the deepest of them
    PairPoint spot[3] = {};
    for (uint32_t i = 0; i < 3; i++) {
        spot[i].on_a = {0.0f, 0.0f, 0.0f};
        spot[i].on_b = {0.0f, 0.0f, i == 1 ? -0.01f : 0.0f};
        spot[i].feature = i;
    }
    count = 3;
    pair::reduce_points(spot, count, vec3f::make(0, 0, 1), vec3f::make(0, 0, 1));
    CHECK(ctx, count == 1 && spot[0].feature == 1);
}

void test_pair_manifold_mesh_triangles_of_one_normal_make_one_manifold(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> floor = make_square();
    Ref<Shape> block = box::create({.half_extents = vec3f::make(0.4f, 0.25f, 0.4f)});
    PairRun run;

    // a box over the seam rests on both triangles: their contacts are one manifold of four points
    start_run(run, true, true);
    collide(run, block, at(0.0f, 0.249f, 0.0f), floor, at(0, 0, 0));
    CHECK(ctx, run.scratch.manifolds.length == 1);
    CHECK(ctx, run.scratch.manifolds[0].merged && run.scratch.manifolds[0].point_count == 4);
    CHECK_NEAR(ctx, run.scratch.manifolds[0].normal.y, -1.0f, 1e-5f);

    // unmerged, each triangle is a manifold of its own, matched by its sub shape ids
    start_run(run, false, true);
    collide(run, block, at(0.0f, 0.249f, 0.0f), floor, at(0, 0, 0));
    CHECK(ctx, run.scratch.manifolds.length == 2);
    CHECK(ctx, !run.scratch.manifolds[0].merged && run.scratch.manifolds[0].sub_shape_id_b != run.scratch.manifolds[1].sub_shape_id_b);

    // the mesh as shape a gives the same manifold turned round
    start_run(run, true, true);
    collide(run, floor, at(0, 0, 0), block, at(0.0f, 0.249f, 0.0f));
    CHECK(ctx, run.scratch.manifolds.length == 1 && run.scratch.manifolds[0].point_count == 4);
    CHECK_NEAR(ctx, run.scratch.manifolds[0].normal.y, 1.0f, 1e-5f);
}

void test_pair_manifold_mesh_leaves_the_ghost_of_a_flat_edge(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> floor = make_square();
    Ref<Shape> ball = sphere::create({.radius = 0.25f});
    PairRun run;

    // a ball over the seam touches the shared edge of both triangles by its edge: one contact, not two
    start_run(run, false, true);
    collide(run, ball, at(0.0f, 0.2495f, 0.0f), floor, at(0, 0, 0));
    CHECK(ctx, run.scratch.manifolds.length == 1);

    // with the ghost handling off both triangles contact it
    start_run(run, false, false);
    collide(run, ball, at(0.0f, 0.2495f, 0.0f), floor, at(0, 0, 0));
    CHECK(ctx, run.scratch.manifolds.length == 2);
}

void test_pair_manifold_compound_children_each_make_a_manifold(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> cube = box::create({.half_extents = vec3f::splat(0.25f)});
    const CompoundShapeSettings::Child children[3] = {
        {vec3f::make(-1.0f, 0.0f, 0.0f), quatf::identity(), cube},
        {vec3f::make(0.0f, 0.0f, 0.0f), quatf::identity(), cube},
        {vec3f::make(1.0f, 0.0f, 0.0f), quatf::identity(), cube},
    };
    Ref<Shape> compound_shape = compound::create({.children = children, .num_children = 3});
    Ref<Shape> floor = box::create({.half_extents = vec3f::make(5.0f, 0.5f, 5.0f)});
    PairRun run;

    // the children touching the floor, in child order, each a manifold of its own sub shape pair, whether or not parts merge
    for (uint32_t merge = 0; merge < 2; merge++) {
        start_run(run, merge != 0, true);
        collide(run, compound_shape, at(0.0f, 0.749f, 0.0f), floor, at(0, 0, 0));
        CHECK(ctx, run.scratch.manifolds.length == 3);
        for (uint32_t i = 0; i < run.scratch.manifolds.length && i < 3; i++) {
            CHECK(ctx, !run.scratch.manifolds[i].merged && run.scratch.manifolds[i].point_count == 4);
            CHECK(ctx, run.scratch.manifolds[i].sub_shape_id_a == (0xfffffffcu | i));
        }
    }
}
