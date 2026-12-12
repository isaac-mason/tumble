#include "physics/leaf_cache_scene.h"
#include "tumble/math/transform.h"

using namespace leaf_cache_scene;

void test_leaf_cache_replacement_matches_a_cold_pair(TestCtx &ctx) {
    dispatch::init();
    const uint32_t cold = run(ctx, {}, Start::COLD);
    CHECK(ctx, run(ctx, {}, Start::SWAP) == cold);
    CHECK(ctx, run(ctx, {}, Start::RECYCLE) == cold);
    const WorldSettings::Tasks tasks = {3, collide_scene::run_task_now, collide_scene::finish_task_that_ran};
    CHECK(ctx, run(ctx, tasks, Start::SWAP) == cold);
    CHECK(ctx, run(ctx, tasks, Start::RECYCLE) == cold);
}

void test_leaf_cache_bounds_refresh_and_same_address_edit(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.gravity_enabled = false; });
    World &world = *scene.world;
    Ref<Shape> floor = mesh();
    const BodyId ground = add_body(scene, floor, MotionType::STATIC, {});
    const BodyId hull = add_body(scene, many_faces(), MotionType::DYNAMIC, {-0.5625f, 0.75f, 0});
    step_world(world);
    LeafCache &cache = world.contacts.leaf_caches[0];
    CHECK(ctx, cache.leaves.triangles.length == 1 && !cache.leaves.triangles[0].sat.hit);
    const AABox before = cache.query_bounds;
    rigid_body::set_position(world, hull, vec3f::make(-0.5625f, 0.75f, 0.625f), true);
    step_world(world);
    CHECK(ctx, !aabox::contains(before, cache.query_bounds));
    CHECK(ctx, cache.leaves.triangles.length == 1 && cache.leaves.triangles[0].sat.hit);
    rigid_body::set_shape(world, ground, floor, true);
    CHECK(ctx, !cache.valid);
    step_world(world);
    CHECK(ctx, cache.valid && cache.leaves.triangles.length == 1 && !cache.leaves.triangles[0].sat.hit);
    release_world_scene(scene);
}

void test_leaf_cache_wide_leaf_kind_and_cache_opt_out(TestCtx &ctx) {
    ShapeDef def = {};
    def.type = ShapeType::USER_1;
    def.for_each_leaf = [](const Shape *, const AABox &, LeafVisitor visit, void *context) {
        ShapeLeaf leaf = {};
        leaf.kind = ShapeLeaf::Kind::QUAD;
        leaf.count = 1;
        leaf.corners[0] = {-1, 0, -1};
        leaf.corners[1] = {-1, 0, 1};
        leaf.corners[2] = {1, 0, 1};
        leaf.corners[3] = {1, 0, -1};
        visit(context, leaf);
    };
    dispatch::init(&def, 1);
    Shape surface = {};
    surface.type = def.type;
    Ref<Shape> box_shape = box::create({.half_extents = vec3f::splat(0.5f)});
    LeafCache cache = {};
    PairScratch scratch;
    PairContext context = pair::create(scratch, vec3f::zero());
    context.leaf_cache = &cache;
    const auto refresh = [&](float x) {
        const Transform pose = transform::make(vec3f::make(x, 0.75f, 0), quatf::identity());
        container::collide_pair_container<true>(context, collide_shape::default_settings(), &surface, sub_shape::builder(), transform::identity(),
                                                box_shape, sub_shape::builder(), pose);
    };
    refresh(0);
    CHECK(ctx, cache.leaves.wide.length == 1);
    CachedWideLeaf &leaf = cache.leaves.wide[0];
    leaf.sat[0].type = leaf.sat[1].type = convex_manifold::Axis::FACE_A;
    refresh(0.5f);
    CHECK(ctx, leaf.sat[0].type == convex_manifold::Axis::FACE_A && leaf.sat[1].type == convex_manifold::Axis::FACE_A);
    leaf.kind = (uint8_t)ShapeLeaf::Kind::SHAPE;
    leaf.shape = box_shape;
    refresh(0);
    CHECK(ctx, leaf.sat[0].type == convex_manifold::Axis::INVALID && leaf.sat[1].type == convex_manifold::Axis::INVALID);
    leaf.sat[0].type = leaf.sat[1].type = convex_manifold::Axis::FACE_A;
    def.skips_pair_cache = true;
    shapes::set_shape_def(def);
    refresh(0);
    CHECK(ctx, !cache.valid && leaf.sat[0].type == convex_manifold::Axis::INVALID && leaf.sat[1].type == convex_manifold::Axis::INVALID);
    dispatch::init();
}
