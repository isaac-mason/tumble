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
    CHECK(ctx, cache.states.leaves.length == 1 && !cache.states.leaves[0].sat.hit);
    const AABox before = cache.query_bounds;
    rigid_body::set_position(world, hull, vec3f::make(-0.5625f, 0.75f, 0.625f), true);
    step_world(world);
    CHECK(ctx, !aabox::contains(before, cache.query_bounds));
    CHECK(ctx, cache.states.leaves.length == 1 && cache.states.leaves[0].sat.hit);
    rigid_body::set_shape(world, ground, floor, true);
    CHECK(ctx, cache.container == nullptr);
    step_world(world);
    CHECK(ctx, cache.container == floor && cache.states.leaves.length == 1 && !cache.states.leaves[0].sat.hit);
    release_world_scene(scene);
}

void test_leaf_cache_mesh_replay_order_and_tail(TestCtx &ctx) {
    dispatch::init();
    const float heights[] = {0, -0.5f, 0.125f, -0.25f, 0.25f, -0.125f, 0.375f};
    float positions[7 * 9];
    uint32_t indices[7 * 3];
    for (uint32_t i = 0; i < 7; i++) {
        const float y = heights[i];
        const float triangle[9] = {-1, y, -1, 0, y, 1, 1, y, -1};
        for (uint32_t j = 0; j < 9; j++) positions[9 * i + j] = triangle[j];
        for (uint32_t j = 0; j < 3; j++) indices[3 * i + j] = 3 * i + j;
    }

    Ref<Shape> ball = sphere::create({0.5f});
    auto settings = collide_shape::default_settings();
    settings.max_separation_distance = 0.03125f;
    const Transform parent = transform::make(vec3f::zero(), quatf::identity(), vec3f::make(-2, 0.5f, 1));
    const Transform pose = transform::make(vec3f::make(0, 0.5f + settings.max_separation_distance, 0), quatf::identity());
    for (uint32_t count = 1; count <= 7; count++) {
        Ref<Shape> floor = triangle_mesh::create({.positions = positions, .num_positions = 3 * count, .indices = indices, .num_indices = 3 * count});
        LeafCache cache = {};
        PairScratch scratch;
        PairContext context = pair::create(scratch, vec3f::zero());
        context.leaf_cache = &cache;
        container::collide_pair_container<true>(context, settings, floor, sub_shape::builder(), parent, ball, sub_shape::builder(), pose);
        CHECK(ctx, cache.states.leaves.length == count);
        CHECK(ctx, scratch.points.length == (count + 1) / 2);
        for (uint32_t i = 0; i < scratch.points.length; i++) CHECK(ctx, scratch.points[i].primitive == 2 * i);
    }
}

void test_leaf_cache_ordered_merge_and_cache_opt_out(TestCtx &ctx) {
    struct Surface : Shape {
        mutable uint32_t walks = 0;
        mutable uint32_t reads = 0;
    };
    ShapeDef def = {};
    def.type = ShapeType::USER_1;
    def.for_each_leaf_index = [](const Shape *shape, const AABox &bounds, LeafIndexVisitor visit, void *context) {
        static_cast<const Surface *>(shape)->walks++;
        const bool right = vec3f::x(aabox::center(bounds)) > 0;
        if (!right && !visit(context, 0)) return;
        if (!visit(context, 2)) return;
        if (right) visit(context, 3);
    };
    def.get_leaf = [](ShapeLeaf &leaf, const Shape *shape, uint32_t index) {
        static_cast<const Surface *>(shape)->reads++;
        leaf.kind = ShapeLeaf::Kind::QUAD;
        leaf.index = index;
        leaf.count = 4;
        leaf.active_edges = 0;
        leaf.corners[0] = {-4, 0, -4};
        leaf.corners[1] = {-4, 0, 4};
        leaf.corners[2] = {4, 0, 4};
        leaf.corners[3] = {4, 0, -4};
    };
    dispatch::init(&def, 1);
    Surface surface = {};
    surface.type = def.type;
    Ref<Shape> box_shape = box::create({.half_extents = vec3f::splat(0.5f)});
    LeafCache cache = {};
    PairScratch scratch;
    PairContext context = pair::create(scratch, vec3f::zero());
    context.leaf_cache = &cache;
    auto settings = collide_shape::default_settings();
    settings.max_separation_distance = 0.03f;
    const auto refresh = [&](float x) {
        const Transform pose = transform::make(vec3f::make(8, 0.75f, 0), quatf::identity());
        const Transform parent = transform::make(vec3f::make(x, 0, 0), quatf::identity(), vec3f::make(-2, 1, 1));
        container::collide_pair_container<true>(context, settings, &surface, sub_shape::builder(), parent,
                                                box_shape, sub_shape::builder(), pose);
    };
    refresh(6);
    CHECK_NEAR(ctx, vec3f::x(aabox::center(cache.query_bounds)), 8.0f, 1e-5f);
    const float extent = 0.5f + settings.max_separation_distance + quad_tree::MAX_AABB_MARGIN + settings.max_separation_distance;
    CHECK_NEAR(ctx, vec3f::x(aabox::extents(cache.query_bounds)), extent, 1e-5f);
    CHECK_NEAR(ctx, vec3f::x(aabox::extents(cache.local_bounds)), 0.5f * extent, 1e-5f);
    CHECK_NEAR(ctx, vec3f::y(aabox::extents(cache.local_bounds)), extent, 1e-5f);
    CHECK(ctx, cache.states.leaves.length == 2 && cache.states.leaves[1].index == 2);
    cache.states.second_axes.resize(2);
    cache.states.leaves[1].sat.type = cache.states.second_axes[1].type = convex_manifold::Axis::FACE_A;
    refresh(6);
    CHECK(ctx, surface.walks == 1 && surface.reads == 4);
    refresh(10);
    CHECK(ctx, surface.walks == 2 && surface.reads == 6);
    CHECK(ctx, cache.states.leaves.length == 2 && cache.states.leaves[0].index == 2 && cache.states.leaves[1].index == 3);
    CHECK(ctx, cache.states.leaves[0].sat.type == convex_manifold::Axis::FACE_A && cache.states.second_axes[0].type == convex_manifold::Axis::FACE_A);
    CHECK(ctx, cache.states.leaves[1].sat.type == convex_manifold::Axis::INVALID && cache.states.second_axes[1].type == convex_manifold::Axis::INVALID);
    def.skips_pair_cache = true;
    shapes::set_shape_def(def);
    refresh(10);
    CHECK(ctx, cache.container == nullptr && cache.states.leaves.length == 0 && cache.states.second_axes.length == 0);
    CHECK(ctx, surface.walks == 3 && surface.reads == 8);
    dispatch::init();
}

void test_leaf_cache_child_simplex(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> hull = many_faces();
    const CompoundShapeSettings::Child child = {vec3f::zero(), quatf::identity(), hull};
    Ref<Shape> shape = compound::create({.children = &child, .num_children = 1});
    Ref<Shape> ball = sphere::create({.radius = 0.5f});
    LeafCache cache = {};
    PairScratch scratch;
    PolytopeScratch polytopes[2];
    PairContext context = pair::create(scratch, vec3f::zero());
    context.leaf_cache = &cache;
    context.polytopes = polytopes;
    const Transform pose = transform::make(vec3f::make(0, 0.95f, 0), quatf::identity());
    container::collide_pair_container<true>(context, collide_shape::default_settings(), shape, sub_shape::builder(), transform::identity(),
                                            ball, sub_shape::builder(), pose);
    CHECK(ctx, cache.states.simplices.length == 1 && cache.states.simplices[0].size > 0);
}
