#include "physics/world_test_scene.h"
#include "physics/event_log.h"
#include "test.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/pair_manifold.h"
#include "tumble/physics/debug.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/scaled.h"

// a sphere of the caller's own, in user slot 1: its functions hand the built-in sphere's an inner shape, and count the
// geometries the narrowphase asks for

namespace {

struct BallShape : Shape {
    static constexpr ShapeType TYPE = ShapeType::USER_1;
    Ref<Shape> inner;
};

struct Counters {
    uint32_t geometries;
    uint32_t own_collides;
};

Counters counters;

const Shape *inner_of(const Shape *shape) { return shapes::as<BallShape>(shape).inner; }

void ball_set_support(Support &out, const Shape *shape, Vec3f scale) { sphere::set_support(out, inner_of(shape), scale); }
bool ball_get_convex_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch) {
    counters.geometries++;
    return convex::sphere_geometry(out, inner_of(shape), scale, scratch);
}
void ball_compute_mass_properties(MassProperties &out, const Shape *shape) {
    sphere::compute_mass_properties(out, inner_of(shape));
}
void ball_get_surface_normal(SurfaceNormalResult &io, const Shape *shape, SubShapeId sub_shape_id) {
    sphere::get_surface_normal(io, inner_of(shape), sub_shape_id);
}
void ball_get_supporting_face(SupportingFaceResult &io, Vec3f direction, const Shape *shape, SubShapeId sub_shape_id) {
    sphere::get_supporting_face(io, direction, inner_of(shape), sub_shape_id);
}
int32_t ball_get_material(const Shape *shape, SubShapeId) { return shape->material_id; }
float ball_get_inner_radius(const Shape *shape) { return sphere::get_inner_radius(inner_of(shape)); }
void ball_collide_point(CollidePointCollector &collector, const CollidePointSettings &settings, Vec3f point,
                        const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    sphere::collide_point_vs_sphere(collector, settings, point, inner_of(shape), sub_shape_id, transform);
}
void destroy_ball(Shape *shape) { shapes::release<BallShape>(shape); }

ShapeDef ball_def(bool skips_pair_cache) {
    ShapeDef def = {};
    def.type = ShapeType::USER_1;
    def.destroy = destroy_ball;
    def.set_support = ball_set_support;
    def.get_convex_geometry = ball_get_convex_geometry;
    def.compute_mass_properties = ball_compute_mass_properties;
    def.get_surface_normal = ball_get_surface_normal;
    def.get_supporting_face = ball_get_supporting_face;
    def.get_material = ball_get_material;
    def.get_inner_radius = ball_get_inner_radius;
    def.cast_ray = convex::cast_ray_vs_convex;
    def.collide_point = ball_collide_point;
    def.skips_pair_cache = skips_pair_cache;
    return shapes::define_shape(def);
}

/** registers the ball beside the built-ins and starts the counts over */
void init_with_ball(bool skips_pair_cache = false) {
    const ShapeDef def = ball_def(skips_pair_cache);
    dispatch::init(&def, 1);
    counters = {};
}

Shape *create_ball(float radius) {
    BallShape *shape = shapes::allocate<BallShape>();
    shape->inner = sphere::create({.radius = radius});
    shape->aabb = shape->inner->aabb;
    shape->center_of_mass = shape->inner->center_of_mass;
    shape->volume = shape->inner->volume;
    shape->material_id = 7;
    return shape;
}

WorldScene make_floor_scene() {
    WorldScene scene = {};
    WorldSettings settings = make_world_test_settings(scene.moving, scene.not_moving);
    scene.world = world::create(settings);
    step_events(*scene.world);
    add_body(scene, box::create({.half_extents = vec3f::make(10.0f, 0.5f, 10.0f)}), MotionType::STATIC, {0.0f, -0.5f, 0.0f});
    return scene;
}

BodyId add_awake_body(WorldScene &scene, Shape *shape, const Float3 &position) {
    RigidBodySettings settings = body_settings(shape, scene.moving, MotionType::DYNAMIC, position);
    settings.allow_sleeping = false;
    return rigid_body::create(*scene.world, settings);
}

}  // namespace

void test_user_shape_rests_through_the_generic_rows(TestCtx &ctx) {
    init_with_ball();
    Ref<Shape> shape = create_ball(0.5f);

    // on its own it collides with the box as any convex shape does, and its contacts report its material
    WorldScene scene = make_floor_scene();
    const BodyId alone = add_awake_body(scene, shape, {0.0f, 2.0f, 0.0f});
    for (uint32_t i = 0; i < 120; i++) step_world(*scene.world);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, alone)), 0.5f, 0.02f);
    bool material_reported = step_events(*scene.world).contacts_persisted.length > 0;
    for (uint32_t i = 0; i < step_events(*scene.world).contacts_persisted.length; i++) {
        const ContactEvent &event = step_events(*scene.world).contacts_persisted[i];
        const int32_t material = event.body_id_a == alone ? event.material_id_a : event.material_id_b;
        material_reported = material_reported && material == 7;
    }
    CHECK(ctx, material_reported);
    release_world_scene(scene);

    // as a compound's child and under a scale it gets the compound's and the wrapper's rows
    const CompoundShapeSettings::Child child = {vec3f::make(0.0f, 0.0f, 0.0f), quatf::identity(), shape};
    Ref<Shape> compound_shape = compound::create({.children = &child, .num_children = 1});
    Ref<Shape> scaled_shape = scaled::create({.shape = shape, .scale = vec3f::splat(2.0f)});
    scene = make_floor_scene();
    const BodyId in_compound = add_awake_body(scene, compound_shape, {-3.0f, 2.0f, 0.0f});
    const BodyId scaled_body = add_awake_body(scene, scaled_shape, {3.0f, 3.0f, 0.0f});
    for (uint32_t i = 0; i < 120; i++) step_world(*scene.world);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, in_compound)), 0.5f, 0.02f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, scaled_body)), 1.0f, 0.02f);
    release_world_scene(scene);

    compound_shape = nullptr;
    scaled_shape = nullptr;
    shape = nullptr;
}

/** steps a ball resting on the floor and counts the steps whose narrowphase asked it for no geometry: the cached ones */
uint32_t cached_steps_of_a_resting_ball(bool skips_pair_cache) {
    init_with_ball(skips_pair_cache);
    Ref<Shape> shape = create_ball(0.5f);
    WorldScene scene = make_floor_scene();
    add_awake_body(scene, shape, {0.0f, 0.5f, 0.0f});
    for (uint32_t i = 0; i < 60; i++) step_world(*scene.world);
    uint32_t cached = 0;
    for (uint32_t i = 0; i < 30; i++) {
        const uint32_t before = counters.geometries;
        step_world(*scene.world);
        if (counters.geometries == before) cached++;
    }
    release_world_scene(scene);
    shape = nullptr;
    return cached;
}

void test_user_shape_skipping_the_pair_cache_collides_every_step(TestCtx &ctx) {
    CHECK(ctx, cached_steps_of_a_resting_ball(false) > 0);
    CHECK(ctx, cached_steps_of_a_resting_ball(true) == 0);
}

void test_user_shape_skipping_the_cache_reaches_through_compounds_and_wrappers(TestCtx &ctx) {
    init_with_ball(true);
    Ref<Shape> shape = create_ball(0.5f);
    Ref<Shape> plain = sphere::create({.radius = 0.5f});
    const CompoundShapeSettings::Child children[2] = {{vec3f::make(0.0f, 0.0f, 0.0f), quatf::identity(), plain},
                                                      {vec3f::make(1.0f, 0.0f, 0.0f), quatf::identity(), shape}};
    Ref<Shape> with_ball = compound::create({.children = children, .num_children = 2});
    Ref<Shape> without_ball = compound::create({.children = children, .num_children = 1});
    Ref<Shape> scaled_ball = scaled::create({.shape = shape, .scale = vec3f::splat(2.0f)});
    CHECK(ctx, !shapes::caches_pairs(shape));
    CHECK(ctx, !shapes::caches_pairs(with_ball) && shapes::caches_pairs(without_ball));
    CHECK(ctx, !shapes::caches_pairs(scaled_ball) && shapes::caches_pairs(plain));
    scaled_ball = nullptr;
    with_ball = nullptr;
    without_ball = nullptr;
    plain = nullptr;
    shape = nullptr;
}

void counting_collide(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                      const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                      const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    counters.own_collides++;
    convex::collide_convex_vs_convex(collector, settings, shape_a, sub_shape_id_a, transform_a, shape_b, sub_shape_id_b, transform_b);
}

void counting_pair(PairContext &context, const CollideShapeSettings &settings, const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a,
                   const Transform &transform_a, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    counters.own_collides++;
    convex::collide_pair_convex_vs_convex(context, settings, shape_a, sub_shape_id_a, transform_a, shape_b, sub_shape_id_b, transform_b);
}

void test_user_shape_own_pair_row_replaces_the_generic_one(TestCtx &ctx) {
    init_with_ball(true);
    CHECK(ctx, shapes::pair_fn(ShapeType::USER_1, ShapeType::BOX) == convex::collide_pair_convex_vs_convex);
    shapes::set_pair_fn(ShapeType::USER_1, ShapeType::BOX, counting_pair);

    Ref<Shape> shape = create_ball(0.5f);
    WorldScene scene = make_floor_scene();
    const BodyId body = add_awake_body(scene, shape, {0.0f, 0.5f, 0.0f});
    for (uint32_t i = 0; i < 10; i++) step_world(*scene.world);
    CHECK(ctx, counters.own_collides == 10);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, body)), 0.5f, 0.02f);
    release_world_scene(scene);
    shape = nullptr;

    // a second init starts the tables over: the generic row is back
    init_with_ball();
    CHECK(ctx, shapes::pair_fn(ShapeType::USER_1, ShapeType::BOX) == convex::collide_pair_convex_vs_convex);
}

void test_user_shape_collide_query_row_does_not_replace_the_simulation(TestCtx &ctx) {
    init_with_ball(true);
    shapes::set_collide_shape_fn(ShapeType::USER_1, ShapeType::BOX, counting_collide);
    shapes::set_collide_shape_fn(ShapeType::BOX, ShapeType::USER_1, collide_shape::reversed_collide_shape_vs_shape<counting_collide>);
    CHECK(ctx, shapes::collide_fn(ShapeType::USER_1, ShapeType::BOX) == counting_collide);
    CHECK(ctx, shapes::pair_fn(ShapeType::USER_1, ShapeType::BOX) == convex::collide_pair_convex_vs_convex);

    Ref<Shape> shape = create_ball(0.5f);
    WorldScene scene = make_floor_scene();
    add_awake_body(scene, shape, {0.0f, 0.5f, 0.0f});
    for (uint32_t i = 0; i < 10; i++) step_world(*scene.world);
    CHECK(ctx, counters.own_collides == 0);
    release_world_scene(scene);
    shape = nullptr;
}

void draw_cross(DebugDraw &out, const Shape *, const Transform &transform, Color color) {
    const Vec3f at = transform.position;
    debug::line(out, vec3f::subtract(at, vec3f::make(1.0f, 0.0f, 0.0f)), vec3f::add(at, vec3f::make(1.0f, 0.0f, 0.0f)), color);
    debug::line(out, vec3f::subtract(at, vec3f::make(0.0f, 1.0f, 0.0f)), vec3f::add(at, vec3f::make(0.0f, 1.0f, 0.0f)), color);
}

void test_user_shape_draws_its_bounds_or_its_own_lines(TestCtx &ctx) {
    init_with_ball();
    Ref<Shape> shape = create_ball(0.5f);
    DebugDraw buffers;

    // no draw: the bounds' twelve edges, at the pose
    debug::shape(buffers, shape, vec3f::make(0.0f, 2.0f, 0.0f), quatf::identity(), {});
    CHECK(ctx, buffers.line_count == 12);
    float lowest = scalar::INF;
    for (uint32_t i = 0; i < buffers.line_count * 2; i++) lowest = scalar::min(lowest, buffers.lines[i].position.y);
    CHECK_NEAR(ctx, lowest, 1.5f, 1e-6f);

    // a def's draw replaces them
    ShapeDef def = ball_def(false);
    def.draw = draw_cross;
    dispatch::init(&def, 1);
    debug::clear(buffers);
    debug::shape(buffers, shape, vec3f::make(0.0f, 2.0f, 0.0f), quatf::identity(), {});
    CHECK(ctx, buffers.line_count == 2);
    CHECK_NEAR(ctx, buffers.lines[0].position.y, 2.0f, 1e-6f);

    shape = nullptr;
}

namespace {

/** two floors in user slots 2 and 3, each a plate a body rests on at its origin's height: one collided by its own pair function, one by its leaves */
struct PlateShape : Shape {
    static constexpr ShapeType TYPE = ShapeType::USER_2;
};

struct TilesShape : Shape {
    static constexpr ShapeType TYPE = ShapeType::USER_3;
};

constexpr uint32_t PLATE_FEATURE = 5;
uint32_t plate_pairs;
uint32_t plate_leaf_walks;

void plate_surface_normal(SurfaceNormalResult &io, const Shape *, SubShapeId) { io.normal = vec3f::axis_y(); }
void plate_supporting_face(SupportingFaceResult &io, Vec3f, const Shape *, SubShapeId) { io.face.num_vertices = 0; }
int32_t plate_material(const Shape *, SubShapeId) { return -1; }
void plate_cast_ray(CastRayCollector &collector, const CastRaySettings &, const Rayf &, const Shape *, const SubShapeIdBuilder &, const Transform &) {
    cast_ray::add_miss(collector);
}
void plate_collide_point(CollidePointCollector &, const CollidePointSettings &, Vec3f, const Shape *, const SubShapeIdBuilder &, const Transform &) {}
void destroy_plate(Shape *shape) { shapes::release<PlateShape>(shape); }
void destroy_tiles(Shape *shape) { shapes::release<TilesShape>(shape); }

/** the plate's top at its origin's height, any sphere above it: one point, named by a feature id */
void plate_collide_pair(PairContext &context, const CollideShapeSettings &settings, const Shape *, const SubShapeIdBuilder &plate_id,
                        const Transform &plate_transform, const Shape *ball, const SubShapeIdBuilder &ball_id, const Transform &ball_transform,
                        bool plate_is_a) {
    plate_pairs++;
    const float radius = 0.5f * vec3f::y(aabox::size(ball->aabb)) * vec3f::y(ball_transform.scale);
    const Vec3f centre = ball_transform.position;
    const float top = vec3f::y(plate_transform.position);
    if (vec3f::y(centre) - radius - top > settings.max_separation_distance) return;
    const Vec3f on_ball = vec3f::subtract(vec3f::make(vec3f::x(centre), vec3f::y(centre) - radius, vec3f::z(centre)), context.base);
    const Vec3f on_plate = vec3f::subtract(vec3f::make(vec3f::x(centre), top, vec3f::z(centre)), context.base);
    PairPoint point = {};
    point.feature = PLATE_FEATURE;
    point.primitive = UINT32_MAX;
    vec3f::store(point.on_a, plate_is_a ? on_plate : on_ball);
    vec3f::store(point.on_b, plate_is_a ? on_ball : on_plate);
    const Vec3f up = plate_is_a ? vec3f::axis_y() : vec3f::negate(vec3f::axis_y());
    pair::add_manifold(context, up, &point, 1, plate_is_a ? plate_id.value : ball_id.value, plate_is_a ? ball_id.value : plate_id.value);
}

/** one quad, 20 m a side, whose corners the plate's origin carries; no `get_leaf`, so the engine walks it every step */
void plate_for_each_leaf(const Shape *, const AABox &, LeafVisitor visit, void *context) {
    plate_leaf_walks++;
    ShapeLeaf leaf = {};
    leaf.kind = ShapeLeaf::Kind::QUAD;
    leaf.index = 0;
    leaf.count = 1;
    leaf.corners[0] = {-10.0f, 0.0f, -10.0f};
    leaf.corners[1] = {-10.0f, 0.0f, 10.0f};
    leaf.corners[2] = {10.0f, 0.0f, 10.0f};
    leaf.corners[3] = {10.0f, 0.0f, -10.0f};
    leaf.active_edges = 0xF;
    visit(context, leaf);
}

void init_with_plates() {
    ShapeDef defs[3] = {};
    defs[0] = ball_def(false);
    for (uint32_t i = 1; i < 3; i++) {
        defs[i].type = i == 1 ? PlateShape::TYPE : TilesShape::TYPE;
        defs[i].destroy = i == 1 ? destroy_plate : destroy_tiles;
        defs[i].get_surface_normal = plate_surface_normal;
        defs[i].get_supporting_face = plate_supporting_face;
        defs[i].get_material = plate_material;
        defs[i].cast_ray = plate_cast_ray;
        defs[i].collide_point = plate_collide_point;
    }
    defs[1].collide_pair = plate_collide_pair;
    defs[2].for_each_leaf = plate_for_each_leaf;
    defs[1] = shapes::define_shape(defs[1]);
    defs[2] = shapes::define_shape(defs[2]);
    dispatch::init(defs, 3);
    counters = {};
    plate_pairs = 0;
    plate_leaf_walks = 0;
}

template <typename T>
Shape *create_plate() {
    T *shape = shapes::allocate<T>();
    shape->aabb = aabox::make(vec3f::make(-10.0f, -1.0f, -10.0f), vec3f::make(10.0f, 0.0f, 10.0f));
    shape->center_of_mass = vec3f::make(0.0f, -0.5f, 0.0f);
    shape->volume = 1.0f;
    shape->material_id = -1;
    return shape;
}

/** a ball dropped on the plate: its height at rest, and the contact points the step's events name */
template <typename T>
float rest_on_plate(uint32_t &out_persisted) {
    init_with_plates();
    Ref<Shape> plate = create_plate<T>();
    Ref<Shape> ball = create_ball(0.5f);
    WorldScene scene = {};
    WorldSettings settings = make_world_test_settings(scene.moving, scene.not_moving);
    scene.world = world::create(settings);
    step_events(*scene.world);
    add_body(scene, plate, MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    const BodyId body = add_awake_body(scene, ball, {0.3f, 1.5f, -0.2f});
    for (uint32_t i = 0; i < 180; i++) step_world(*scene.world);
    out_persisted = step_events(*scene.world).contacts_persisted.length;
    const float height = vec3f::y(rigid_body::get_position(*scene.world, body));
    release_world_scene(scene);
    ball = nullptr;
    plate = nullptr;
    return height;
}

}  // namespace

void test_user_shape_own_pair_function_writes_manifolds_with_feature_ids(TestCtx &ctx) {
    uint32_t persisted;
    const float height = rest_on_plate<PlateShape>(persisted);
    CHECK_NEAR(ctx, height, 0.5f, 0.02f);
    CHECK(ctx, persisted > 0);
    CHECK(ctx, plate_pairs > 0);
    CHECK(ctx, plate_leaf_walks == 0);
}

void test_user_shape_container_without_get_leaf_collides_by_walking_its_leaves(TestCtx &ctx) {
    uint32_t persisted;
    const float height = rest_on_plate<TilesShape>(persisted);
    CHECK_NEAR(ctx, height, 0.5f, 0.02f);
    CHECK(ctx, persisted > 0);
    CHECK(ctx, plate_pairs == 0);
    CHECK(ctx, plate_leaf_walks > 0);
}
