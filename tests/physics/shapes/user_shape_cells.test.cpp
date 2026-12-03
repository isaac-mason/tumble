#include "physics/world_test_scene.h"
#include "physics/event_log.h"
#include "test.h"
#include "test_math.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/mass_properties.h"
#include "tumble/physics/query.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/cylinder.h"
#include "tumble/physics/shapes/convex.h"

// a grid of 1 m cubes in user slot 2, its sub shape id naming a cell, as a voxel shape is: not convex, so its own collide
// and cast rows hand each solid cell's cube to the narrowphase, and every call that takes a sub shape id reads the
// cell back. a sphere of its own in user slot 1 stands for any other user type

namespace {

struct CellsShape : Shape {
    static constexpr ShapeType TYPE = ShapeType::USER_2;
    /** cells a side, in local space [0, size) on each axis */
    uint32_t size;
    /** size^3, x fastest then z then y */
    const uint8_t *solid;
    /** a material id per cell */
    const int32_t *materials;
    /** the cube every cell is, its centre at the cell's */
    Ref<Shape> cube;
};

const CellsShape &cells_of(const Shape *shape) { return shapes::as<CellsShape>(shape); }

uint32_t cell_count(const CellsShape &cells) { return cells.size * cells.size * cells.size; }

void cell_at(uint32_t &x, uint32_t &y, uint32_t &z, const CellsShape &cells, uint32_t index) {
    x = index % cells.size;
    z = (index / cells.size) % cells.size;
    y = index / (cells.size * cells.size);
}

CompoundShape::Child cell_child(const CellsShape &cells, uint32_t index) {
    uint32_t x, y, z;
    cell_at(x, y, z, cells, index);
    return {{(float)x + 0.5f, (float)y + 0.5f, (float)z + 0.5f}, {0.0f, 0.0f, 0.0f, 1.0f}, cells.cube};
}

/** the cell an id names and what is left of the id below it; false for an id naming no solid cell */
bool pop_cell(uint32_t &out_index, SubShapeId &out_remainder, const CellsShape &cells, SubShapeId sub_shape_id) {
    SubShapeIdBuilder::PopResult popped;
    sub_shape::pop_index(popped, sub_shape_id, cell_count(cells));
    if (popped.value >= cell_count(cells) || cells.solid[popped.value] == 0) return false;
    out_index = popped.value;
    out_remainder = popped.remainder;
    return true;
}

void cells_compute_mass_properties(MassProperties &out, const Shape *shape) {
    mass_properties::set_mass_and_inertia_of_solid_box(out, aabox::size(shape->aabb), 1000.0f);
}

void cells_get_surface_normal(SurfaceNormalResult &io, const Shape *shape, SubShapeId sub_shape_id) {
    const CellsShape &cells = cells_of(shape);
    uint32_t index;
    SubShapeId remainder;
    if (!pop_cell(index, remainder, cells, sub_shape_id)) return;
    const CompoundShape::Child child = cell_child(cells, index);
    io.position = vec3f::subtract(io.position, vec3f::load(child.position));
    shapes::def_of(cells.cube).get_surface_normal(io, cells.cube, remainder);
}

void cells_get_supporting_face(SupportingFaceResult &io, Vec3f direction, const Shape *shape, SubShapeId sub_shape_id) {
    const CellsShape &cells = cells_of(shape);
    uint32_t index;
    SubShapeId remainder;
    if (!pop_cell(index, remainder, cells, sub_shape_id)) return;
    const CompoundShape::Child child = cell_child(cells, index);
    io.transform = mat4f::multiply(io.transform, mat4f::from_rotation_translation(quatf::identity(), vec3f::multiply(vec3f::load(child.position), io.scale)));
    shapes::def_of(cells.cube).get_supporting_face(io, direction, cells.cube, remainder);
}

int32_t cells_get_material(const Shape *shape, SubShapeId sub_shape_id) {
    const CellsShape &cells = cells_of(shape);
    uint32_t index;
    SubShapeId remainder;
    return pop_cell(index, remainder, cells, sub_shape_id) ? cells.materials[index] : -1;
}

void cells_get_leaf_shape(GetLeafShapeResult &out, const Shape *shape, SubShapeId sub_shape_id) {
    const CellsShape &cells = cells_of(shape);
    uint32_t index;
    SubShapeId remainder;
    if (!pop_cell(index, remainder, cells, sub_shape_id)) {
        out.shape = nullptr;
        out.remainder = sub_shape::EMPTY_SUB_SHAPE_ID;
        return;
    }
    shapes::get_leaf_shape(out, cells.cube, remainder);
}

float cells_get_inner_radius(const Shape *) { return 0.5f; }

void cells_cast_ray(CastRayCollector &collector, const CastRaySettings &settings, const Rayf &ray,
                    const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    const CellsShape &cells = cells_of(shape);
    for (uint32_t i = 0; i < cell_count(cells); i++) {
        if (cells.solid[i] == 0) continue;
        SubShapeIdBuilder cell_id;
        sub_shape::push_index(cell_id, sub_shape_id, i, cell_count(cells));
        Transform at;
        compound::child_transform(at, transform, cell_child(cells, i));
        shapes::def_of(cells.cube).cast_ray(collector, settings, ray, cells.cube, cell_id, at);
    }
}

void cells_collide_point(CollidePointCollector &collector, const CollidePointSettings &settings, Vec3f point,
                         const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    const CellsShape &cells = cells_of(shape);
    for (uint32_t i = 0; i < cell_count(cells); i++) {
        if (cells.solid[i] == 0) continue;
        SubShapeIdBuilder cell_id;
        sub_shape::push_index(cell_id, sub_shape_id, i, cell_count(cells));
        Transform at;
        compound::child_transform(at, transform, cell_child(cells, i));
        shapes::def_of(cells.cube).collide_point(collector, settings, point, cells.cube, cell_id, at);
    }
}

bool cell_solid(const void *context, int x, int y, int z) {
    const CellsShape &cells = *static_cast<const CellsShape *>(context);
    const int size = (int)cells.size;
    if (x < 0 || y < 0 || z < 0 || x >= size || y >= size || z >= size) return false;
    return cells.solid[(uint32_t)(y * size * size + z * size + x)] != 0;
}

/**
 * a convex a against the cells' exposed faces, each face's triangles in a's frame, so the seams between cells catch
 * nothing; anything else against each solid cell's cube
 */
void collide_shape_vs_cells(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                            const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                            const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const CellsShape &cells = cells_of(shape_b);
    static PolytopeScratch scratch;
    ConvexGeometry geometry;
    const bool convex_a = convex::get_convex_geometry(geometry, shape_a, transform_a.scale, scratch);
    const Mat4f a_in_world = mat4f::from_rotation_translation(transform_a.quaternion, transform_a.position);
    Mat4f world_to_a = mat4f::identity();
    mat4f::invert(world_to_a, a_in_world);
    const Mat4f cells_to_a = mat4f::multiply(world_to_a, mat4f::from_rotation_translation(transform_b.quaternion, transform_b.position));
    for (uint32_t i = 0; i < cell_count(cells); i++) {
        if (cells.solid[i] == 0) continue;
        SubShapeIdBuilder cell_id;
        sub_shape::push_index(cell_id, sub_shape_id_b, i, cell_count(cells));
        if (!convex_a) {
            Transform at;
            compound::child_transform(at, transform_b, cell_child(cells, i));
            shapes::collide_fn(shape_a->type, cells.cube->type)(collector, settings, shape_a, sub_shape_id_a, transform_a, cells.cube, cell_id, at);
            continue;
        }
        uint32_t x, y, z;
        cell_at(x, y, z, cells, i);
        CellFace faces[6];
        const uint32_t face_count = convex::exposed_cell_faces(faces, (int)x, (int)y, (int)z, cell_solid, &cells);
        for (uint32_t f = 0; f < face_count; f++) {
            Float3 corners[4];
            for (uint32_t k = 0; k < 4; k++) vec3f::store(corners[k], vec3f::transform_mat4(vec3f::load(faces[f].corners[k]), cells_to_a));
            LocalManifold manifolds[2];
            Float3 triangles[6];
            convex::collide_geometry_and_cell_face(manifolds, triangles, geometry, corners, faces[f].active_edges, settings.max_separation_distance);
            convex::add_cell_face_hit(collector, settings, manifolds, shape_a, sub_shape_id_a.value, triangles, cell_id.value, a_in_world, transform_a.scale);
            if (collide_shape::should_early_out(collector)) return;
        }
    }
}

/** the cells as shape a: through the convex row with a and b swapped */
void collide_cells_vs_shape(CollideShapeCollector &collector, const CollideShapeSettings &settings,
                            const Shape *shape_a, const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a,
                            const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    if (shape_b->type == ShapeType::USER_2) {
        const CellsShape &cells = cells_of(shape_a);
        for (uint32_t i = 0; i < cell_count(cells); i++) {
            if (cells.solid[i] == 0) continue;
            SubShapeIdBuilder cell_id;
            sub_shape::push_index(cell_id, sub_shape_id_a, i, cell_count(cells));
            Transform at;
            compound::child_transform(at, transform_a, cell_child(cells, i));
            shapes::collide_fn(cells.cube->type, shape_b->type)(collector, settings, cells.cube, cell_id, at, shape_b, sub_shape_id_b, transform_b);
        }
        return;
    }
    collide_shape::reversed_collide_shape_vs_shape<collide_shape_vs_cells>(collector, settings, shape_a, sub_shape_id_a, transform_a, shape_b,
                                                                           sub_shape_id_b, transform_b);
}

void cast_shape_vs_cells(CastShapeCollector &collector, const CastShapeSettings &settings, const Shape *shape_a,
                         const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, Vec3f displacement_a,
                         const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const CellsShape &cells = cells_of(shape_b);
    for (uint32_t i = 0; i < cell_count(cells); i++) {
        if (cells.solid[i] == 0) continue;
        SubShapeIdBuilder cell_id;
        sub_shape::push_index(cell_id, sub_shape_id_b, i, cell_count(cells));
        Transform at;
        compound::child_transform(at, transform_b, cell_child(cells, i));
        shapes::cast_fn(shape_a->type, cells.cube->type)(collector, settings, shape_a, sub_shape_id_a, transform_a, displacement_a, cells.cube,
                                                         cell_id, at);
    }
}

void cast_cells_vs_shape(CastShapeCollector &collector, const CastShapeSettings &settings, const Shape *shape_a,
                         const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, Vec3f displacement_a,
                         const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const CellsShape &cells = cells_of(shape_a);
    for (uint32_t i = 0; i < cell_count(cells); i++) {
        if (cells.solid[i] == 0) continue;
        SubShapeIdBuilder cell_id;
        sub_shape::push_index(cell_id, sub_shape_id_a, i, cell_count(cells));
        Transform at;
        compound::child_transform(at, transform_a, cell_child(cells, i));
        shapes::cast_fn(cells.cube->type, shape_b->type)(collector, settings, cells.cube, cell_id, at, displacement_a, shape_b, sub_shape_id_b,
                                                         transform_b);
    }
}

/** the user sphere: the built-in sphere's functions over an inner shape */
struct BallShape : Shape {
    static constexpr ShapeType TYPE = ShapeType::USER_1;
    Ref<Shape> inner;
};
const Shape *inner_of(const Shape *shape) { return shapes::as<BallShape>(shape).inner; }
void ball_set_support(Support &out, const Shape *shape, Vec3f scale) { sphere::set_support(out, inner_of(shape), scale); }
bool ball_get_convex_geometry(ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch) {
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

/** the two user types beside the built-ins, the cells' rows against every convex type, user ones too, and themselves */
void init_cells() {
    ShapeDef defs[2] = {};
    defs[0].type = ShapeType::USER_1;
    defs[0].destroy = [](Shape *shape) { shapes::release<BallShape>(shape); };
    defs[0].set_support = ball_set_support;
    defs[0].get_convex_geometry = ball_get_convex_geometry;
    defs[0].compute_mass_properties = ball_compute_mass_properties;
    defs[0].get_surface_normal = ball_get_surface_normal;
    defs[0].get_supporting_face = ball_get_supporting_face;
    defs[0].get_material = ball_get_material;
    defs[0].get_inner_radius = ball_get_inner_radius;
    defs[0].cast_ray = convex::cast_ray_vs_convex;
    defs[0].collide_point = convex::collide_point_vs_convex;
    defs[0] = shapes::define_shape(defs[0]);

    defs[1].type = ShapeType::USER_2;
    defs[1].destroy = [](Shape *shape) { shapes::release<CellsShape>(shape); };
    defs[1].compute_mass_properties = cells_compute_mass_properties;
    defs[1].get_surface_normal = cells_get_surface_normal;
    defs[1].get_supporting_face = cells_get_supporting_face;
    defs[1].get_material = cells_get_material;
    defs[1].get_inner_radius = cells_get_inner_radius;
    defs[1].get_leaf_shape = cells_get_leaf_shape;
    defs[1].cast_ray = cells_cast_ray;
    defs[1].collide_point = cells_collide_point;
    defs[1].skips_pair_cache = true;
    defs[1] = shapes::define_shape(defs[1]);
    dispatch::init(defs, 2);

    for (uint32_t type = 0; type < shapes::SHAPE_TYPE_COUNT; type++) {
        const ShapeType other = shapes::shape_defs[type].type;
        if (shapes::shape_defs[type].set_support == nullptr) continue;
        shapes::set_collide_shape_fn(ShapeType::USER_2, other, collide_cells_vs_shape);
        shapes::set_collide_shape_fn(other, ShapeType::USER_2, collide_shape_vs_cells);
        shapes::set_cast_shape_fn(other, ShapeType::USER_2, cast_shape_vs_cells);
        shapes::set_cast_shape_fn(ShapeType::USER_2, other, cast_cells_vs_shape);
    }
    shapes::set_collide_shape_fn(ShapeType::USER_2, ShapeType::USER_2, collide_cells_vs_shape);
    shapes::set_cast_shape_fn(ShapeType::USER_2, ShapeType::USER_2, cast_cells_vs_shape);
}

Shape *create_cells(uint32_t size, const uint8_t *solid, const int32_t *materials, Shape *cube) {
    CellsShape *shape = shapes::allocate<CellsShape>();
    shape->size = size;
    shape->solid = solid;
    shape->materials = materials;
    shape->cube = cube;
    AABox bounds = aabox::empty();
    float volume = 0.0f;
    for (uint32_t i = 0; i < cell_count(*shape); i++) {
        if (solid[i] == 0) continue;
        uint32_t x, y, z;
        cell_at(x, y, z, *shape, i);
        bounds = aabox::union_(bounds, aabox::make(vec3f::make((float)x, (float)y, (float)z), vec3f::make((float)x + 1.0f, (float)y + 1.0f, (float)z + 1.0f)));
        volume += 1.0f;
    }
    shape->aabb = bounds;
    shape->center_of_mass = aabox::center(bounds);
    shape->volume = volume;
    shape->material_id = -1;
    return shape;
}

/** a 6 x 6 floor of cells, one deep, every cell its own material: 100 + its index */
struct Floor {
    uint8_t solid[6 * 6 * 6];
    int32_t materials[6 * 6 * 6];
    Ref<Shape> shape;
};

void make_floor(Floor &floor, Shape *cube) {
    for (uint32_t i = 0; i < 6 * 6 * 6; i++) {
        floor.solid[i] = i < 6 * 6 ? 1 : 0;
        floor.materials[i] = 100 + (int32_t)i;
    }
    floor.shape = create_cells(6, floor.solid, floor.materials, cube);
}

/** the floor's top at y 0, its cells at x and z in [-3, 3) */
BodyId add_floor_body(WorldScene &scene, Shape *floor) {
    return add_body(scene, floor, MotionType::STATIC, {-3.0f, -1.0f, -3.0f});
}

BodyId add_awake_body(WorldScene &scene, Shape *shape, const Float3 &position) {
    RigidBodySettings settings = body_settings(shape, scene.moving, MotionType::DYNAMIC, position);
    settings.allow_sleeping = false;
    return rigid_body::create(*scene.world, settings);
}

float tilt(const World &world, BodyId body) { return 2.0f * scalar::acos(scalar::min(1.0f, scalar::abs(quatf::w(rigid_body::get_quaternion(world, body))))); }

}  // namespace

void test_user_shape_cells_hold_a_box_flat_and_their_contacts_name_cells(TestCtx &ctx) {
    Ref<Shape> cube = box::create({.half_extents = vec3f::splat(0.5f)});
    Floor floor;
    make_floor(floor, cube);
    // after the scene, whose making starts the tables over with the built-ins alone
    WorldScene scene = make_world_scene(ctx);
    init_cells();
    const BodyId ground = add_floor_body(scene, floor.shape);
    const BodyId crate = add_awake_body(scene, box::create({.half_extents = vec3f::splat(0.5f)}), {0.2f, 2.0f, 0.3f});
    for (uint32_t i = 0; i < 120; i++) step_world(*scene.world);

    // resting flat on the cells' faces: the supporting faces the cells' ids name gave a manifold, not a point
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, crate)), 0.5f, 0.02f);
    CHECK(ctx, tilt(*scene.world, crate) < 0.01f);

    // every contact names a top cell under the crate, and reports that cell's material; skipping the pair cache, the
    // pair collides anew each step and persists
    const EventLog &events = step_events(*scene.world);
    CHECK(ctx, events.contacts_persisted.length > 0);
    for (uint32_t i = 0; i < events.contacts_persisted.length; i++) {
        const ContactEvent &event = events.contacts_persisted[i];
        const bool ground_is_a = event.body_id_a == ground;
        const SubShapeId id = ground_is_a ? event.sub_shape_id_a : event.sub_shape_id_b;
        uint32_t index;
        SubShapeId remainder;
        CHECK(ctx, pop_cell(index, remainder, cells_of(floor.shape), id));
        uint32_t x, y, z;
        cell_at(x, y, z, cells_of(floor.shape), index);
        CHECK(ctx, y == 0 && (x == 2 || x == 3) && (z == 2 || z == 3));
        CHECK(ctx, (ground_is_a ? event.material_id_a : event.material_id_b) == 100 + (int32_t)index);
    }
    release_world_scene(scene);
    floor.shape = nullptr;
    cube = nullptr;
}

void test_user_shape_cells_body_rests_on_cells_and_beside_a_user_sphere(TestCtx &ctx) {
    Ref<Shape> cube = box::create({.half_extents = vec3f::splat(0.5f)});
    Floor floor;
    make_floor(floor, cube);

    // a plank of two cells, dynamic: its mass from its def, its pairs with the floor through the cells' own rows both ways
    uint8_t plank_solid[8] = {1, 1, 0, 0, 0, 0, 0, 0};
    int32_t plank_materials[8] = {};
    Ref<Shape> plank = create_cells(2, plank_solid, plank_materials, cube);

    BallShape *ball = shapes::allocate<BallShape>();
    Ref<Shape> held_ball = ball;
    ball->inner = sphere::create({.radius = 0.5f});
    ball->aabb = ball->inner->aabb;
    ball->center_of_mass = ball->inner->center_of_mass;
    ball->volume = ball->inner->volume;
    ball->material_id = -1;

    WorldScene scene = make_world_scene(ctx);
    init_cells();
    add_floor_body(scene, floor.shape);
    const BodyId plank_body = add_awake_body(scene, plank, {-1.7f, 1.5f, 0.2f});
    const BodyId ball_body = add_awake_body(scene, ball, {1.5f, 2.0f, -1.5f});
    CHECK_NEAR(ctx, rigid_body::get_inverse_mass(*scene.world, plank_body), 1.0f / 2000.0f, 1e-9f);
    for (uint32_t i = 0; i < 180; i++) step_world(*scene.world);

    // the plank's origin is its low corner, so it rests at y 0, flat
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, plank_body)), 0.0f, 0.02f);
    CHECK(ctx, tilt(*scene.world, plank_body) < 0.01f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, ball_body)), 0.5f, 0.02f);
    release_world_scene(scene);

    held_ball = nullptr;
    plank = nullptr;
    floor.shape = nullptr;
    cube = nullptr;
}

void test_user_shape_cells_queries_name_the_cell_they_meet(TestCtx &ctx) {
    Ref<Shape> cube = box::create({.half_extents = vec3f::splat(0.5f)});
    Floor floor;
    make_floor(floor, cube);
    WorldScene scene = make_world_scene(ctx);
    init_cells();
    const BodyId ground = add_floor_body(scene, floor.shape);
    Filter filter = filter::create(scene.world->settings.layers);

    // straight down over the cell at x 4, z 1 (world x 1.5, z -1.5): the top at y 0, its normal up, read from the cell
    const Rayf ray = {vec3f::make(1.5f, 5.0f, -1.5f), vec3f::make(0.0f, -1.0f, 0.0f), 10.0f};
    CastRayCollector down = cast_ray::create_collector(CollectorKind::CLOSEST);
    query::cast_ray(*scene.world, down, cast_ray::default_settings(), ray, filter);
    const CastRayHit *hit = cast_ray::hit(down);
    CHECK(ctx, hit != nullptr);
    if (hit != nullptr) {
        CHECK_NEAR(ctx, hit->fraction, 0.5f, 1e-5f);
        uint32_t index;
        SubShapeId remainder;
        CHECK(ctx, pop_cell(index, remainder, cells_of(floor.shape), hit->sub_shape_id));
        CHECK(ctx, index == 1 * 6 + 4);
        const Vec3f point = vec3f::scale_and_add(ray.origin, ray.direction, ray.length * hit->fraction);
        const Vec3f normal = rigid_body::get_world_space_surface_normal(*scene.world, ground, hit->sub_shape_id, point);
        CHECK(ctx, vec3f::y(normal) > 0.999f);
    }
    down = {};

    // a point inside a cell, and one in the empty layer above
    CollidePointCollector inside = collide_point::create_collector(CollectorKind::ALL);
    query::collide_point(*scene.world, inside, collide_point::default_settings(), vec3f::make(-2.5f, -0.5f, 2.5f), filter);
    CHECK(ctx, inside.hits.length == 1 && inside.hits[0].sub_shape_id_b != sub_shape::EMPTY_SUB_SHAPE_ID);
    collide_point::reset(inside);
    query::collide_point(*scene.world, inside, collide_point::default_settings(), vec3f::make(-2.5f, 0.5f, 2.5f), filter);
    CHECK(ctx, inside.hits.length == 0);

    // a sphere swept down onto the same cell: it touches at y 0 and names the cell
    Ref<Shape> probe = sphere::create({.radius = 0.25f});
    CastShapeCollector sweep = cast_shape::create_collector(CollectorKind::CLOSEST);
    const Transform start = pose({1.5f, 2.25f, -1.5f});
    query::cast_shape(*scene.world, sweep, cast_shape::default_settings(), probe, start, vec3f::make(0.0f, -4.0f, 0.0f), filter);
    const CastShapeHit *touch = cast_shape::hit(sweep);
    CHECK(ctx, touch != nullptr);
    if (touch != nullptr) {
        CHECK_NEAR(ctx, touch->fraction, 0.5f, 1e-3f);
        uint32_t index;
        SubShapeId remainder;
        CHECK(ctx, pop_cell(index, remainder, cells_of(floor.shape), touch->sub_shape_id_b) && index == 1 * 6 + 4);
    }
    probe = nullptr;

    // a plank of cells swept down onto the floor of cells: its low face, at its origin, meets the top at y 0
    uint8_t plank_solid[8] = {1, 1, 0, 0, 0, 0, 0, 0};
    int32_t plank_materials[8] = {};
    Ref<Shape> plank = create_cells(2, plank_solid, plank_materials, cube);
    CastShapeCollector drop = cast_shape::create_collector(CollectorKind::CLOSEST);
    const Transform above = pose({-1.7f, 3.0f, 0.2f});
    query::cast_shape(*scene.world, drop, cast_shape::default_settings(), plank, above, vec3f::make(0.0f, -4.0f, 0.0f), filter);
    const CastShapeHit *landing = cast_shape::hit(drop);
    CHECK(ctx, landing != nullptr);
    if (landing != nullptr) {
        CHECK_NEAR(ctx, landing->fraction, 0.75f, 1e-3f);
        uint32_t index;
        SubShapeId remainder;
        CHECK(ctx, pop_cell(index, remainder, cells_of(plank), landing->sub_shape_id_a) && pop_cell(index, remainder, cells_of(floor.shape), landing->sub_shape_id_b));
    }
    plank = nullptr;

    release_world_scene(scene);
    floor.shape = nullptr;
    cube = nullptr;
}

/** a body slid across the floor's cell seams without friction: the largest vertical speed it picks up, and how far it rises */
static void slide_over_seams(TestCtx &ctx, float &out_max_vertical_speed, float &out_rise, Shape *shape, float rest_height) {
    Ref<Shape> cube = box::create({.half_extents = vec3f::splat(0.5f)});
    Floor floor;
    make_floor(floor, cube);
    WorldScene scene = make_world_scene(ctx);
    init_cells();
    add_floor_body(scene, floor.shape);
    RigidBodySettings settings = body_settings(shape, scene.moving, MotionType::DYNAMIC, {-2.6f, rest_height, 0.1f});
    settings.allow_sleeping = false;
    settings.friction = 0.0f;
    const BodyId body = rigid_body::create(*scene.world, settings);
    rigid_body::set_linear_velocity(*scene.world, body, vec3f::make(3.0f, 0.0f, 0.0f));
    out_max_vertical_speed = 0.0f;
    out_rise = 0.0f;
    for (uint32_t i = 0; i < 90 && vec3f::x(rigid_body::get_position(*scene.world, body)) < 2.4f; i++) {
        step_world(*scene.world);
        if (i < 10) continue;
        out_max_vertical_speed = scalar::max(out_max_vertical_speed, scalar::abs(vec3f::y(rigid_body::get_linear_velocity(*scene.world, body))));
        out_rise = scalar::max(out_rise, vec3f::y(rigid_body::get_position(*scene.world, body)) - rest_height);
    }
    release_world_scene(scene);
    floor.shape = nullptr;
}

void test_user_shape_cells_bodies_slide_over_cell_seams_without_bumping(TestCtx &ctx) {
    const struct {
        Ref<Shape> shape;
        float rest_height;
    } cases[] = {
        {box::create({.half_extents = vec3f::splat(0.4f)}), 0.4f},
        {sphere::create({.radius = 0.4f}), 0.4f},
        {capsule::create({.half_height_of_cylinder = 0.3f, .radius = 0.25f}), 0.55f},
        {cylinder::create({.half_height = 0.3f, .radius = 0.3f}), 0.3f},
    };
    for (const auto &c : cases) {
        float speed, rise;
        slide_over_seams(ctx, speed, rise, c.shape, c.rest_height);
        CHECK(ctx, speed < 0.05f);
        CHECK(ctx, rise < 0.005f);
    }
}

void test_user_shape_unreduced_cell_triangles_survive_recycling_and_edit(TestCtx &ctx) {
    Ref<Shape> cube = box::create({.half_extents = vec3f::splat(0.5f)});
    Floor floor;
    make_floor(floor, cube);
    WorldScene scene = make_world_scene(ctx);
    init_cells();
    World &world = *scene.world;
    world.settings.gravity_enabled = false;
    world.settings.narrowphase.use_manifold_reduction = false;
    const BodyId terrain = add_floor_body(scene, floor.shape);
    const BodyId box = add_awake_body(scene, box::create({.half_extents = vec3f::splat(0.125f)}), {0.5f, 0.125f, 0.5f});
    for (int frame = 0; frame < 3; ++frame) {
        if (frame == 2) rigid_body::set_position(world, box, vec3f::make(.75f, .125f, .25f), false);
        step_world(world);
        const EventLog &log = step_events(world);
        CHECK(ctx, world.contact_constraints.contact_indices.length == 1);
        CHECK(ctx, log.contacts_added.length == (frame == 0 ? 1u : 0u));
        CHECK(ctx, log.contacts_persisted.length == (frame == 0 ? 0u : 1u));
        CHECK(ctx, log.contacts_removed.length == 0);
    }
    floor.solid[3 + 6 * 3] = 0;
    rigid_body::set_shape(world, terrain, floor.shape, false);
    step_world(world);
    CHECK(ctx, world.contact_constraints.contact_indices.length == 0);
    CHECK(ctx, step_events(world).contacts_removed.length == 1);
    release_world_scene(scene);
}

void test_user_shape_live_reduction_toggle_regroups_stationary_cells(TestCtx &ctx) {
    Ref<Shape> cube = box::create({.half_extents = vec3f::splat(.5f)});
    Floor floor;
    make_floor(floor, cube);
    WorldScene scene = make_world_scene(ctx);
    init_cells();
    World &world = *scene.world;
    world.settings.gravity_enabled = false;
    const auto terrain = add_floor_body(scene, floor.shape);
    add_awake_body(scene, box::create({.half_extents = vec3f::splat(.25f)}), {0, .25f, .5f});
    for (int frame = 0; frame < 3; ++frame) {
        bodies::get(world.bodies, terrain)->use_manifold_reduction = frame != 1;
        step_world(world);
        uint32_t constrained = 0;
        for (uint32_t j = 0; j < world.contact_constraints.contact_indices.length; ++j) {
            const auto &contact = world.contacts.contacts[world.contact_constraints.contact_indices[j]];
            const ManifoldRecord *manifolds = contacts::manifolds_of(world.contacts, contact);
            for (uint32_t m = 0; m < contact.manifold_count; ++m) constrained += contacts::is_constrained(world.contacts, manifolds[m]);
        }
        CHECK(ctx, constrained == (frame == 1 ? 2u : 1u));
    }
    release_world_scene(scene);
}

void test_user_shape_exact_contacts_reuse_overflow_manifolds(TestCtx &ctx) {
    Ref<Shape> cube = box::create({.half_extents = vec3f::splat(.5f)});
    Floor floor;
    make_floor(floor, cube);
    WorldScene scene = make_world_scene(ctx);
    init_cells();
    World &world = *scene.world;
    world.settings.gravity_enabled = false;
    world.settings.narrowphase.use_body_pair_contact_cache = false;
    const auto terrain = add_floor_body(scene, floor.shape);
    add_awake_body(scene, box::create({.half_extents = vec3f::make(2.95f, .25f, 2.95f)}), {0, .25f, 0});
    const ContactManifold *storage = nullptr;
    for (int frame = 0; frame < 3; ++frame) {
        bodies::get(world.bodies, terrain)->use_manifold_reduction = frame == 1;
        step_world(world);
        const auto &rows = world.contact_constraints.contact_indices;
        uint32_t constrained = 0;
        bool seen[36] = {};
        for (uint32_t j = 0; j < rows.length; ++j) {
            const auto &contact = world.contacts.contacts[rows[j]];
            const ManifoldRecord *manifolds = contacts::manifolds_of(world.contacts, contact);
            for (uint32_t m = 0; m < contact.manifold_count; ++m) {
                if (!contacts::is_constrained(world.contacts, manifolds[m])) continue;
                constrained++;
                uint32_t cell;
                SubShapeId remainder;
                if (pop_cell(cell, remainder, cells_of(floor.shape), manifolds[m].sub_shape_id_a) && cell < 36) seen[cell] = true;
            }
        }
        CHECK(ctx, constrained == (frame == 1 ? 1u : 36u));
        if (frame != 1) {
            for (bool found : seen) CHECK(ctx, found);
        }
        if (frame == 0) storage = world.narrowphase_scratch.overflow_manifolds.data;
        CHECK(ctx, storage != nullptr && world.narrowphase_scratch.overflow_manifolds.data == storage);
    }
    release_world_scene(scene);
}

void test_user_shape_material_overrides_follow_reported_manifold(TestCtx &ctx) {
    for (int reduce = 0; reduce < 2; ++reduce) {
        Ref<Shape> cube = box::create({.half_extents = vec3f::splat(.5f)});
        Floor floor;
        make_floor(floor, cube);
        WorldScene scene = make_world_scene(ctx);
        init_cells();
        World &world = *scene.world;
        world.settings.gravity_enabled = false;
        const auto ground = add_floor_body(scene, floor.shape);
        bodies::get(world.bodies, ground)->use_manifold_reduction = reduce;
        add_awake_body(scene, box::create({.half_extents = vec3f::splat(.25f)}), {0,.25f,.5f});
        EventLog &log = step_events(world);
        int32_t sensor_material = -1;
        log.user = &sensor_material;
        log.change_contact = [](EventLog &log, const ContactEvent &e, ContactSettings &settings) {
            auto &selected = *static_cast<int32_t *>(log.user);
            if (selected == -1) selected = e.material_id_a;
            settings.is_sensor = e.material_id_a == selected;
            settings.combined_friction = .875f;
        };
        for (int frame = 0; frame < 2; ++frame) {
            step_world(world);
            const auto &events = frame == 0 ? log.contacts_added : log.contacts_persisted;
            CHECK(ctx, events.length == (reduce ? 1u : 2u));
            const auto &rows = world.contact_constraints.contact_indices;
            CHECK(ctx, rows.length == (reduce ? 0u : 1u));
            if (!reduce && rows.length == 1) {
                const ManifoldRecord &c = contact_constraints::manifold_at(world.contact_constraints, world.contacts, 0);
                CHECK(ctx, shapes::get_shape_material(rigid_body::get_shape(world, ground), c.sub_shape_id_a) != sensor_material);
                CHECK(ctx, c.constraint.friction == .875f);
            }
        }
        release_world_scene(scene);
    }
}
