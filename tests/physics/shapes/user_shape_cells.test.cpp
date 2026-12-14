#include "physics/world_test_scene.h"
#include "physics/event_log.h"
#include "test.h"
#include "test_math.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/cast_utils.h"
#include "tumble/physics/body/mass_properties.h"
#include "tumble/physics/query.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/cylinder.h"
#include "tumble/physics/shapes/triangle_mesh.h"
#include "tumble/physics/shapes/convex.h"

// a grid of 1 m cells in user slot 2, whose leaves are the faces of the solid cells that no solid cell covers: its sub shape
// id names a cell and a face, as a voxel shape's does, and every call that takes one reads the cell back. a sphere of its
// own in user slot 1 stands for any other user type

namespace {

constexpr uint32_t FACE_COUNT = 6;

struct CellsShape : Shape {
    static constexpr ShapeType TYPE = ShapeType::USER_2;
    /** cells a side, in local space [0, size) on each axis */
    uint32_t size;
    /** size^3, x fastest then z then y */
    const uint8_t *solid;
    /** a material id per cell */
    const int32_t *materials;
};

const CellsShape &cells_of(const Shape *shape) { return shapes::as<CellsShape>(shape); }

uint32_t cell_count(const CellsShape &cells) { return cells.size * cells.size * cells.size; }

/** the leaf count: a face for every cell */
uint32_t leaf_count(const CellsShape &cells) { return cell_count(cells) * FACE_COUNT; }

void cell_at(uint32_t &x, uint32_t &y, uint32_t &z, const CellsShape &cells, uint32_t index) {
    x = index % cells.size;
    z = (index / cells.size) % cells.size;
    y = index / (cells.size * cells.size);
}

bool cell_solid(const void *context, int x, int y, int z) {
    const CellsShape &cells = *static_cast<const CellsShape *>(context);
    const int size = (int)cells.size;
    if (x < 0 || y < 0 || z < 0 || x >= size || y >= size || z >= size) return false;
    return cells.solid[(uint32_t)(y * size * size + z * size + x)] != 0;
}

/** the cell and the face (-x, +x, -y, +y, -z, +z) an id names; false for an id naming no solid cell */
bool pop_face(uint32_t &out_cell, uint32_t &out_face, const CellsShape &cells, SubShapeId sub_shape_id) {
    SubShapeIdBuilder::PopResult popped;
    sub_shape::pop_index(popped, sub_shape_id, leaf_count(cells));
    if (popped.value >= leaf_count(cells) || cells.solid[popped.value / FACE_COUNT] == 0) return false;
    out_cell = popped.value / FACE_COUNT;
    out_face = popped.value % FACE_COUNT;
    return true;
}

bool pop_cell(uint32_t &out_index, SubShapeId &out_remainder, const CellsShape &cells, SubShapeId sub_shape_id) {
    uint32_t face;
    SubShapeIdBuilder::PopResult popped;
    sub_shape::pop_index(popped, sub_shape_id, leaf_count(cells));
    out_remainder = popped.remainder;
    return pop_face(out_index, face, cells, sub_shape_id);
}

void cells_get_leaf(ShapeLeaf &leaf, const Shape *shape, uint32_t index) {
    const CellsShape &cells = cells_of(shape);
    uint32_t x, y, z;
    cell_at(x, y, z, cells, index / FACE_COUNT);
    CellFace face;
    convex::get_cell_face(face, (int)x, (int)y, (int)z, index % FACE_COUNT, cell_solid, &cells);
    leaf.kind = ShapeLeaf::Kind::QUAD;
    leaf.index = index;
    leaf.count = leaf_count(cells);
    for (uint32_t k = 0; k < 4; k++) leaf.corners[k] = face.corners[k];
    leaf.active_edges = face.active_edges;
}

void cells_for_each_leaf_index(const Shape *shape, const AABox &bounds, LeafIndexVisitor visit, void *context) {
    const CellsShape &cells = cells_of(shape);
    const int size = (int)cells.size;
    const auto cell_at_or_within = [size](float v) { return (int)scalar::max(0.0f, scalar::min((float)(size - 1), scalar::floor(v))); };
    const int min[3] = {cell_at_or_within(vec3f::x(bounds.min)), cell_at_or_within(vec3f::y(bounds.min)), cell_at_or_within(vec3f::z(bounds.min))};
    const int max[3] = {cell_at_or_within(vec3f::x(bounds.max)), cell_at_or_within(vec3f::y(bounds.max)), cell_at_or_within(vec3f::z(bounds.max))};
    for (int y = min[1]; y <= max[1]; y++) {
        for (int z = min[2]; z <= max[2]; z++) {
            for (int x = min[0]; x <= max[0]; x++) {
                if (!cell_solid(&cells, x, y, z)) continue;
                const uint32_t cell = (uint32_t)(y * size * size + z * size + x);
                for (uint32_t d = 0; d < FACE_COUNT; d++) {
                    if (!convex::cell_face_exposed(x, y, z, d, cell_solid, &cells)) continue;
                    if (!visit(context, cell * FACE_COUNT + d)) return;
                }
            }
        }
    }
}

void cells_compute_mass_properties(MassProperties &out, const Shape *shape) {
    mass_properties::set_mass_and_inertia_of_solid_box(out, aabox::size(shape->aabb), 1000.0f);
}

const float FACE_NORMALS[FACE_COUNT][3] = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};

void cells_get_surface_normal(SurfaceNormalResult &io, const Shape *shape, SubShapeId sub_shape_id) {
    uint32_t cell, face;
    if (!pop_face(cell, face, cells_of(shape), sub_shape_id)) return;
    io.normal = vec3f::make(FACE_NORMALS[face][0], FACE_NORMALS[face][1], FACE_NORMALS[face][2]);
}

void cells_get_supporting_face(SupportingFaceResult &io, Vec3f, const Shape *shape, SubShapeId sub_shape_id) {
    const CellsShape &cells = cells_of(shape);
    uint32_t cell, face_direction;
    if (!pop_face(cell, face_direction, cells, sub_shape_id)) return;
    uint32_t x, y, z;
    cell_at(x, y, z, cells, cell);
    CellFace faces[6];
    const uint32_t face_count = convex::exposed_cell_faces(faces, (int)x, (int)y, (int)z, cell_solid, &cells);
    for (uint32_t f = 0; f < face_count; f++) {
        if (faces[f].direction != face_direction) continue;
        for (uint32_t k = 0; k < 4; k++) io.face.vertices[k] = vec3f::load(faces[f].corners[k]);
        io.face.num_vertices = 4;
        face::transform_with_mat4_scale(io.face, io.transform, io.scale);
        return;
    }
}

int32_t cells_get_material(const Shape *shape, SubShapeId sub_shape_id) {
    uint32_t cell, face;
    return pop_face(cell, face, cells_of(shape), sub_shape_id) ? cells_of(shape).materials[cell] : -1;
}

float cells_get_inner_radius(const Shape *) { return 0.5f; }

/** the cell's box in the ray's frame, scale ignored: the entry, and the face it is on */
void cells_cast_ray(CastRayCollector &collector, const CastRaySettings &, const Rayf &ray, const Shape *shape,
                    const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    const CellsShape &cells = cells_of(shape);
    const Quatf inverse = quatf::conjugate(transform.quaternion);
    const Vec3f origin = vec3f::transform_quat(vec3f::subtract(ray.origin, transform.position), inverse);
    const Vec3f direction = vec3f::transform_quat(ray.direction, inverse);
    const Vec3f displacement = vec3f::scale(direction, ray.length);
    const Vec3f inverse_displacement = vec3f::make(cast_utils::safe_reciprocal(vec3f::x(displacement)), cast_utils::safe_reciprocal(vec3f::y(displacement)),
                                                   cast_utils::safe_reciprocal(vec3f::z(displacement)));
    bool hit_any = false;
    for (uint32_t i = 0; i < cell_count(cells); i++) {
        if (cells.solid[i] == 0) continue;
        uint32_t x, y, z;
        cell_at(x, y, z, cells, i);
        const Vec3f low = vec3f::make((float)x, (float)y, (float)z);
        const float fraction = cast_utils::ray_fraction_to_box3(origin, inverse_displacement, aabox::make(low, vec3f::add(low, vec3f::splat(1.0f))));
        if (fraction >= collector.early_out_fraction || fraction > 1.0f) continue;
        const Vec3f offset = vec3f::subtract(vec3f::scale_and_add(origin, displacement, fraction), vec3f::add(low, vec3f::splat(0.5f)));
        const float ax = scalar::abs(vec3f::x(offset)), ay = scalar::abs(vec3f::y(offset)), az = scalar::abs(vec3f::z(offset));
        const uint32_t axis = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
        const float along = axis == 0 ? vec3f::x(offset) : axis == 1 ? vec3f::y(offset) : vec3f::z(offset);
        SubShapeIdBuilder face_id;
        sub_shape::push_index(face_id, sub_shape_id, i * FACE_COUNT + 2 * axis + (along > 0.0f ? 1 : 0), leaf_count(cells));
        CastRayHit hit = cast_ray::create_hit();
        hit.status = CastRayStatus::COLLIDING;
        hit.fraction = fraction;
        hit.sub_shape_id = face_id.value;
        hit.body_id_b = collector.body_id_b;
        cast_ray::add_hit(collector, hit);
        hit_any = true;
    }
    if (!hit_any) cast_ray::add_miss(collector);
}

void cells_collide_point(CollidePointCollector &collector, const CollidePointSettings &, Vec3f point, const Shape *shape,
                         const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    const CellsShape &cells = cells_of(shape);
    const Vec3f local = vec3f::transform_quat(vec3f::subtract(point, transform.position), quatf::conjugate(transform.quaternion));
    const int v[3] = {(int)scalar::floor(vec3f::x(local)), (int)scalar::floor(vec3f::y(local)), (int)scalar::floor(vec3f::z(local))};
    if (!cell_solid(&cells, v[0], v[1], v[2])) return;
    SubShapeIdBuilder face_id;
    const uint32_t cell = (uint32_t)(v[1] * (int)cells.size * (int)cells.size + v[2] * (int)cells.size + v[0]);
    sub_shape::push_index(face_id, sub_shape_id, cell * FACE_COUNT + 3, leaf_count(cells));
    CollidePointHit hit = collide_point::create_hit();
    hit.sub_shape_id_b = face_id.value;
    hit.body_id_b = collector.body_id_b;
    collide_point::add_hit(collector, hit);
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

/** the two user types beside the built-ins: the cells, whose leaves the engine collides, and the ball */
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
    defs[1].for_each_leaf_index = cells_for_each_leaf_index;
    defs[1].get_leaf = cells_get_leaf;
    defs[1].cast_ray = cells_cast_ray;
    defs[1].collide_point = cells_collide_point;
    defs[1].skips_pair_cache = true;
    defs[1] = shapes::define_shape(defs[1]);
    dispatch::init(defs, 2);
}

Shape *create_cells(uint32_t size, const uint8_t *solid, const int32_t *materials) {
    CellsShape *shape = shapes::allocate<CellsShape>();
    shape->size = size;
    shape->solid = solid;
    shape->materials = materials;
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

void make_floor(Floor &floor) {
    for (uint32_t i = 0; i < 6 * 6 * 6; i++) {
        floor.solid[i] = i < 6 * 6 ? 1 : 0;
        floor.materials[i] = 100 + (int32_t)i;
    }
    floor.shape = create_cells(6, floor.solid, floor.materials);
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
    Floor floor;
    make_floor(floor);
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
}

void test_user_shape_cells_body_rests_on_cells_and_beside_a_user_sphere(TestCtx &ctx) {
    Floor floor;
    make_floor(floor);

    BallShape *ball = shapes::allocate<BallShape>();
    Ref<Shape> held_ball = ball;
    ball->inner = sphere::create({.radius = 0.5f});
    ball->aabb = ball->inner->aabb;
    ball->center_of_mass = ball->inner->center_of_mass;
    ball->volume = ball->inner->volume;
    ball->material_id = -1;

    WorldScene scene = make_world_scene(ctx);
    init_cells();
    // a plank of two boxes, dynamic: its mass from its children, its pair with the floor through the cells' leaves
    Ref<Shape> cube = box::create({.half_extents = vec3f::splat(0.5f)});
    const CompoundShapeSettings::Child plank_children[2] = {{vec3f::make(0.5f, 0.5f, 0.5f), quatf::identity(), cube},
                                                            {vec3f::make(1.5f, 0.5f, 0.5f), quatf::identity(), cube}};
    Ref<Shape> plank = compound::create({.children = plank_children, .num_children = 2});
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
}

void test_user_shape_cells_queries_name_the_cell_they_meet(TestCtx &ctx) {
    Floor floor;
    make_floor(floor);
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
    Ref<Shape> cube = box::create({.half_extents = vec3f::splat(0.5f)});
    const CompoundShapeSettings::Child plank_children[2] = {{vec3f::make(0.5f, 0.5f, 0.5f), quatf::identity(), cube},
                                                            {vec3f::make(1.5f, 0.5f, 0.5f), quatf::identity(), cube}};
    Ref<Shape> plank = compound::create({.children = plank_children, .num_children = 2});
    CastShapeCollector drop = cast_shape::create_collector(CollectorKind::CLOSEST);
    const Transform above = pose({-1.7f, 3.0f, 0.2f});
    query::cast_shape(*scene.world, drop, cast_shape::default_settings(), plank, above, vec3f::make(0.0f, -4.0f, 0.0f), filter);
    const CastShapeHit *landing = cast_shape::hit(drop);
    CHECK(ctx, landing != nullptr);
    if (landing != nullptr) {
        CHECK_NEAR(ctx, landing->fraction, 0.75f, 1e-3f);
        uint32_t index;
        SubShapeId remainder;
        SubShapeIdBuilder::PopResult child;
        sub_shape::pop_index(child, landing->sub_shape_id_a, 2);
        CHECK(ctx, child.value < 2 && pop_cell(index, remainder, cells_of(floor.shape), landing->sub_shape_id_b));
    }
    plank = nullptr;

    release_world_scene(scene);
    floor.shape = nullptr;
}

/** a body slid across the floor's cell seams without friction: the largest vertical speed it picks up, and how far it rises */
static void slide_over_seams(TestCtx &ctx, float &out_max_vertical_speed, float &out_rise, Shape *shape, float rest_height) {
    Floor floor;
    make_floor(floor);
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

/** a fast slide over the 6 x 6 floor, as cells or as the same top as a mesh of two triangles a cell */
static void fast_slide(TestCtx &ctx, bool as_cells, float &out_drift, float &out_speed_loss, float &out_max_vertical_speed) {
    Floor floor;
    make_floor(floor);
    float positions[7 * 7 * 3];
    for (uint32_t z = 0; z < 7; z++) {
        for (uint32_t x = 0; x < 7; x++) {
            positions[(z * 7 + x) * 3 + 0] = (float)x - 3.0f;
            positions[(z * 7 + x) * 3 + 1] = 0.0f;
            positions[(z * 7 + x) * 3 + 2] = (float)z - 3.0f;
        }
    }
    uint32_t indices[6 * 6 * 6];
    uint32_t count = 0;
    for (uint32_t z = 0; z < 6; z++) {
        for (uint32_t x = 0; x < 6; x++) {
            const uint32_t a = z * 7 + x, b = a + 1, c = a + 7, d = c + 1;
            indices[count++] = a;
            indices[count++] = c;
            indices[count++] = b;
            indices[count++] = d;
            indices[count++] = b;
            indices[count++] = c;
        }
    }
    Ref<Shape> mesh_floor = triangle_mesh::create({.positions = positions, .num_positions = 49, .indices = indices, .num_indices = count});

    WorldScene scene = make_world_scene(ctx);
    init_cells();
    if (as_cells) {
        add_floor_body(scene, floor.shape);
    } else {
        add_body(scene, mesh_floor, MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    }
    RigidBodySettings settings = body_settings(box::create({.half_extents = vec3f::make(0.4f, 0.3f, 0.2f)}), scene.moving, MotionType::DYNAMIC,
                                               {-2.5f, 0.3f, 0.1f});
    settings.allow_sleeping = false;
    settings.friction = 0.3f;
    const BodyId body = rigid_body::create(*scene.world, settings);
    const float start_speed = 8.0f;
    rigid_body::set_linear_velocity(*scene.world, body, vec3f::make(start_speed, 0.0f, 0.4f));
    out_max_vertical_speed = 0.0f;
    uint32_t steps = 0;
    while (steps < 120 && vec3f::x(rigid_body::get_position(*scene.world, body)) < 2.4f) {
        step_world(*scene.world);
        steps++;
        if (steps > 5) out_max_vertical_speed = scalar::max(out_max_vertical_speed, scalar::abs(vec3f::y(rigid_body::get_linear_velocity(*scene.world, body))));
    }
    const Vec3f velocity = rigid_body::get_linear_velocity(*scene.world, body);
    out_drift = vec3f::z(rigid_body::get_position(*scene.world, body)) - 0.1f - 0.4f * (float)steps / 60.0f;
    out_speed_loss = start_speed - vec3f::x(velocity);
    release_world_scene(scene);
    floor.shape = nullptr;
    mesh_floor = nullptr;
}

void test_user_shape_cells_fast_slide_matches_the_same_floor_as_a_mesh(TestCtx &ctx) {
    float cells_drift, cells_loss, cells_vy;
    float mesh_drift, mesh_loss, mesh_vy;
    fast_slide(ctx, true, cells_drift, cells_loss, cells_vy);
    fast_slide(ctx, false, mesh_drift, mesh_loss, mesh_vy);
    CHECK(ctx, cells_vy < 0.05f);
    CHECK(ctx, mesh_vy < 0.05f);
    CHECK_NEAR(ctx, cells_drift, mesh_drift, 0.02f);
    CHECK_NEAR(ctx, cells_loss, mesh_loss, 0.05f);
}

void test_user_shape_unreduced_cell_triangles_survive_recycling_and_edit(TestCtx &ctx) {
    Floor floor;
    make_floor(floor);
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
        CHECK(ctx, world.contact_constraints.rows.length == 1);
        CHECK(ctx, log.contacts_added.length == (frame == 0 ? 1u : 0u));
        CHECK(ctx, log.contacts_persisted.length == (frame == 0 ? 0u : 1u));
        CHECK(ctx, log.contacts_removed.length == 0);
    }
    floor.solid[3 + 6 * 3] = 0;
    rigid_body::set_shape(world, terrain, floor.shape, false);
    step_world(world);
    CHECK(ctx, world.contact_constraints.rows.length == 0);
    CHECK(ctx, step_events(world).contacts_removed.length == 1);
    release_world_scene(scene);
}

void test_user_shape_live_reduction_toggle_regroups_stationary_cells(TestCtx &ctx) {
    Floor floor;
    make_floor(floor);
    WorldScene scene = make_world_scene(ctx);
    init_cells();
    World &world = *scene.world;
    world.settings.gravity_enabled = false;
    const auto terrain = add_floor_body(scene, floor.shape);
    add_awake_body(scene, box::create({.half_extents = vec3f::splat(.25f)}), {0, .25f, .5f});
    for (int frame = 0; frame < 3; ++frame) {
        bodies::get(world.bodies, terrain)->use_manifold_reduction = frame != 1;
        step_world(world);
        CHECK(ctx, world.contact_constraints.rows.length == (frame == 1 ? 2u : 1u));
    }
    release_world_scene(scene);
}

void test_user_shape_exact_contacts_reuse_pair_scratch(TestCtx &ctx) {
    Floor floor;
    make_floor(floor);
    WorldScene scene = make_world_scene(ctx);
    init_cells();
    World &world = *scene.world;
    world.settings.gravity_enabled = false;
    world.settings.narrowphase.contact_recycle_distance = 0.0f;
    const auto terrain = add_floor_body(scene, floor.shape);
    add_awake_body(scene, box::create({.half_extents = vec3f::make(2.95f, .25f, 2.95f)}), {0, .25f, 0});
    const PairPoint *storage = nullptr;
    for (int frame = 0; frame < 3; ++frame) {
        bodies::get(world.bodies, terrain)->use_manifold_reduction = frame == 1;
        step_world(world);
        const auto &rows = world.contact_constraints.rows;
        bool seen[36] = {};
        for (uint32_t j = 0; j < rows.length; ++j) {
            const Manifold &manifold = contact_constraints::manifold_of(world.contact_constraints, world.contacts, j);
            uint32_t cell;
            SubShapeId remainder;
            if (pop_cell(cell, remainder, cells_of(floor.shape), manifold.sub_shape_id_a) && cell < 36) seen[cell] = true;
        }
        CHECK(ctx, rows.length == (frame == 1 ? 1u : 36u));
        if (frame != 1) {
            for (bool found : seen) CHECK(ctx, found);
        }
        if (frame == 1) storage = world.workers[0].narrowphase.pair.points.data;
        CHECK(ctx, frame < 1 || (storage != nullptr && world.workers[0].narrowphase.pair.points.data == storage));
    }
    release_world_scene(scene);
}

void test_user_shape_material_overrides_follow_reported_manifold(TestCtx &ctx) {
    for (int reduce = 0; reduce < 2; ++reduce) {
        Floor floor;
        make_floor(floor);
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
            const auto &rows = world.contact_constraints.rows;
            CHECK(ctx, rows.length == (reduce ? 0u : 1u));
            if (!reduce && rows.length == 1) {
                const Manifold &c = contact_constraints::manifold_of(world.contact_constraints, world.contacts, 0);
                CHECK(ctx, shapes::get_shape_material(rigid_body::get_shape(world, ground), c.sub_shape_id_a) != sensor_material);
                CHECK(ctx, rows[0].friction == .875f);
            }
        }
        release_world_scene(scene);
    }
}

void test_user_shape_cells_swept_quad_halves_and_diagonal(TestCtx &ctx) {
    for (int half = -1; half <= 1; half++) {
        Floor floor;
        make_floor(floor);
        WorldScene scene = make_world_scene(ctx);
        init_cells();
        World &world = *scene.world;
        add_floor_body(scene, floor.shape);
        auto settings = body_settings(sphere::create({.radius = 0.1f}), scene.moving, MotionType::DYNAMIC,
                                      {1.5f + 0.25f * (float)half, 1, -1.5f});
        settings.motion_quality = MotionQuality::LINEAR_ANGULAR_CAST;
        settings.gravity_factor = settings.linear_damping = 0;
        const BodyId id = rigid_body::create(world, settings);
        rigid_body::set_linear_velocity(world, id, vec3f::make(0, -120, 0));
        step_world(world);
        CHECK(ctx, world.ccd.results.length == 1 && world.ccd.results[0].fallback == 0 && world.ccd.results[0].failed == 0);
        const auto &added = step_events(world).contacts_added;
        CHECK(ctx, added.length == 1);
        if (added.length) {
            CHECK(ctx, added[0].material_id_a == 110);
            CHECK(ctx, vec3f::y(added[0].normal) > 0.999f);
            CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(world, id)), 0.1f, toi::TOLERANCE);
            CHECK(ctx, vec3f::length(rigid_body::get_linear_velocity(world, id)) < 0.001f);
        }
        release_world_scene(scene);
        floor.shape = nullptr;
    }
}

void test_user_shape_cells_swept_missing_pair_handler(TestCtx &ctx) {
    Floor floor;
    make_floor(floor);
    WorldScene scene = make_world_scene(ctx);
    init_cells();
    shapes::set_cast_shape_fn(ShapeType::SPHERE, ShapeType::USER_2, nullptr);
    World &world = *scene.world;
    add_floor_body(scene, floor.shape);
    auto settings = body_settings(sphere::create({.radius = 0.1f}), scene.moving, MotionType::DYNAMIC, {0, 1, 0});
    settings.motion_quality = MotionQuality::LINEAR_ANGULAR_CAST;
    const BodyId id = rigid_body::create(world, settings);
    rigid_body::set_linear_velocity(world, id, vec3f::make(0, -120, 0));
    step_world(world);
    CHECK(ctx, world.ccd.results.length == 1 && world.ccd.results[0].fallback == 1 && world.ccd.results[0].missing_handler == 1);
    CHECK(ctx, step_events(world).contacts_added.length == 0);
    release_world_scene(scene);
    floor.shape = nullptr;
}
