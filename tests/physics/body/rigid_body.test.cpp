#include "physics/body/axis_angle_step.h"
#include "tumble/util/error.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/dof.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/rigid_body_step.h"
#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/dispatch.h"
#include "tumble/physics/shapes/empty.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/physics/world.h"
#include "tumble/util/alloc.h"
#include "test.h"
#include "test_math.h"


struct Fixture {
    World *world;
    uint32_t moving;
};

static Fixture make_fixture() {
    dispatch::init();
    Fixture f;
    WorldSettings settings = world_settings::create();
    f.moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, f.moving, f.moving);
    f.world = world::create(settings);
    return f;
}

static void release_fixture(Fixture &f) { world::destroy(f.world); }

static RigidBody &record_of(const Fixture &f, BodyId body_id) { return *bodies::get(f.world->bodies, body_id); }

static BodySim &sim_of(const Fixture &f, BodyId body_id) { return bodies::sim(f.world->bodies, record_of(f, body_id)); }

/** within eps of (x, y, z) by distance */
static bool near_point(Vec3f a, float x, float y, float z, float eps = 1e-5f) { return vec3f::distance(a, vec3f::make(x, y, z)) <= eps; }

static bool near_point(const Float3 &a, float x, float y, float z, float eps = 1e-5f) { return near_point(vec3f::load(a), x, y, z, eps); }

static bool active_list_consistent(const Bodies &bodies) {
    for (uint32_t i = 0; i < bodies::awake_count(bodies); i++) {
        const RigidBody &body = bodies::awake_body(bodies, i);
        if (bodies::active_index(body) != i || bodies.awake_indices[body.index] != i) return false;
    }
    for (uint32_t i = 0; i < bodies.pool.length; i++) {
        if (bodies.sequences[i] != bodies::SLOT_FREE && bodies.awake_indices[i] != bodies::active_index(*bodies.pool[i])) return false;
    }
    return true;
}

void test_rigid_body_create_box_mass(TestCtx &ctx) {
    Fixture f = make_fixture();
    // a 1 x 2 x 4 box at 500 kg/m^3: m = 4000, I = m/12 (b^2 + c^2) about each axis
    Ref<Shape> shape = box::create({.half_extents = vec3f::make(0.5f, 1.0f, 2.0f), .density = 500.0f});
    BodyId body = rigid_body::create(*f.world,
                                         {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC, .user_data = 0x100000007ull});
    CHECK(ctx, body != body_id::INVALID_BODY_ID);
    const float mass = 4000.0f;
    CHECK_NEAR(ctx, rigid_body::get_mass(*f.world, body), mass, 1e-2f);
    CHECK_NEAR(ctx, rigid_body::get_inverse_mass(*f.world, body), 1.0f / mass, 1e-9f);
    const float ixx = mass / 12.0f * (4.0f + 16.0f);
    const float iyy = mass / 12.0f * (1.0f + 16.0f);
    const float izz = mass / 12.0f * (1.0f + 4.0f);
    // unrotated, the world inverse inertia is the inverse of the diagonal
    const Float4x4 inverse_inertia = elements(rigid_body::get_inverse_inertia(*f.world, body));
    const float *m = inverse_inertia.m;
    CHECK_NEAR(ctx, m[0] * ixx, 1.0f, 1e-4f);
    CHECK_NEAR(ctx, m[5] * iyy, 1.0f, 1e-4f);
    CHECK_NEAR(ctx, m[10] * izz, 1.0f, 1e-4f);
    CHECK(ctx, scalar::abs(m[1]) < 1e-9f && scalar::abs(m[2]) < 1e-9f && scalar::abs(m[6]) < 1e-9f);

    // the settings' defaults
    // all 64 bits of the user data come through
    CHECK(ctx, rigid_body::get_user_data(*f.world, body) == 0x100000007ull && rigid_body::get_shape(*f.world, body) == shape &&
                   rigid_body::get_object_layer(*f.world, body) == f.moving);
    CHECK(ctx, rigid_body::get_friction(*f.world, body) == 0.2f && rigid_body::get_restitution(*f.world, body) == 0.0f);
    CHECK(ctx, rigid_body::get_friction_combine_mode(*f.world, body) == MaterialCombineMode::GEOMETRIC_MEAN &&
                   rigid_body::get_restitution_combine_mode(*f.world, body) == MaterialCombineMode::MAX);
    CHECK(ctx, rigid_body::get_collision_groups(*f.world, body) == 0xffffffffu && rigid_body::get_collision_mask(*f.world, body) == 0xffffffffu);
    CHECK(ctx, sim_of(f, body).motion.linear_damping == 0.05f && sim_of(f, body).motion.angular_damping == 0.05f);
    CHECK(ctx, sim_of(f, body).motion.max_linear_velocity == 500.0f);
    CHECK_NEAR(ctx, sim_of(f, body).motion.max_angular_velocity, 0.25f * scalar::PI * 60.0f, 1e-5f);
    CHECK(ctx, sim_of(f, body).motion.allowed_degrees_of_freedom == dof::DOF_ALL && sim_of(f, body).motion.allow_sleeping);
    CHECK(ctx, rigid_body::uses_manifold_reduction(*f.world, body) && !rigid_body::is_sensor(*f.world, body) && !rigid_body::is_sleeping(*f.world, body));
    // in the world: in its layer's broadphase tree and the move set, for the next find_pairs to pair
    CHECK(ctx, record_of(f, body).broadphase_node != -1 && record_of(f, body).broadphase_layer == 0 && record_of(f, body).in_move_set);
    CHECK(ctx, record_of(f, body).island.island != islands::NONE && sim_of(f, body).ccd_body_index == -1 && record_of(f, body).head_pair_key == -1 && record_of(f, body).constraint_ids.length == 0);
    // zero velocities and accumulators; the box is centred, so the centre of mass is the position
    CHECK(ctx, vec3f::length(rigid_body::get_linear_velocity(*f.world, body)) == 0.0f && vec3f::length(vec3f::load(sim_of(f, body).motion.force)) == 0.0f);
    CHECK(ctx, near_point(rigid_body::get_center_of_mass_position(*f.world, body), 0.0f, 0.0f, 0.0f));
    // dynamic and awake: on the active list
    CHECK(ctx, bodies::active_index(record_of(f, body)) == 0 && bodies::awake_count(f.world->bodies) == 1);

    // a static body gets no inverse mass or inertia and stays off the active list
    BodyId ground = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::STATIC});
    CHECK(ctx, rigid_body::get_inverse_mass(*f.world, ground) == 0.0f);
    CHECK(ctx, vec3f::length(rigid_body::get_inverse_inertia_diagonal(*f.world, ground)) == 0.0f);
    CHECK(ctx, same_bits(rigid_body::get_inverse_inertia(*f.world, ground), mat4f::zero()));
    CHECK(ctx, bodies::active_index(record_of(f, ground)) == sleep::INACTIVE_BODY_INDEX && bodies::awake_count(f.world->bodies) == 1);

    release_fixture(f);
    shape = nullptr;
}

void test_rigid_body_mass_overrides(TestCtx &ctx) {
    Fixture f = make_fixture();
    Ref<Shape> shape = sphere::create({.radius = 1.0f, .density = 1000.0f});

    // computed: (4/3) pi r^3 density
    BodyId computed = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC});
    CHECK_NEAR(ctx, 1.0f / rigid_body::get_inverse_mass(*f.world, computed), 4.0f / 3.0f * scalar::PI * 1000.0f, 0.5f);
    CHECK(ctx, record_of(f, computed).mass_properties_override == RigidBody::MassPropertiesOverride::CALCULATE_MASS_AND_INERTIA);

    // full override: mass and inertia as given
    MassProperties provided = mass_properties::create();
    provided.mass = 500.0f;
    provided.inertia = mat4f::from_scaling(vec3f::splat(100.0f));
    BodyId overridden = rigid_body::create(
        *f.world,
        {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC, .mass = 3.0f, .mass_properties_override = &provided});
    CHECK(ctx, record_of(f, overridden).mass_properties_override == RigidBody::MassPropertiesOverride::MASS_AND_INERTIA_PROVIDED);
    CHECK_NEAR(ctx, rigid_body::get_inverse_mass(*f.world, overridden), 1.0f / 500.0f, 1e-8f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_inverse_inertia_diagonal(*f.world, overridden)), 1.0f / 100.0f, 1e-7f);

    // mass only: the sphere's inertia 2/5 m r^2, scaled to the mass
    BodyId mass_only =
        rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC, .mass = 10.0f});
    CHECK(ctx, record_of(f, mass_only).mass_properties_override == RigidBody::MassPropertiesOverride::CALCULATE_INERTIA);
    CHECK_NEAR(ctx, rigid_body::get_inverse_mass(*f.world, mass_only), 0.1f, 1e-7f);
    CHECK_NEAR(ctx, elements(rigid_body::get_mass_properties(*f.world, mass_only).inertia).m[0], 0.4f * 10.0f, 1e-4f);

    release_fixture(f);
    shape = nullptr;
}

void test_rigid_body_null_shape_is_empty(TestCtx &ctx) {
    Fixture f = make_fixture();
    BodyId body = rigid_body::create(*f.world, {.object_layer = f.moving, .motion_type = MotionType::STATIC, .position = vec3f::make(1.0f, 2.0f, 3.0f)});
    CHECK(ctx, rigid_body::get_shape(*f.world, body) != nullptr && rigid_body::get_shape(*f.world, body)->type == ShapeType::EMPTY);
    CHECK(ctx, near_point(rigid_body::get_center_of_mass_position(*f.world, body), 1.0f, 2.0f, 3.0f));
    // the pool's one shared empty shape, which a second shapeless body and a removed body hold too; the pool frees it
    CHECK(ctx, rigid_body::get_shape(*f.world, body) == f.world->bodies.pooled_body_shape);
    BodyId other = rigid_body::create(*f.world, {.object_layer = f.moving, .motion_type = MotionType::STATIC});
    CHECK(ctx, rigid_body::get_shape(*f.world, other) == rigid_body::get_shape(*f.world, body));
    release_fixture(f);
}

void test_rigid_body_aabb(TestCtx &ctx) {
    Fixture f = make_fixture();
    Ref<Shape> shape = box::create({.half_extents = vec3f::make(1.0f, 0.5f, 0.25f)});

    // 30 degrees about z: the extents in x and y mix by |cos| and |sin|, z keeps its own
    const float angle = scalar::PI / 6.0f;
    const Quatf turned = axis_angle(vec3f::axis_z(), angle);
    BodyId body = rigid_body::create(*f.world, {.shape = shape,
                                                    .object_layer = f.moving,
                                                    .motion_type = MotionType::DYNAMIC,
                                                    .position = vec3f::make(1.0f, 2.0f, 3.0f),
                                                    .quaternion = turned});
    const float c = scalar::cos(angle);
    const float s = scalar::sin(angle);
    const float ex = c * 1.0f + s * 0.5f;
    const float ey = s * 1.0f + c * 0.5f;
    CHECK(ctx, near_point(rigid_body::get_aabb(*f.world, body).min, 1.0f - ex, 2.0f - ey, 3.0f - 0.25f));
    CHECK(ctx, near_point(rigid_body::get_aabb(*f.world, body).max, 1.0f + ex, 2.0f + ey, 3.0f + 0.25f));

    // any rotation: the box of the box through the rotation and translation matrix
    const Quatf tumbled = axis_angle(vec3f::make(0.3f, -0.8f, 0.5f), 1.3f);
    rigid_body::set_transform(*f.world, body, vec3f::make(-4.0f, 0.5f, 9.0f), tumbled, false);
    const Mat4f transform = mat4f::from_rotation_translation(tumbled, vec3f::make(-4.0f, 0.5f, 9.0f));
    const AABox expected = aabox::transform_mat4(shape->aabb, transform);
    CHECK(ctx, vec3f::distance(rigid_body::get_aabb(*f.world, body).min, expected.min) < 1e-5f && vec3f::distance(rigid_body::get_aabb(*f.world, body).max, expected.max) < 1e-5f);

    // set_position moves the aabb with the body
    rigid_body::set_position(*f.world, body, vec3f::make(0.0f, 0.0f, 0.0f), false);
    CHECK(ctx, vec3f::distance(rigid_body::get_aabb(*f.world, body).min, vec3f::add(expected.min, vec3f::make(4.0f, -0.5f, -9.0f))) < 1e-5f);

    release_fixture(f);
    shape = nullptr;
}

void test_rigid_body_remove_and_ids(TestCtx &ctx) {
    Fixture f = make_fixture();
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});
    const RigidBodySettings settings = {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC};
    BodyId a = rigid_body::create(*f.world, settings);
    BodyId b = rigid_body::create(*f.world, settings);
    RigidBody *const first_record = &record_of(f, a);
    CHECK(ctx, record_of(f, a).index == 0 && record_of(f, b).index == 1 && body_id::index(b) == 1 && body_id::sequence(b) == record_of(f, b).sequence);
    CHECK(ctx, rigid_body::is_valid(*f.world, a) && rigid_body::is_valid(*f.world, b));

    // remove frees the slot and takes the body off the active list
    const BodyId old_id = a;
    CHECK(ctx, rigid_body::remove(*f.world, a));
    CHECK(ctx, !rigid_body::is_valid(*f.world, old_id));
    CHECK(ctx, bodies::awake_count(f.world->bodies) == 1 && bodies::active_index(record_of(f, b)) == 0 && active_list_consistent(f.world->bodies));
    CHECK(ctx, !rigid_body::remove(*f.world, a));

    // the next body takes the same slot and record, under a fresh id the old one does not match
    BodyId c = rigid_body::create(*f.world, settings);
    CHECK(ctx, &record_of(f, c) == first_record && record_of(f, c).index == 0);
    CHECK(ctx, c != old_id);
    CHECK(ctx, rigid_body::is_valid(*f.world, c) && !rigid_body::is_valid(*f.world, old_id));
    CHECK(ctx, bodies::awake_count(f.world->bodies) == 2 && active_list_consistent(f.world->bodies));

    // a reused slot carries nothing of the old body's motion state: a static made where a dynamic was has no inverse mass
    CHECK(ctx, rigid_body::get_inverse_mass(*f.world, c) > 0.0f);
    CHECK(ctx, rigid_body::remove(*f.world, c));
    BodyId ground = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::STATIC});
    CHECK(ctx, &record_of(f, ground) == first_record && record_of(f, ground).index == 0);
    CHECK(ctx, rigid_body::get_inverse_mass(*f.world, ground) == 0.0f);
    CHECK(ctx, vec3f::length(rigid_body::get_inverse_inertia_diagonal(*f.world, ground)) == 0.0f);
    CHECK(ctx, same_bits(sim_of(f, ground).motion.world_inverse_inertia, mat4f::zero()));
    CHECK(ctx, rigid_body::remove(*f.world, ground));
    BodyId d = rigid_body::create(*f.world, settings);
    CHECK(ctx, &record_of(f, d) == first_record && rigid_body::get_inverse_mass(*f.world, d) > 0.0f);

    release_fixture(f);
    shape = nullptr;
}

void test_rigid_body_remove_drops_shape(TestCtx &ctx) {
    const size_t blocks_before = util::allocated_blocks();
    Fixture f = make_fixture();
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});

    BodyId a = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC});
    BodyId b = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC});
    const RigidBody *const record_a = &record_of(f, a);
    const RigidBody *const record_b = &record_of(f, b);

    // removed bodies let go of the shape they were given and hold one shared empty shape
    CHECK(ctx, f.world->bodies.pooled_body_shape == nullptr);
    CHECK(ctx, rigid_body::remove(*f.world, a));
    CHECK(ctx, record_a->shape != shape && record_a->shape != nullptr && record_a->shape->type == ShapeType::EMPTY);
    CHECK(ctx, rigid_body::remove(*f.world, b));
    CHECK(ctx, record_b->shape == record_a->shape && record_b->shape == f.world->bodies.pooled_body_shape);

    // a reused slot takes its new shape
    BodyId c = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC});
    BodyId d = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC});
    CHECK(ctx, (&record_of(f, c) == record_a || &record_of(f, d) == record_a) && rigid_body::get_shape(*f.world, c) == shape &&
                   rigid_body::get_shape(*f.world, d) == shape);

    // the shared empty shape goes with the world: nothing is left once the box goes too
    release_fixture(f);
    shape = nullptr;
    CHECK(ctx, util::allocated_blocks() == blocks_before);
    CHECK(ctx, util::error() == Error::NONE);
}

void test_rigid_body_forces_and_impulses(TestCtx &ctx) {
    Fixture f = make_fixture();
    Ref<Shape> shape = sphere::create({.radius = 1.0f});
    BodyId body = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC});
    MotionProperties &mp = sim_of(f, body).motion;
    BodyState &state = bodies::state(f.world->bodies, record_of(f, body));

    // forces accumulate
    rigid_body::add_force(*f.world, body, vec3f::make(5.0f, 0.0f, 0.0f), true);
    rigid_body::add_force(*f.world, body, vec3f::make(3.0f, -1.0f, 0.0f), true);
    CHECK(ctx, near_point(mp.force, 8.0f, -1.0f, 0.0f));
    rigid_body::add_torque(*f.world, body, vec3f::make(0.0f, 2.0f, 0.0f), true);
    CHECK(ctx, near_point(mp.torque, 0.0f, 2.0f, 0.0f));
    bodies::clear_forces(sim_of(f, body));
    CHECK(ctx, vec3f::length(vec3f::load(mp.force)) == 0.0f && vec3f::length(vec3f::load(mp.torque)) == 0.0f);

    // a force off the centre of mass adds r x f
    rigid_body::add_force_at_position(*f.world, body, vec3f::make(1.0f, 0.0f, 0.0f), vec3f::make(0.0f, -2.0f, 0.0f), true);
    CHECK(ctx, near_point(mp.force, 1.0f, 0.0f, 0.0f) && near_point(mp.torque, 0.0f, 0.0f, 2.0f));

    // an impulse changes velocity by impulse x inverse mass
    rigid_body::add_impulse(*f.world, body, vec3f::make(100.0f, 0.0f, -50.0f));
    CHECK(ctx, near_point(state.linear_velocity, 100.0f * mp.inv_mass, 0.0f, -50.0f * mp.inv_mass, 1e-7f));

    // an angular impulse goes through the inverse inertia: 1 / (2/5 m r^2) for a sphere
    state.angular_velocity = vec3f::zero();
    rigid_body::add_angular_impulse(*f.world, body, vec3f::make(0.0f, 1.0f, 0.0f));
    CHECK_NEAR(ctx, vec3f::y(state.angular_velocity), mp.inv_mass / 0.4f, 1e-7f);

    // an impulse off the centre of mass spins as well as pushes
    state.linear_velocity = vec3f::zero();
    state.angular_velocity = vec3f::zero();
    rigid_body::add_impulse_at_position(*f.world, body, vec3f::make(1.0f, 0.0f, 0.0f), vec3f::make(0.0f, 1.0f, 0.0f));
    CHECK(ctx, vec3f::x(state.linear_velocity) > 0.0f && vec3f::z(state.angular_velocity) < 0.0f);

    // velocity clamps to the maximum
    mp.max_linear_velocity = 10.0f;
    rigid_body::add_impulse(*f.world, body, vec3f::make(1.0e7f, 0.0f, 0.0f));
    CHECK(ctx, vec3f::length(state.linear_velocity) <= 10.0f + 1e-4f);

    // static and kinematic bodies take no forces; static takes no impulses or velocities
    BodyId ground = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::STATIC});
    BodyId mover = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::KINEMATIC});
    rigid_body::add_force(*f.world, ground, vec3f::make(10.0f, 0.0f, 0.0f), true);
    rigid_body::add_force(*f.world, mover, vec3f::make(10.0f, 0.0f, 0.0f), true);
    rigid_body::add_impulse(*f.world, ground, vec3f::make(10.0f, 0.0f, 0.0f));
    rigid_body::add_angular_impulse(*f.world, ground, vec3f::make(10.0f, 0.0f, 0.0f));
    rigid_body::set_linear_velocity(*f.world, ground, vec3f::make(10.0f, 0.0f, 0.0f));
    CHECK(ctx, vec3f::length(vec3f::load(sim_of(f, ground).motion.force)) == 0.0f &&
                   vec3f::length(vec3f::load(sim_of(f, mover).motion.force)) == 0.0f);
    CHECK(ctx, vec3f::length(rigid_body::get_linear_velocity(*f.world, ground)) == 0.0f);
    CHECK(ctx, vec3f::length(rigid_body::get_angular_velocity(*f.world, ground)) == 0.0f);
    // a kinematic body takes velocities
    rigid_body::set_linear_velocity(*f.world, mover, vec3f::make(0.0f, 3.0f, 0.0f));
    rigid_body::add_angular_velocity(*f.world, mover, vec3f::make(0.0f, 0.0f, 1.0f));
    CHECK(ctx, near_point(rigid_body::get_linear_velocity(*f.world, mover), 0.0f, 3.0f, 0.0f));
    CHECK(ctx, near_point(rigid_body::get_angular_velocity(*f.world, mover), 0.0f, 0.0f, 1.0f));

    release_fixture(f);
    shape = nullptr;
}

void test_rigid_body_velocity_at_point(TestCtx &ctx) {
    Fixture f = make_fixture();
    Ref<Shape> shape = sphere::create({.radius = 1.0f});
    BodyId body = rigid_body::create(*f.world,
                                         {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC, .position = vec3f::make(5.0f, 0.0f, 0.0f)});
    rigid_body::set_linear_velocity(*f.world, body, vec3f::make(5.0f, 0.0f, 0.0f));
    rigid_body::set_angular_velocity(*f.world, body, vec3f::make(0.0f, 0.0f, 2.0f));

    // v = v_linear + w x r: (5, 0, 0) + (0, 0, 2) x (0, 1, 0) = (3, 0, 0)
    Vec3f velocity = rigid_body::get_velocity_at_point_com(*f.world, body, vec3f::make(0.0f, 1.0f, 0.0f));
    CHECK(ctx, near_point(velocity, 3.0f, 0.0f, 0.0f));
    // at the centre of mass only the linear part
    velocity = rigid_body::get_velocity_at_point_com(*f.world, body, vec3f::make(0.0f, 0.0f, 0.0f));
    CHECK(ctx, near_point(velocity, 5.0f, 0.0f, 0.0f));
    // the world point (6, 0, 0) is r = (1, 0, 0) from the centre of mass at (5, 0, 0): + (0, 2, 0)
    velocity = rigid_body::get_velocity_at_point(*f.world, body, vec3f::make(6.0f, 0.0f, 0.0f));
    CHECK(ctx, near_point(velocity, 5.0f, 2.0f, 0.0f));

    // a static body has none anywhere
    BodyId ground = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::STATIC});
    velocity = rigid_body::get_velocity_at_point(*f.world, ground, vec3f::make(15.0f, 10.0f, 2.0f));
    CHECK(ctx, vec3f::length(velocity) == 0.0f);

    release_fixture(f);
    shape = nullptr;
}

void test_rigid_body_sleep_and_active_list(TestCtx &ctx) {
    Fixture f = make_fixture();
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});
    const RigidBodySettings settings = {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::DYNAMIC};
    BodyId body_ids[4];
    for (int i = 0; i < 4; i++) body_ids[i] = rigid_body::create(*f.world, settings);
    CHECK(ctx, bodies::awake_count(f.world->bodies) == 4 && active_list_consistent(f.world->bodies));

    // sleeping a body in the middle swaps the last one into its place
    rigid_body::set_linear_velocity(*f.world, body_ids[1], vec3f::make(1.0f, 0.0f, 0.0f));
    rigid_body::sleep(*f.world, body_ids[1]);
    CHECK(ctx, rigid_body::is_sleeping(*f.world, body_ids[1]) && bodies::active_index(record_of(f, body_ids[1])) == sleep::INACTIVE_BODY_INDEX && f.world->islands.list[record_of(f, body_ids[1]).island.island].set_index == record_of(f, body_ids[1]).set_index);
    CHECK(ctx, vec3f::length(rigid_body::get_linear_velocity(*f.world, body_ids[1])) == 0.0f);
    CHECK(ctx, bodies::awake_count(f.world->bodies) == 3);
    CHECK(ctx, bodies::active_index(record_of(f, body_ids[3])) == 1 && bodies::awake_body(f.world->bodies, 1).index == record_of(f, body_ids[3]).index);
    CHECK(ctx, active_list_consistent(f.world->bodies));
    // sleeping again changes nothing
    rigid_body::sleep(*f.world, body_ids[1]);
    CHECK(ctx, bodies::awake_count(f.world->bodies) == 3);

    // sleeping the last needs no swap
    rigid_body::sleep(*f.world, body_ids[2]);
    CHECK(ctx, bodies::awake_count(f.world->bodies) == 2 && active_list_consistent(f.world->bodies));
    CHECK(ctx, bodies::active_index(record_of(f, body_ids[0])) == 0 && bodies::active_index(record_of(f, body_ids[3])) == 1);

    // waking appends at the end
    rigid_body::wake(*f.world, body_ids[1]);
    CHECK(ctx, !rigid_body::is_sleeping(*f.world, body_ids[1]) && bodies::active_index(record_of(f, body_ids[1])) == 2 && bodies::awake_count(f.world->bodies) == 3);
    CHECK(ctx, active_list_consistent(f.world->bodies));

    // set_position wakes a sleeping body only when asked
    rigid_body::set_position(*f.world, body_ids[2], vec3f::make(0.0f, 3.0f, 0.0f), false);
    CHECK(ctx, rigid_body::is_sleeping(*f.world, body_ids[2]) && near_point(rigid_body::get_center_of_mass_position(*f.world, body_ids[2]), 0.0f, 3.0f, 0.0f));
    rigid_body::set_position(*f.world, body_ids[2], vec3f::make(0.0f, 4.0f, 0.0f), true);
    CHECK(ctx, !rigid_body::is_sleeping(*f.world, body_ids[2]) && bodies::active_index(record_of(f, body_ids[2])) == 3 && active_list_consistent(f.world->bodies));
    // a wake resets the sleep timer and recentres the test spheres
    CHECK(ctx, sim_of(f, body_ids[2]).motion.sleep_test_timer == 0.0f);
    CHECK(ctx, near_point(sim_of(f, body_ids[2]).motion.sleep_test_spheres[0].center, 0.0f, 4.0f, 0.0f));

    // static bodies neither sleep nor join the list
    BodyId ground = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::STATIC});
    rigid_body::sleep(*f.world, ground);
    CHECK(ctx, !rigid_body::is_sleeping(*f.world, ground));
    rigid_body::wake(*f.world, ground);
    CHECK(ctx, bodies::active_index(record_of(f, ground)) == sleep::INACTIVE_BODY_INDEX && bodies::awake_count(f.world->bodies) == 4);

    release_fixture(f);
    shape = nullptr;
}

void test_rigid_body_set_motion_type(TestCtx &ctx) {
    Fixture f = make_fixture();
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});
    BodyId body = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::STATIC});
    CHECK(ctx, rigid_body::get_inverse_mass(*f.world, body) == 0.0f && bodies::awake_count(f.world->bodies) == 0);

    // static to dynamic: on the active list, with the box's inverse mass (1 m^3 at 1000 kg/m^3)
    rigid_body::set_motion_type(*f.world, body, MotionType::DYNAMIC, false);
    CHECK(ctx, bodies::active_index(record_of(f, body)) == 0 && bodies::awake_count(f.world->bodies) == 1);
    CHECK_NEAR(ctx, rigid_body::get_inverse_mass(*f.world, body), 1.0f / 1000.0f, 1e-8f);

    // dynamic to static: off the list and stopped
    rigid_body::set_linear_velocity(*f.world, body, vec3f::make(1.0f, 2.0f, 3.0f));
    rigid_body::set_angular_velocity(*f.world, body, vec3f::make(1.0f, 0.0f, 0.0f));
    rigid_body::set_motion_type(*f.world, body, MotionType::STATIC, true);
    CHECK(ctx, bodies::active_index(record_of(f, body)) == sleep::INACTIVE_BODY_INDEX && bodies::awake_count(f.world->bodies) == 0);
    CHECK(ctx, vec3f::length(rigid_body::get_linear_velocity(*f.world, body)) == 0.0f && vec3f::length(rigid_body::get_angular_velocity(*f.world, body)) == 0.0f);

    // a static body made kinematic starts active, woken or not, and stays so made dynamic
    rigid_body::set_motion_type(*f.world, body, MotionType::KINEMATIC, false);
    CHECK(ctx, bodies::active_index(record_of(f, body)) == 0 && bodies::awake_count(f.world->bodies) == 1);
    rigid_body::set_motion_type(*f.world, body, MotionType::DYNAMIC, true);
    CHECK(ctx, !rigid_body::is_sleeping(*f.world, body) && bodies::active_index(record_of(f, body)) == 0);

    // the object layer is a plain write here; the broadphase is the caller's
    const uint32_t other = layers::add_object_layer(f.world->settings.layers, 0);
    rigid_body::set_object_layer(*f.world, body, other);
    CHECK(ctx, rigid_body::get_object_layer(*f.world, body) == other);

    release_fixture(f);
    shape = nullptr;
}

void test_rigid_body_move_kinematic(TestCtx &ctx) {
    Fixture f = make_fixture();
    // a centre of mass off the origin, so the linear part has to follow the rotated offset
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});
    shape->center_of_mass = vec3f::make(1.0f, 0.0f, 0.0f);
    BodyId body = rigid_body::create(*f.world, {.shape = shape, .object_layer = f.moving, .motion_type = MotionType::KINEMATIC});
    CHECK(ctx, near_point(rigid_body::get_center_of_mass_position(*f.world, body), 1.0f, 0.0f, 0.0f));

    // to (1, 2, 3), a quarter turn about y, in half a second
    const float dt = 0.5f;
    const Vec3f target_position = vec3f::make(1.0f, 2.0f, 3.0f);
    const Quatf target_quaternion = axis_angle(vec3f::axis_y(), scalar::PI * 0.5f);
    // asleep: the move wakes it, or the next step would leave it where it is
    rigid_body::sleep(*f.world, body);
    CHECK(ctx, rigid_body::is_sleeping(*f.world, body));
    rigid_body::move_kinematic(*f.world, body, target_position, target_quaternion, dt);
    CHECK(ctx, !rigid_body::is_sleeping(*f.world, body));
    // the offset (1, 0, 0) turned a quarter about y is (0, 0, -1): the com goes (1, 0, 0) -> (1, 2, 2)
    CHECK(ctx, near_point(rigid_body::get_linear_velocity(*f.world, body), 0.0f, 4.0f, 4.0f, 1e-4f));
    CHECK(ctx, near_point(rigid_body::get_angular_velocity(*f.world, body), 0.0f, scalar::PI, 0.0f, 1e-4f));

    // stepping those velocities over dt lands on the target
    const Vec3f linear_step = vec3f::scale(rigid_body::get_linear_velocity(*f.world, body), dt);
    const Vec3f angular_step = vec3f::scale(rigid_body::get_angular_velocity(*f.world, body), dt);
    BodySim &sim = sim_of(f, body);
    rigid_body_step::add_position_step(sim, linear_step);
    rotate_by_axis_angle(sim, angular_step);
    rigid_body_step::derive_transform(record_of(f, body), sim);
    CHECK(ctx, vec3f::distance(rigid_body::get_position(*f.world, body), target_position) < 1e-4f);
    CHECK(ctx, scalar::abs(quatf::dot(rigid_body::get_quaternion(*f.world, body), target_quaternion)) > 1.0f - 1e-5f);

    release_fixture(f);
    shape = nullptr;
}

void test_rigid_body_inverse_inertia_outside_the_step(TestCtx &ctx) {
    // the in-step setup, without the step: a rotated 1 x 2 x 4 box with rotation about y locked
    Fixture f = make_fixture();
    Ref<Shape> shape = box::create({.half_extents = vec3f::make(0.5f, 1.0f, 2.0f)});
    const Quatf rotation = axis_angle(vec3f::make(0.3f, 0.8f, -0.5f), 0.9f);
    BodyId body = rigid_body::create(*f.world, {.shape = shape,
                                                    .object_layer = f.moving,
                                                    .motion_type = MotionType::DYNAMIC,
                                                    .position = vec3f::make(0.0f, 10.0f, 0.0f),
                                                    .quaternion = rotation,
                                                    .allowed_degrees_of_freedom = dof::DOF_ALL & ~dof::ROTATION_Y,
                                                    .angular_damping = 0.0f});
    const Mat4f inverse_inertia = rigid_body::get_inverse_inertia(*f.world, body);
    const Mat4f fresh = motion_properties::get_inverse_inertia_for_rotation(sim_of(f, body).motion, mat4f::from_quat(rotation));
    CHECK(ctx, same_bits(inverse_inertia, fresh));
    // a torque gets no response about the locked world y axis
    const Vec3f response = mat4f::multiply3x3_vec(inverse_inertia, vec3f::make(3.0f, -2.0f, 5.0f));
    CHECK(ctx, vec3f::y(response) == 0.0f && (vec3f::x(response) != 0.0f || vec3f::z(response) != 0.0f));
    // the solver's stored inertia is the same bits as a fresh computation
    CHECK(ctx, same_bits(sim_of(f, body).motion.world_inverse_inertia, fresh));

    // a rotation written between steps stores the inertia for it; a position leaves it be
    rigid_body::set_position(*f.world, body, vec3f::make(0.0f, 0.0f, 0.0f), false);
    CHECK(ctx, same_bits(sim_of(f, body).motion.world_inverse_inertia, fresh));
    const Quatf turned = axis_angle(vec3f::make(0.0f, 1.0f, 0.0f), scalar::PI * 0.5f);
    rigid_body::set_quaternion(*f.world, body, turned, true);
    const Mat4f for_turned = motion_properties::get_inverse_inertia_for_rotation(sim_of(f, body).motion, mat4f::from_quat(turned));
    CHECK(ctx, same_bits(sim_of(f, body).motion.world_inverse_inertia, for_turned));
    rigid_body::set_transform(*f.world, body, vec3f::make(0.0f, 1.0f, 0.0f), rotation, false);
    CHECK(ctx, same_bits(sim_of(f, body).motion.world_inverse_inertia, fresh));

    // a change of inertia stores it for the current rotation
    rigid_body::set_allowed_degrees_of_freedom(*f.world, body, dof::DOF_ALL);
    const Mat4f unlocked = motion_properties::get_inverse_inertia_for_rotation(sim_of(f, body).motion, mat4f::from_quat(rotation));
    CHECK(ctx, same_bits(sim_of(f, body).motion.world_inverse_inertia, unlocked) && !same_bits(unlocked, fresh));

    release_fixture(f);
    shape = nullptr;
}

void test_rigid_body_center_of_mass_and_surface_normal(TestCtx &ctx) {
    Fixture f = make_fixture();
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(1.0f)});
    shape->center_of_mass = vec3f::make(2.0f, 0.0f, 0.0f);
    // a quarter turn about z at (5, 10, 0): the com offset (2, 0, 0) turns to (0, 2, 0)
    const Quatf turned = axis_angle(vec3f::axis_z(), scalar::PI * 0.5f);
    BodyId body = rigid_body::create(*f.world, {.shape = shape,
                                                    .object_layer = f.moving,
                                                    .motion_type = MotionType::DYNAMIC,
                                                    .position = vec3f::make(5.0f, 10.0f, 0.0f),
                                                    .quaternion = turned});
    CHECK(ctx, near_point(rigid_body::get_center_of_mass_position(*f.world, body), 5.0f, 12.0f, 0.0f));
    BodySim &sim = sim_of(f, body);
    sim.position = vec3f::zero();
    bodies::update_center_of_mass_position(record_of(f, body), sim);
    CHECK(ctx, near_point(rigid_body::get_center_of_mass_position(*f.world, body), 0.0f, 2.0f, 0.0f));

    // the local +x face turned onto world +y: its normal comes back in world space
    Vec3f normal = rigid_body::get_world_space_surface_normal(*f.world, body, sub_shape::EMPTY_SUB_SHAPE_ID, vec3f::make(0.0f, 1.0f, 0.0f));
    CHECK(ctx, near_point(normal, 0.0f, 1.0f, 0.0f));
    // and relative to the shape origin, not the centre of mass
    rigid_body::set_position(*f.world, body, vec3f::make(5.0f, 10.0f, 0.0f), false);
    normal = rigid_body::get_world_space_surface_normal(*f.world, body, sub_shape::EMPTY_SUB_SHAPE_ID, vec3f::make(5.0f, 9.0f, 0.0f));
    CHECK(ctx, near_point(normal, 0.0f, -1.0f, 0.0f));

    // a leaf shape is itself; the sub-shape transform starts from the one given
    GetLeafShapeResult leaf = rigid_body::create_get_leaf_shape_result();
    CHECK(ctx, leaf.shape == nullptr && leaf.remainder == sub_shape::EMPTY_SUB_SHAPE_ID);
    rigid_body::get_leaf_shape(leaf, shape, sub_shape::EMPTY_SUB_SHAPE_ID);
    CHECK(ctx, leaf.shape == shape && leaf.remainder == sub_shape::EMPTY_SUB_SHAPE_ID);
    GetSubShapeTransformedShapeResult transformed = rigid_body::create_get_sub_shape_transformed_shape_result();
    rigid_body::get_sub_shape_transformed_shape(transformed, shape, sub_shape::EMPTY_SUB_SHAPE_ID, vec3f::make(1.0f, 2.0f, 3.0f), turned, vec3f::make(2.0f, 2.0f, 2.0f));
    CHECK(ctx, transformed.shape == shape && near_point(transformed.position, 1.0f, 2.0f, 3.0f) && near_point(transformed.scale, 2.0f, 2.0f, 2.0f));
    CHECK(ctx, same_bits(transformed.rotation, turned));

    release_fixture(f);
    shape = nullptr;
}

void test_rigid_body_bodies_share_constraint(TestCtx &ctx) {
    RigidBody a = {};
    RigidBody b = {};
    // no constraints on either: not connected
    CHECK(ctx, !bodies::share_constraint(a, b));
    const ConstraintId hinge = constraint_id::ser(0, ConstraintType::HINGE, 1);
    const ConstraintId point = constraint_id::ser(0, ConstraintType::POINT, 1);
    const ConstraintId fixed = constraint_id::ser(4, ConstraintType::FIXED, 2);
    a.constraint_ids.push(hinge);
    CHECK(ctx, !bodies::share_constraint(a, b));
    // same index, different type: a different constraint
    b.constraint_ids.push(point);
    b.constraint_ids.push(fixed);
    CHECK(ctx, !bodies::share_constraint(a, b) && !bodies::share_constraint(b, a));
    // a shared id connects them, whichever list is shorter
    b.constraint_ids.push(hinge);
    CHECK(ctx, bodies::share_constraint(a, b) && bodies::share_constraint(b, a));
    a.constraint_ids.release();
    b.constraint_ids.release();
}

void test_rigid_body_filter_from_body(TestCtx &ctx) {
    Fixture f = make_fixture();
    // a second broadphase layer with a static layer the moving layer collides with, and a third it does not
    const uint32_t broadphase_static = layers::add_broadphase_layer(f.world->settings.layers);
    const uint32_t still = layers::add_object_layer(f.world->settings.layers, broadphase_static);
    const uint32_t ghost = layers::add_object_layer(f.world->settings.layers, broadphase_static);
    layers::enable_collision(f.world->settings.layers, f.moving, still);
    const BodyId body = rigid_body::create(
        *f.world, {.object_layer = f.moving, .motion_type = MotionType::STATIC, .collision_groups = 0b0110, .collision_mask = 0b0011});
    Filter query = filter::create(f.world->settings.layers);
    filter::set_from_body(query, *f.world, body);
    CHECK(ctx, filter::filter_object_layer(query, f.moving) && filter::filter_object_layer(query, still));
    CHECK(ctx, !filter::filter_object_layer(query, ghost));
    CHECK(ctx, filter::filter_broadphase_layer(query, 0) && filter::filter_broadphase_layer(query, broadphase_static));
    CHECK(ctx, query.collision_groups == 0b0110 && query.collision_mask == 0b0011);
    release_fixture(f);
}
