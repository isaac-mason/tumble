#include "physics/validate_islands.h"
#include "tumble/physics/update.h"
#include "physics/event_log.h"

#include "tumble/physics/body/sleep.h"
#include "tumble/physics/constraints/distance_constraint.h"
#include "tumble/physics/constraints/point_constraint.h"
#include "tumble/physics/shapes/convex_hull.h"
#include "tumble/physics/shapes/triangle_mesh.h"
#include "tumble/physics/shapes/utils/triangle_mesh_builder.h"
#include "world_test_scene.h"
#include "test_math.h"


namespace {

/** bitwise equality, so -0 and 0 or two NaNs are told apart */
bool bits_equal(const void *a, const void *b, uint32_t bytes) {
    const uint8_t *bytes_a = static_cast<const uint8_t *>(a);
    const uint8_t *bytes_b = static_cast<const uint8_t *>(b);
    for (uint32_t i = 0; i < bytes; i++) {
        if (bytes_a[i] != bytes_b[i]) return false;
    }
    return true;
}

RigidBody &record_of(const World &world, BodyId body_id) { return *bodies::get(world.bodies, body_id); }

BodySim &sim_of(World &world, BodyId body_id) { return bodies::sim(world.bodies, record_of(world, body_id)); }

BodyState &state_of(World &world, BodyId body_id) { return bodies::state(world.bodies, record_of(world, body_id)); }

/** the island of a dynamic body, or null */
const Island *island_of(const World &world, BodyId body_id) {
    const RigidBody &body = record_of(world, body_id);
    return body.island.island == islands::NONE ? nullptr : &world.islands.list[body.island.island];
}

BodyId add_floor(WorldScene &scene, float half_extent = 10.0f) {
    return add_body(scene, box::create({.half_extents = vec3f::make(half_extent, 0.5f, half_extent)}), MotionType::STATIC, {0.0f, -0.5f, 0.0f});
}

BodyId add_unit_box(WorldScene &scene, const Float3 &position) {
    return add_body(scene, box::create({.half_extents = vec3f::splat(0.5f)}), MotionType::DYNAMIC, position);
}

/** a mesh shape over flat xyz positions and triangle indices */
Shape *make_mesh(const float *positions, uint32_t num_positions, const uint32_t *indices, uint32_t num_indices) {
    TriangleMeshShapeSettings settings;
    settings.positions = positions;
    settings.num_positions = num_positions;
    settings.indices = indices;
    settings.num_indices = num_indices;
    return triangle_mesh::create(settings);
}

bool reject_every_pair(EventLog &, const PairEvent &) { return true; }

/** the step with the listener rejecting every pair */
void step_rejecting_pairs(World &world) {
    EventLog &log = step_events(world);
    log.reject_pair = reject_every_pair;
    step_world(world);
    log.reject_pair = nullptr;
}

/** the step with the listener rejecting the contacts `reject` picks */
void step_rejecting_contacts(World &world, bool (*reject)(EventLog &, const ContactEvent &)) {
    EventLog &log = step_events(world);
    log.reject_contact = reject;
    step_world(world);
    log.reject_contact = nullptr;
}

/** the step with the listener passing every contact's settings to `change` */
void step_changing_contacts(World &world, void (*change)(EventLog &, const ContactEvent &, ContactSettings &)) {
    EventLog &log = step_events(world);
    log.change_contact = change;
    step_world(world);
    log.change_contact = nullptr;
}

}  // namespace


static Vec3f spin_box(TestCtx &ctx, Vec3f half_extents, Vec3f spin, uint32_t substeps, uint32_t steps) {
    WorldScene scene = make_world_scene(ctx);
    World &world = *scene.world;
    world.settings.solver.substeps = substeps;
    const Quatf rotation = axis_angle(vec3f::make(1.0f, 2.0f, 3.0f), 0.7f);
    RigidBodySettings settings = body_settings(box::create({.half_extents = half_extents}), scene.moving, MotionType::DYNAMIC, {});
    settings.angular_damping = 0.0f;
    settings.quaternion = rotation;
    const BodyId id = rigid_body::create(world, settings);
    rigid_body::set_angular_velocity(world, id, vec3f::transform_quat(spin, rotation));
    for (uint32_t i = 0; i < steps; ++i) step_world(world, WORLD_TEST_DELTA_TIME / (float)steps);
    const Vec3f result = vec3f::transform_quat(rigid_body::get_angular_velocity(world, id), quatf::conjugate(rotation));
    release_world_scene(scene);
    return result;
}

void test_update_gyroscopic_precession(TestCtx &ctx) {
    const Vec3f half_extents = vec3f::make(1.0f, 2.0f, 1.0f);
    const Vec3f spin = vec3f::make(3.0f, 4.0f, 0.0f);
    const float coupling = WORLD_TEST_DELTA_TIME * 4.0f * (5.0f - 2.0f) / 5.0f;
    const float x = 3.0f / (1.0f + coupling * coupling);
    CHECK(ctx, near3(spin_box(ctx, half_extents, spin, 1, 1), vec3f::make(x, 4.0f, coupling * x), 1e-5f));
    const Vec3f axial = vec3f::make(0.0f, 4.0f, 0.0f);
    CHECK(ctx, near3(spin_box(ctx, half_extents, axial, 1, 1), axial, 1e-5f));
    CHECK(ctx, near3(spin_box(ctx, vec3f::make(1.0f, 1.2f, 1.0f), spin, 1, 1), spin, 1e-5f));
}

void test_update_gyroscopic_substeps(TestCtx &ctx) {
    const Vec3f half_extents = vec3f::make(0.5f, 2.0f, 1.0f);
    const Vec3f spin = vec3f::make(3.0f, 4.0f, -5.0f);
    const Vec3f substepped = spin_box(ctx, half_extents, spin, 4, 1);
    const Vec3f stepped = spin_box(ctx, half_extents, spin, 1, 4);
    CHECK(ctx, near3(substepped, stepped, 1e-5f));
}

void test_update_mixed_speed_limits_and_locked_axes(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    World &world = *scene.world;
    world.settings.gravity_enabled = false;
    world.settings.solver.substeps = 1;
    Shape *shape = box::create({.half_extents = vec3f::splat(0.5f)});
    const BodyId still = add_body(scene, shape, MotionType::KINEMATIC, {});
    const BodyId fast = add_body(scene, shape, MotionType::DYNAMIC, {4.0f, 0.0f, 0.0f});
    const BodyId locked = add_body(scene, shape, MotionType::DYNAMIC, {8.0f, 0.0f, 0.0f});
    const BodyId moving = add_body(scene, shape, MotionType::KINEMATIC, {12.0f, 0.0f, 0.0f});
    const BodyId last = add_body(scene, shape, MotionType::DYNAMIC, {16.0f, 0.0f, 0.0f});
    MotionProperties &mp = sim_of(world, fast).motion;
    mp.max_linear_velocity = 5.0f;
    mp.max_angular_velocity = 2.0f;
    mp.linear_damping = mp.angular_damping = 0.0f;
    state_of(world, fast).linear_velocity = vec3f::make(3e20f, -4e20f, 0.0f);
    state_of(world, fast).angular_velocity = vec3f::make(0.0f, 0.0f, 8.0f);
    rigid_body::set_allowed_degrees_of_freedom(world, locked, dof::TRANSLATION_X | dof::ROTATION_Z);
    state_of(world, locked).linear_velocity = vec3f::splat(1.0f);
    state_of(world, locked).angular_velocity = vec3f::splat(1.0f);
    state_of(world, moving).linear_velocity = vec3f::make(0.0f, 3.0f, 0.0f);
    rigid_body::add_torque(world, last, vec3f::make(0.0f, 1000.0f, 0.0f), true);
    step_world(world);
    CHECK(ctx, near3(rigid_body::get_position(world, still), vec3f::zero(), 0.0f));
    CHECK(ctx, near3(state_of(world, still).linear_velocity, vec3f::zero(), 0.0f));
    CHECK(ctx, near3(state_of(world, still).angular_velocity, vec3f::zero(), 0.0f));
    CHECK(ctx, near3(state_of(world, fast).linear_velocity, vec3f::make(3.0f, -4.0f, 0.0f), 1e-6f));
    CHECK(ctx, near3(state_of(world, fast).angular_velocity, vec3f::make(0.0f, 0.0f, 2.0f), 1e-6f));
    const float damped = 1.0f - 0.05f * WORLD_TEST_DELTA_TIME;
    CHECK(ctx, near3(state_of(world, locked).linear_velocity, vec3f::make(damped, 0.0f, 0.0f), 1e-6f));
    CHECK(ctx, near3(state_of(world, locked).angular_velocity, vec3f::make(0.0f, 0.0f, damped), 1e-6f));
    CHECK(ctx, near3(state_of(world, moving).linear_velocity, vec3f::make(0.0f, 3.0f, 0.0f), 0.0f));
    CHECK(ctx, near3(state_of(world, last).angular_velocity, vec3f::make(0.0f, 6.0f * WORLD_TEST_DELTA_TIME * damped, 0.0f), 1e-6f));
    release_world_scene(scene);
}

void test_update_discarded_lane_inputs(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    Shape *cube = box::create({.half_extents = vec3f::splat(0.5f)});
    Shape *rod = box::create({.half_extents = vec3f::make(0.25f, 0.25f, 1.0f)});
    World &world = *scene.world;
    const BodyId still = add_body(scene, cube, MotionType::KINEMATIC, {});
    const BodyId fast = add_body(scene, cube, MotionType::DYNAMIC, {4.0f, 0.0f, 0.0f});
    add_body(scene, rod, MotionType::DYNAMIC, {8.0f, 0.0f, 0.0f});
    sim_of(world, still).motion.gravity_factor = 3e38f;
    sim_of(world, still).motion.linear_damping = 1000.0f;
    sim_of(world, still).motion.angular_damping = __builtin_nanf("");
    sim_of(world, fast).motion.max_angular_velocity = 2.0f;
    sim_of(world, fast).motion.angular_damping = 0.0f;
    state_of(world, fast).angular_velocity = vec3f::make(scalar::INF, 0.0f, 0.0f);
    step_world(world);
    CHECK(ctx, near3(state_of(world, fast).angular_velocity, vec3f::make(2.0f, 0.0f, 0.0f), 0.0f));
    CHECK(ctx, near3(state_of(world, still).linear_velocity, vec3f::zero(), 0.0f));
    release_world_scene(scene);
}

void test_update_position_and_aabb_follow_center_of_mass(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    BodyId body = add_body(scene, sphere::create({.radius = 0.5f}), MotionType::DYNAMIC, {1.0f, 10.0f, 2.0f});
    step_world(*scene.world);
    CHECK(ctx, vec3f::y(rigid_body::get_center_of_mass_position(*scene.world, body)) < 10.0f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, body)), vec3f::y(rigid_body::get_center_of_mass_position(*scene.world, body)), 1e-6f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_aabb(*scene.world, body).min), vec3f::y(rigid_body::get_position(*scene.world, body)) - 0.5f, 1e-5f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_aabb(*scene.world, body).max), vec3f::y(rigid_body::get_position(*scene.world, body)) + 0.5f, 1e-5f);
    float velocity = 0.0f;
    float height = 10.0f;
    substep_motion(velocity, height, -9.81f, 0.05f, WORLD_TEST_DELTA_TIME, scene.world->settings.solver.substeps);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, body)), velocity, 1e-5f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, body)), height, 1e-5f);
    release_world_scene(scene);
}

void test_update_forces_consumed_by_step_and_zero_step(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    BodyId body = add_unit_box(scene, {0.0f, 10.0f, 0.0f});
    rigid_body::add_force(*scene.world, body, vec3f::make(3.0f, 0.0f, 0.0f), true);
    step_world(*scene.world);
    CHECK(ctx, sim_of(*scene.world, body).motion.force.x == 0.0f && sim_of(*scene.world, body).motion.force.y == 0.0f && sim_of(*scene.world, body).motion.force.z == 0.0f);
    // a = F/m over one step (the unit box of density 1000 has m = 1000)
    float pushed = 0.0f;
    float x = 0.0f;
    substep_motion(pushed, x, 3.0f / 1000.0f, 0.05f, WORLD_TEST_DELTA_TIME, scene.world->settings.solver.substeps);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, body)), pushed, 1e-9f);

    // a step of no time moves nothing and leaves the force for the next step, as jolt's
    rigid_body::add_force(*scene.world, body, vec3f::make(3.0f, 0.0f, 0.0f), true);
    const Vec3f position = rigid_body::get_position(*scene.world, body);
    const float velocity = vec3f::x(rigid_body::get_linear_velocity(*scene.world, body));
    step_world(*scene.world, 0.0f);
    CHECK(ctx, sim_of(*scene.world, body).motion.force.x == 3.0f);
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, body)) == vec3f::x(position) && vec3f::y(rigid_body::get_position(*scene.world, body)) == vec3f::y(position));
    step_world(*scene.world);
    CHECK(ctx, sim_of(*scene.world, body).motion.force.x == 0.0f);
    CHECK(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, body)) > velocity);
    release_world_scene(scene);
}

void test_update_step_of_no_time_reports_no_contacts_and_keeps_them(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.sleeping.allow_sleeping = false; });
    add_floor(scene);
    add_unit_box(scene, {0.0f, 0.5f, 0.0f});
    for (uint32_t i = 0; i < 10; i++) step_world(*scene.world);
    CHECK(ctx, step_events(*scene.world).contacts_persisted.length == 1);

    // no collision runs, so nothing is reported, and the contact is still there for the next step
    step_world(*scene.world, 0.0f);
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 0 && step_events(*scene.world).contacts_persisted.length == 0);
    CHECK(ctx, step_events(*scene.world).contacts_removed.length == 0);
    step_world(*scene.world);
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 0 && step_events(*scene.world).contacts_persisted.length == 1);
    release_world_scene(scene);
}


void test_update_islands_group_contacts_and_exclude_static(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    Shape *shape = sphere::create({.radius = 0.5f});
    BodyId body_1 = add_body(scene, shape, MotionType::DYNAMIC, {0.0f, 0.5f, 0.0f});
    BodyId body_2 = add_body(scene, shape, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId static_body = add_body(scene, shape, MotionType::STATIC, {5.0f, 0.0f, 0.0f});
    BodyId body_3 = add_body(scene, shape, MotionType::DYNAMIC, {10.0f, 0.0f, 0.0f});

    step_world(*scene.world);

    CHECK(ctx, record_of(*scene.world, static_body).island.island == islands::NONE);
    CHECK(ctx, island_of(*scene.world, body_1) != nullptr && island_of(*scene.world, body_1) == island_of(*scene.world, body_2));
    CHECK(ctx, island_of(*scene.world, body_3) != nullptr && island_of(*scene.world, body_3) != island_of(*scene.world, body_1));
    CHECK(ctx, scene.world->bodies.sets.sets[solver_set::AWAKE].islands.length == 2);
    CHECK(ctx, island_of(*scene.world, body_1)->bodies.count == 2 && island_of(*scene.world, body_1)->contacts.count == 1);
    CHECK(ctx, island_of(*scene.world, body_3)->bodies.count == 1 && island_of(*scene.world, body_3)->contacts.count == 0);
    release_world_scene(scene);
}

// three touching boxes of every motion type: two dynamic ones share an island, a dynamic one touching only kinematic or
// static ones has an island of its own, a kinematic or static one none
void test_update_islands_join_dynamic_bodies_only(TestCtx &ctx) {
    const MotionType types[3] = {MotionType::STATIC, MotionType::KINEMATIC, MotionType::DYNAMIC};
    for (MotionType m1 : types) {
        for (MotionType m2 : types) {
            for (MotionType m3 : types) {
                WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.gravity = vec3f::zero(); });
                BodyId b1 = add_body(scene, box::create({.half_extents = vec3f::splat(1.0f)}), m1, {0.0f, 0.0f, 0.0f});
                BodyId b2 = add_body(scene, box::create({.half_extents = vec3f::splat(1.0f)}), m2, {1.99f, 0.0f, 0.0f});
                BodyId b3 = add_body(scene, box::create({.half_extents = vec3f::splat(1.0f)}), m3, {3.98f, 0.0f, 0.0f});
                step_world(*scene.world);

                const BodyId ids[3] = {b1, b2, b3};
                const MotionType motion[3] = {m1, m2, m3};
                for (uint32_t i = 0; i < 3; i++) {
                    CHECK(ctx, (island_of(*scene.world, ids[i]) != nullptr) == (motion[i] == MotionType::DYNAMIC));
                }
                const bool dynamic1 = m1 == MotionType::DYNAMIC, dynamic2 = m2 == MotionType::DYNAMIC, dynamic3 = m3 == MotionType::DYNAMIC;
                if (dynamic1 && dynamic2) CHECK(ctx, island_of(*scene.world, b1) == island_of(*scene.world, b2));
                if (dynamic3 && dynamic2) CHECK(ctx, island_of(*scene.world, b3) == island_of(*scene.world, b2));
                if (dynamic1 && dynamic3) CHECK(ctx, (island_of(*scene.world, b1) == island_of(*scene.world, b3)) == dynamic2);
                release_world_scene(scene);
            }
        }
    }
}

void test_update_island_goes_to_a_sleeping_set_and_returns_on_wake(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    BodyId ground = add_floor(scene);
    BodyId resting = add_unit_box(scene, {0.0f, 0.5f, 0.0f});

    step_world(*scene.world);
    CHECK(ctx, island_of(*scene.world, resting) != nullptr && island_of(*scene.world, resting)->set_index == solver_set::AWAKE);
    CHECK(ctx, record_of(*scene.world, ground).island.island == islands::NONE);

    for (uint32_t i = 0; i < 240 && !rigid_body::is_sleeping(*scene.world, resting); i++) step_world(*scene.world);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, resting));
    CHECK(ctx, island_of(*scene.world, resting)->set_index == record_of(*scene.world, resting).set_index);
    CHECK(ctx, scene.world->bodies.sets.sets[solver_set::AWAKE].islands.length == 0);

    // a ball dropped on it wakes it, and the two share an island
    BodyId ball = add_body(scene, sphere::create({.radius = 0.25f}), MotionType::DYNAMIC, {0.0f, 1.3f, 0.0f});
    rigid_body::set_linear_velocity(*scene.world, ball, vec3f::make(0.0f, -5.0f, 0.0f));
    for (uint32_t i = 0; i < 30 && rigid_body::is_sleeping(*scene.world, resting); i++) step_world(*scene.world);
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, resting));
    CHECK(ctx, island_of(*scene.world, resting)->set_index == solver_set::AWAKE);
    CHECK(ctx, island_of(*scene.world, resting) == island_of(*scene.world, ball));
    CHECK(ctx, record_of(*scene.world, ground).island.island == islands::NONE);
    release_world_scene(scene);
}

void test_update_splits_all_dirty_islands_with_a_sleepy_body(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.gravity = vec3f::make(0.0f, 0.0f, 0.0f); });
    BodyId pairs[3][2];
    for (uint32_t i = 0; i < 3; i++) {
        const float x = 10.0f * (float)i;
        pairs[i][0] = add_unit_box(scene, {x, 0.0f, 0.0f});
        pairs[i][1] = add_unit_box(scene, {x, 5.0f, 0.0f});
        const int32_t contact = contacts::create_contact(scene.world->contacts, record_of(*scene.world, pairs[i][0]), record_of(*scene.world, pairs[i][1]));
        islands::link_contact(*scene.world, contact);
        islands::unlink_contact(scene.world->islands, scene.world->contacts, contact);
    }
    CHECK(ctx, scene.world->bodies.sets.sets[solver_set::AWAKE].islands.length == 3);

    World &world = *scene.world;
    for (uint32_t i = 0; i < 3; i++) {
        for (uint32_t j = 0; j < i; j++) sim_of(world, pairs[i][j]).motion.sleep_test_timer = world.settings.sleeping.time_before_sleep;
    }
    step_world(world);
    CHECK(ctx, world::get_num_active_bodies(world) == 3);
    for (uint32_t i = 0; i < 3; i++) {
        CHECK(ctx, (island_of(world, pairs[i][0]) != island_of(world, pairs[i][1])) == (i > 0));
        for (uint32_t j = 0; j < 2; j++) {
            CHECK(ctx, rigid_body::is_sleeping(world, pairs[i][j]) == (j < i));
            CHECK(ctx, island_of(world, pairs[i][j])->constraint_remove_count == (i == 0 ? 1u : 0u));
        }
    }
    CHECK(ctx, !world.islands.split_pending);
    sim_of(world, pairs[0][0]).motion.sleep_test_timer = world.settings.sleeping.time_before_sleep;
    step_world(world);
    CHECK(ctx, rigid_body::is_sleeping(world, pairs[0][0]) && rigid_body::is_active(world, pairs[0][1]));
    CHECK(ctx, islands::validate(*scene.world));
    release_world_scene(scene);
}

void test_update_sleeping_body_woken_by_collision(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    BodyId sleeping_body = add_unit_box(scene, {0.0f, 0.5f, 0.0f});
    rigid_body::sleep(*scene.world, sleeping_body);
    BodyId active_body = add_unit_box(scene, {0.0f, 1.5f, 0.0f});
    state_of(*scene.world, active_body).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, sleeping_body) && !rigid_body::is_sleeping(*scene.world, active_body));

    step_world(*scene.world);
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, sleeping_body));
    release_world_scene(scene);
}

void test_update_sleeping_body_on_floor_woken_by_falling_body(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_floor(scene);
    BodyId sleeping_body = add_unit_box(scene, {0.0f, 0.5f, 0.0f});
    rigid_body::sleep(*scene.world, sleeping_body);
    BodyId falling_body = add_unit_box(scene, {0.0f, 2.0f, 0.0f});
    state_of(*scene.world, falling_body).linear_velocity = vec3f::make(0.0f, -5.0f, 0.0f);

    for (uint32_t i = 0; i < 30 && rigid_body::is_sleeping(*scene.world, sleeping_body); i++) step_world(*scene.world);
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, sleeping_body));
    release_world_scene(scene);
}

void test_update_falling_body_lands_on_sleeping_body(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_floor(scene);
    BodyId sleeping_body = add_body(scene, box::create({.half_extents = vec3f::splat(1.0f)}), MotionType::DYNAMIC, {0.0f, 1.0f, 0.0f});
    rigid_body::sleep(*scene.world, sleeping_body);
    BodyId falling_body = add_unit_box(scene, {0.0f, 3.0f, 0.0f});

    for (uint32_t i = 0; i < 120; i++) step_world(*scene.world);

    // resting on the sleeping body's top at y = 2, which stayed on the floor
    CHECK(ctx, vec3f::y(rigid_body::get_position(*scene.world, falling_body)) > 2.0f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, falling_body)), 2.5f, 0.03f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, sleeping_body)), 1.0f, 0.03f);
    release_world_scene(scene);
}

namespace {

/** fifty capsules in a 10 x 5 grid 2 m apart on a floor */
void add_capsule_grid(WorldScene &scene, BodyId *out, float half_height, float radius, float spacing, float y,
                      const Float3 &grid_offset) {
    for (uint32_t i = 0; i < 50; i++) {
        RigidBodySettings settings =
            body_settings(capsule::create({.half_height_of_cylinder = half_height, .radius = radius}), scene.moving, MotionType::DYNAMIC,
                          {(float)(i % 10) * spacing + grid_offset.x, y, (float)(i / 10) * spacing + grid_offset.z});
        settings.restitution = 0.0f;
        out[i] = rigid_body::create(*scene.world, settings);
    }
}

uint32_t count_sleeping(const World &world, const BodyId *body_ids, uint32_t count) {
    uint32_t sleeping = 0;
    for (uint32_t i = 0; i < count; i++) sleeping += rigid_body::is_sleeping(world, body_ids[i]) ? 1 : 0;
    return sleeping;
}

}  // namespace

void test_update_capsule_falls_onto_sleeping_capsule(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_floor(scene, 20.0f);
    BodyId capsules[50];
    add_capsule_grid(scene, capsules, 0.5f, 0.3f, 2.0f, 0.8f, {-9.0f, 0.0f, -4.0f});
    for (uint32_t i = 0; i < 300; i++) step_world(*scene.world);
    CHECK(ctx, count_sleeping(*scene.world, capsules, 50) > 40);

    BodyId target = body_id::INVALID_BODY_ID;
    for (uint32_t i = 0; i < 50 && target == body_id::INVALID_BODY_ID; i++) {
        if (rigid_body::is_sleeping(*scene.world, capsules[i]) && scalar::abs(vec3f::x(rigid_body::get_position(*scene.world, capsules[i]))) < 2.0f && scalar::abs(vec3f::z(rigid_body::get_position(*scene.world, capsules[i]))) < 2.0f) {
            target = capsules[i];
        }
    }
    CHECK(ctx, target != body_id::INVALID_BODY_ID);
    if (target == body_id::INVALID_BODY_ID) return;

    BodyId falling = add_body(scene, capsule::create({.half_height_of_cylinder = 0.5f, .radius = 0.3f}), MotionType::DYNAMIC,
                                  {vec3f::x(rigid_body::get_position(*scene.world, target)), vec3f::y(rigid_body::get_position(*scene.world, target)) + 3.0f, vec3f::z(rigid_body::get_position(*scene.world, target))});
    for (uint32_t i = 0; i < 120; i++) step_world(*scene.world);
    CHECK(ctx, vec3f::y(rigid_body::get_position(*scene.world, falling)) > 1.0f);
    release_world_scene(scene);
}

void test_update_capsule_falls_onto_sleeping_capsule_after_respawns(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_floor(scene, 20.0f);
    BodyId capsules[50];
    add_capsule_grid(scene, capsules, 0.5f, 0.3f, 2.0f, 0.8f, {-9.0f, 0.0f, -4.0f});
    for (uint32_t i = 0; i < 300; i++) step_world(*scene.world);

    // every fifth body removed and spawned again high up, reusing the slots
    for (uint32_t r = 0; r < 10; r++) {
        const uint32_t index = r * 5;
        CHECK(ctx, rigid_body::remove(*scene.world, capsules[index]));
        capsules[index] =
            add_body(scene, capsule::create({.half_height_of_cylinder = 0.5f, .radius = 0.3f}), MotionType::DYNAMIC,
                     {(float)(index % 10) * 2.0f - 9.0f, 5.0f, (float)(index / 10) * 2.0f - 4.0f});
    }
    for (uint32_t i = 0; i < 300; i++) step_world(*scene.world);

    BodyId target = body_id::INVALID_BODY_ID;
    for (uint32_t i = 0; i < 50 && target == body_id::INVALID_BODY_ID; i++) {
        if (rigid_body::is_sleeping(*scene.world, capsules[i])) target = capsules[i];
    }
    CHECK(ctx, target != body_id::INVALID_BODY_ID);
    if (target == body_id::INVALID_BODY_ID) return;

    BodyId falling = add_body(scene, capsule::create({.half_height_of_cylinder = 0.5f, .radius = 0.3f}), MotionType::DYNAMIC,
                                  {vec3f::x(rigid_body::get_position(*scene.world, target)), vec3f::y(rigid_body::get_position(*scene.world, target)) + 3.0f, vec3f::z(rigid_body::get_position(*scene.world, target))});
    for (uint32_t i = 0; i < 120; i++) step_world(*scene.world);
    CHECK(ctx, vec3f::y(rigid_body::get_position(*scene.world, falling)) > 1.0f);
    release_world_scene(scene);
}

void test_update_large_capsule_falls_onto_sleeping_capsules(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_floor(scene, 50.0f);
    BodyId capsules[50];
    for (uint32_t i = 0; i < 50; i++) {
        RigidBodySettings settings =
            body_settings(capsule::create({.half_height_of_cylinder = 1.0f, .radius = 1.0f}), scene.moving, MotionType::DYNAMIC,
                          {(float)(i % 10) * 5.0f - 22.5f, 3.0f, (float)(i / 10) * 5.0f - 10.0f});
        settings.restitution = 0.0f;
        settings.friction = 0.5f;
        capsules[i] = rigid_body::create(*scene.world, settings);
    }
    for (uint32_t i = 0; i < 400; i++) step_world(*scene.world);
    CHECK(ctx, count_sleeping(*scene.world, capsules, 50) > 40);

    BodyId target = body_id::INVALID_BODY_ID;
    for (uint32_t i = 0; i < 50 && target == body_id::INVALID_BODY_ID; i++) {
        if (rigid_body::is_sleeping(*scene.world, capsules[i])) target = capsules[i];
    }
    CHECK(ctx, target != body_id::INVALID_BODY_ID);
    if (target == body_id::INVALID_BODY_ID) return;

    RigidBodySettings settings =
        body_settings(capsule::create({.half_height_of_cylinder = 1.0f, .radius = 1.0f}), scene.moving, MotionType::DYNAMIC,
                      {vec3f::x(rigid_body::get_position(*scene.world, target)), 25.0f, vec3f::z(rigid_body::get_position(*scene.world, target))});
    settings.restitution = 0.0f;
    settings.friction = 0.5f;
    BodyId falling = rigid_body::create(*scene.world, settings);
    for (uint32_t i = 0; i < 180; i++) step_world(*scene.world);
    // stacked capsule centres are at least radius + radius apart
    CHECK(ctx, vec3f::y(rigid_body::get_position(*scene.world, falling)) > 3.0f);
    release_world_scene(scene);
}

void test_update_body_at_rest_sleeps_and_impulse_wakes(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    scene.world->settings.gravity_enabled = false;
    BodyId body = add_body(scene, sphere::create({.radius = 1.0f}), MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, body));

    // time_before_sleep (0.5 s) and a margin
    const uint32_t steps = (uint32_t)__builtin_ceilf((scene.world->settings.sleeping.time_before_sleep + 0.1f) * 60.0f);
    for (uint32_t i = 0; i < steps; i++) step_world(*scene.world);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, body));

    rigid_body::add_impulse(*scene.world, body, vec3f::make(0.0f, 5.0f, 0.0f));
    step_world(*scene.world);
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, body));
    CHECK(ctx, vec3f::y(rigid_body::get_position(*scene.world, body)) > 0.0f);
    release_world_scene(scene);
}


void test_update_sleeping_contacts_kept_and_persisted_on_wake(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    BodyId floor = add_floor(scene);
    BodyId box_body = add_unit_box(scene, {0.0f, 0.5f, 0.0f});

    uint32_t steps = 0;
    for (; steps < 600 && !rigid_body::is_sleeping(*scene.world, box_body); steps++) step_world(*scene.world);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, box_body));
    const uint32_t contacts_at_sleep = pair_contact_count(*scene.world, box_body, floor);
    CHECK(ctx, contacts_at_sleep > 0);

    // asleep, the contacts keep their manifolds and nothing is reported
    uint32_t added = 0;
    uint32_t removed = 0;
    for (uint32_t i = 0; i < 16; i++) {
        step_world(*scene.world);
        added += step_events(*scene.world).contacts_added.length;
        removed += step_events(*scene.world).contacts_removed.length;
    }
    CHECK(ctx, added == 0 && removed == 0);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, box_body));
    CHECK(ctx, pair_contact_count(*scene.world, box_body, floor) == contacts_at_sleep);

    // wake: the kept manifolds are solved at once and reported persisted, not added again
    const float y_before = vec3f::y(rigid_body::get_position(*scene.world, box_body));
    rigid_body::wake(*scene.world, box_body);
    step_world(*scene.world);
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, box_body));
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 0);
    CHECK(ctx, step_events(*scene.world).contacts_removed.length == 0);
    CHECK(ctx, step_events(*scene.world).contacts_persisted.length == contacts_at_sleep);
    CHECK(ctx, pair_contact_count(*scene.world, box_body, floor) == contacts_at_sleep);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, box_body)), y_before, 0.05f);
    release_world_scene(scene);
}


namespace {

/** the points of this step's added contacts, on the given body and on the other one */
uint32_t added_contact_points(World &world, BodyId body_id, Float3 *out_on_body, Float3 *out_on_other, uint32_t max_points) {
    const uint32_t body_index = record_of(world, body_id).index;
    uint32_t count = 0;
    for (uint32_t i = 0; i < step_events(world).contacts_added.length; i++) {
        const ContactEvent &event = step_events(world).contacts_added[i];
        const bool body_is_a = event.body_index_a == body_index;
        for (uint32_t j = 0; j < event.num_points && count < max_points; j++, count++) {
            vec3f::store(out_on_body[count], body_is_a ? event.points_a[j] : event.points_b[j]);
            vec3f::store(out_on_other[count], body_is_a ? event.points_b[j] : event.points_a[j]);
        }
    }
    return count;
}

}  // namespace

void test_update_capsule_lying_on_box_gets_two_points(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    // a 2 m static box with its top at y = 1, and a capsule (radius 0.5, cylinder half height 0.5) lying along x with its
    // bottom line 1 cm into the box's top
    BodyId box_body = add_body(scene, box::create({.half_extents = vec3f::splat(1.0f)}), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    RigidBodySettings settings = body_settings(capsule::create({.half_height_of_cylinder = 0.5f, .radius = 0.5f}), scene.moving,
                                                           MotionType::DYNAMIC, {0.0f, 1.49f, 0.0f});
    settings.quaternion = axis_angle(vec3f::axis_z(), scalar::PI / 2.0f);
    rigid_body::create(*scene.world, settings);

    step_world(*scene.world);

    Float3 on_box[8];
    Float3 on_capsule[8];
    const uint32_t count = added_contact_points(*scene.world, box_body, on_box, on_capsule, 8);
    CHECK(ctx, count == 2);
    if (count != 2) return;
    const float min_x = scalar::min(on_box[0].x, on_box[1].x);
    const float max_x = scalar::max(on_box[0].x, on_box[1].x);
    CHECK_NEAR(ctx, min_x, -0.5f, 1e-3f);
    CHECK_NEAR(ctx, max_x, 0.5f, 1e-3f);
    for (uint32_t i = 0; i < 2; i++) {
        CHECK_NEAR(ctx, on_box[i].y, 1.0f, 1e-3f);
        CHECK_NEAR(ctx, on_box[i].z, 0.0f, 1e-3f);
        CHECK_NEAR(ctx, on_capsule[i].x, on_box[i].x, 1e-3f);
        CHECK(ctx, on_capsule[i].y < 1.0f && on_capsule[i].y > 0.98f);
    }
    release_world_scene(scene);
}

void test_update_box_resting_along_capsule_gets_two_points(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    // a static capsule lying along x with its top line at y = 0.5, and a dynamic box whose bottom face sits 1 cm into it
    RigidBodySettings settings = body_settings(capsule::create({.half_height_of_cylinder = 0.5f, .radius = 0.5f}),
                                                           scene.not_moving, MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    settings.quaternion = axis_angle(vec3f::axis_z(), scalar::PI / 2.0f);
    BodyId capsule_body = rigid_body::create(*scene.world, settings);
    add_body(scene, box::create({.half_extents = vec3f::make(1.0f, 0.5f, 0.5f)}), MotionType::DYNAMIC, {0.0f, 0.99f, 0.0f});

    step_world(*scene.world);

    Float3 on_capsule[8];
    Float3 on_box[8];
    const uint32_t count = added_contact_points(*scene.world, capsule_body, on_capsule, on_box, 8);
    CHECK(ctx, count == 2);
    if (count != 2) return;
    CHECK_NEAR(ctx, scalar::min(on_capsule[0].x, on_capsule[1].x), -0.5f, 1e-3f);
    CHECK_NEAR(ctx, scalar::max(on_capsule[0].x, on_capsule[1].x), 0.5f, 1e-3f);
    for (uint32_t i = 0; i < 2; i++) {
        CHECK_NEAR(ctx, on_capsule[i].y, 0.5f, 1e-3f);
        CHECK_NEAR(ctx, on_capsule[i].z, 0.0f, 1e-3f);
        CHECK_NEAR(ctx, on_box[i].x, on_capsule[i].x, 1e-3f);
        CHECK(ctx, on_box[i].y < 0.5f && on_box[i].y > 0.48f);
    }
    release_world_scene(scene);
}

void test_update_box_on_tessellated_mesh_prunes_to_quad(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    // a 2 m square of 0.1 m cells, 800 triangles: the box touches many, each adding its clipped points to one manifold
    // that is pruned past 32 points before the normals are averaged
    constexpr uint32_t CELLS = 20;
    float positions[(CELLS + 1) * (CELLS + 1) * 3];
    uint32_t indices[CELLS * CELLS * 6];
    uint32_t p = 0;
    for (uint32_t z = 0; z <= CELLS; z++) {
        for (uint32_t x = 0; x <= CELLS; x++) {
            positions[p++] = -1.0f + (float)x * 0.1f;
            positions[p++] = 0.0f;
            positions[p++] = -1.0f + (float)z * 0.1f;
        }
    }
    uint32_t n = 0;
    for (uint32_t z = 0; z < CELLS; z++) {
        for (uint32_t x = 0; x < CELLS; x++) {
            const uint32_t i = z * (CELLS + 1) + x;
            const uint32_t quad[6] = {i, i + CELLS + 1, i + 1, i + 1, i + CELLS + 1, i + CELLS + 2};
            for (uint32_t k = 0; k < 6; k++) indices[n++] = quad[k];
        }
    }
    add_body(scene, make_mesh(positions, (CELLS + 1) * (CELLS + 1), indices, CELLS * CELLS * 6), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    BodyId box_body = add_body(scene, box::create({.half_extents = vec3f::splat(0.5f)}), MotionType::DYNAMIC, {0.0f, 0.49f, 0.0f});

    uint32_t max_points = 0;
    for (uint32_t i = 0; i < 30; i++) {
        step_world(*scene.world);
        for (uint32_t j = 0; j < step_events(*scene.world).contacts_added.length; j++) {
            if (step_events(*scene.world).contacts_added[j].num_points > max_points) max_points = step_events(*scene.world).contacts_added[j].num_points;
        }
    }
    CHECK(ctx, max_points == 4);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, box_body)), 0.5f, 0.05f);
    CHECK(ctx, scalar::abs(vec3f::x(rigid_body::get_position(*scene.world, box_body))) < 0.01f);
    CHECK(ctx, scalar::abs(vec3f::z(rigid_body::get_position(*scene.world, box_body))) < 0.01f);
    release_world_scene(scene);
}

static void check_plank_at_rest(TestCtx &ctx, World &world, BodyId plank, Vec3f normal) {
    for (uint32_t i = 0; i < 180; i++) step_world(world);
    CHECK(ctx, rigid_body::is_sleeping(world, plank));
    const Vec3f position = rigid_body::get_position(world, plank);
    const Quatf rotation = rigid_body::get_quaternion(world, plank);
    for (uint32_t i = 0; i < 4; i++) {
        const Vec3f corner = vec3f::make(i & 1 ? 2.0f : -2.0f, -0.05f, i & 2 ? 0.2f : -0.2f);
        const float gap = vec3f::dot(normal, vec3f::add(position, vec3f::transform_quat(corner, rotation)));
        CHECK(ctx, gap >= -0.003f && gap <= 0.008f);
    }
}

void test_update_plank_spans_two_mesh_edges(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    const float positions[] = {-1.5f, 0, -0.75f, -2.5f, 0, 0, -1.5f, 0, 0.75f,
                                1.5f, 0, -0.75f,  1.5f, 0, 0.75f, 2.5f, 0, 0};
    const uint32_t indices[] = {0, 1, 2, 3, 4, 5};
    add_body(scene, make_mesh(positions, 6, indices, 6), MotionType::STATIC, {0, 0, 0});
    BodyId plank = add_body(scene, box::create({.half_extents = vec3f::make(2.0f, 0.05f, 0.2f)}), MotionType::DYNAMIC, {0, 0.5f, 0});
    check_plank_at_rest(ctx, *scene.world, plank, vec3f::axis_y());
    CHECK(ctx, scalar::abs(vec3f::x(rigid_body::get_position(*scene.world, plank))) < 1.5f);
    release_world_scene(scene);
}

void test_update_long_hull_rests_on_sloped_mesh(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    const float positions[] = {-4, -0.4f, -2, 4, 0.4f, -2, 4, 0.4f, 2, -4, -0.4f, 2};
    const uint32_t indices[] = {0, 2, 1, 0, 3, 2};
    add_body(scene, make_mesh(positions, 4, indices, 6), MotionType::STATIC, {0, 0, 0});
    Vec3f points[8];
    for (uint32_t i = 0; i < 8; i++) {
        points[i] = vec3f::make(i & 1 ? 2.0f : -2.0f, i & 2 ? 0.05f : -0.05f, i & 4 ? 0.2f : -0.2f);
    }
    BodyId plank = add_body(scene, convex_hull::create({.positions = points, .num_positions = 8}), MotionType::DYNAMIC, {0, 0.5f, 0});
    check_plank_at_rest(ctx, *scene.world, plank, unit(vec3f::make(-0.1f, 1.0f, 0.0f)));
    release_world_scene(scene);
}

void test_update_hull_off_its_origin_rests_on_mesh(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    static const float FLOOR_POSITIONS[] = {-4.0f, 0.0f, -4.0f, 4.0f, 0.0f, -4.0f, 4.0f, 0.0f, 4.0f, -4.0f, 0.0f, 4.0f};
    static const uint32_t FLOOR_INDICES[] = {0, 2, 1, 0, 3, 2};
    add_body(scene, make_mesh(FLOOR_POSITIONS, 4, FLOOR_INDICES, 6), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    // a unit cube whose points sit 1 to 2 above its origin, so the origin is below the hull
    Vec3f points[8];
    for (uint32_t i = 0; i < 8; i++) {
        points[i] = vec3f::make(i & 1 ? 0.5f : -0.5f, i & 2 ? 2.0f : 1.0f, i & 4 ? 0.5f : -0.5f);
    }
    ConvexHullShapeSettings hull;
    hull.positions = points;
    hull.num_positions = 8;
    BodyId body = add_body(scene, convex_hull::create(hull), MotionType::DYNAMIC, {0.0f, -0.5f, 0.0f});

    for (uint32_t i = 0; i < 120; i++) step_world(*scene.world);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, body)), -1.0f, 0.02f);
    release_world_scene(scene);
}

// the caller's rejections and changes between the phases

namespace {

void reduction_off(WorldSettings &settings) { settings.narrowphase.use_manifold_reduction = false; }

/** a sphere sunk 0.5 into a 4 x 4 two-triangle floor over its diagonal, so it overlaps both triangles */
BodyId add_sunk_sphere_over_floor(WorldScene &scene) {
    static const float FLOOR_POSITIONS[] = {-2.0f, 0.0f, -2.0f, 2.0f, 0.0f, -2.0f, 2.0f, 0.0f, 2.0f, -2.0f, 0.0f, 2.0f};
    static const uint32_t FLOOR_INDICES[] = {0, 2, 1, 0, 3, 2};
    add_body(scene, make_mesh(FLOOR_POSITIONS, 4, FLOOR_INDICES, 6), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    return add_body(scene, sphere::create({.radius = 1.0f}), MotionType::DYNAMIC, {0.0f, 0.5f, 0.0f});
}

void check_rejected_pair_never_contacts(TestCtx &ctx, WorldScene &scene) {
    BodyId ball = add_sunk_sphere_over_floor(scene);

    // the pair is found, rejected, and never reaches the narrowphase
    step_rejecting_pairs(*scene.world);
    CHECK(ctx, step_events(*scene.world).pairs.length == 1);
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 0);
    CHECK(ctx, scene.world->contact_constraints.rows.length == 0);

    // rejected every step, the ball falls through the floor as if it were not there
    float previous_y = vec3f::y(rigid_body::get_position(*scene.world, ball));
    for (uint32_t i = 0; i < 60; i++) {
        step_rejecting_pairs(*scene.world);
        CHECK(ctx, step_events(*scene.world).contacts_added.length == 0 && step_events(*scene.world).contacts_persisted.length == 0);
        CHECK(ctx, vec3f::y(rigid_body::get_position(*scene.world, ball)) < previous_y);
        previous_y = vec3f::y(rigid_body::get_position(*scene.world, ball));
    }
    CHECK(ctx, body_contact_count(*scene.world, ball) == 0);
    CHECK(ctx, vec3f::y(rigid_body::get_position(*scene.world, ball)) < -3.0f);
}

}  // namespace

void test_update_pair_reject_with_manifold_reduction(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    check_rejected_pair_never_contacts(ctx, scene);
    release_world_scene(scene);
}

void test_update_pair_reject_without_manifold_reduction(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, reduction_off);
    check_rejected_pair_never_contacts(ctx, scene);
    release_world_scene(scene);
}

void test_update_pair_reject_drops_existing_contacts(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    BodyId floor = add_floor(scene);
    BodyId box_body = add_unit_box(scene, {0.0f, 0.5f, 0.0f});
    step_world(*scene.world);
    const uint32_t contacts = pair_contact_count(*scene.world, floor, box_body);
    CHECK(ctx, contacts > 0);

    // rejecting a pair with contacts reports them removed in the narrowphase
    step_rejecting_pairs(*scene.world);
    CHECK(ctx, step_events(*scene.world).contacts_removed.length == contacts);
    CHECK(ctx, pair_contact_count(*scene.world, floor, box_body) == 0);

    // accepted again, the contacts come back as added
    step_world(*scene.world);
    CHECK(ctx, step_events(*scene.world).contacts_added.length == contacts);
    release_world_scene(scene);
}

namespace {

void conveyor_contact(EventLog &, const ContactEvent &, ContactSettings &settings) {
    settings.combined_friction = 1.0f;
    // body 2's surface relative to body 1's: the floor (made first, so body a) moving +x at 2 m/s gives -2
    settings.relative_linear_surface_velocity = vec3f::make(-2.0f, 0.0f, 0.0f);
}

}  // namespace

void test_update_contact_reject_falls_through_floor(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_floor(scene);
    BodyId box_body = add_unit_box(scene, {0.0f, 0.5f, 0.0f});
    BodyId control = add_unit_box(scene, {5.0f, 0.5f, 0.0f});

    // the boxes rest on the floor until the listener rejects the first one's contacts
    step_world(*scene.world);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, box_body)), 0.5f, 0.01f);

    for (uint32_t i = 0; i < 60; i++) {
        step_rejecting_contacts(*scene.world, [](EventLog &, const ContactEvent &contact) {
            // only the first box's contacts (body index 1; the floor is 0, the control 2)
            return contact.body_index_a == 1 || contact.body_index_b == 1;
        });
    }
    // fell freely through the floor, while the control box still rests on it
    CHECK(ctx, vec3f::y(rigid_body::get_position(*scene.world, box_body)) < -3.0f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, control)), 0.5f, 0.02f);
    release_world_scene(scene);
}

void test_update_contact_change_conveyor_moves_resting_box(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_floor(scene);
    BodyId box_body = add_unit_box(scene, {0.0f, 0.5f, 0.0f});

    // settled first, still
    for (uint32_t i = 0; i < 10; i++) step_world(*scene.world);
    CHECK(ctx, scalar::abs(vec3f::x(rigid_body::get_linear_velocity(*scene.world, box_body))) < 1e-3f);

    for (uint32_t i = 0; i < 60; i++) step_changing_contacts(*scene.world, conveyor_contact);
    // carried along with the belt's surface, still resting on it
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, box_body)), 2.0f, 0.02f);
    CHECK(ctx, vec3f::x(rigid_body::get_position(*scene.world, box_body)) > 1.0f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, box_body)), 0.5f, 0.02f);
    CHECK(ctx, scalar::abs(vec3f::z(rigid_body::get_position(*scene.world, box_body))) < 1e-3f);
    release_world_scene(scene);
}

void test_update_events_name_the_step_bodies(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_floor(scene);
    add_unit_box(scene, {0.0f, 0.5f, 0.0f});
    add_unit_box(scene, {3.0f, 0.5f, 0.0f});
    step_world(*scene.world);

    World &world = *scene.world;
    step_world(world);
    CHECK(ctx, step_events(world).pairs.length == 2);
    CHECK(ctx, step_events(world).contacts_added.length == 0 && step_events(world).contacts_persisted.length == 2);
    // each event names the step's bodies, lower id first
    for (uint32_t i = 0; i < step_events(world).pairs.length; i++) CHECK(ctx, step_events(world).pairs[i].body_id_a < step_events(world).pairs[i].body_id_b);
    for (uint32_t i = 0; i < step_events(world).contacts_persisted.length; i++) {
        const ContactEvent &event = step_events(world).contacts_persisted[i];
        CHECK(ctx, event.body_id_a < event.body_id_b);
        CHECK_NEAR(ctx, vec3f::y(event.normal), 1.0f, 1e-4f);
    }
    release_world_scene(scene);
}

// the step as a whole

void test_update_stack_of_ten_stands(TestCtx &ctx) {
    // a stack of ten unit boxes, built after k bodies came and went so the ids (and with them the solve order) differ:
    // every one stands, each box on the one below, sunk at most the slop per contact, none sliding off. an exactly
    // aligned stack takes a sideways kick from the first step's sequential impulses and in some orders creeps by up to
    // tens of cm over 15 s, never sleeping, as a solver of this kind does on these layouts: the ids and so the solve order are
    // these, it tracks this solver to 1e-5 for the first 30 to 300 steps, and its layout 6 never sleeps either
    for (uint32_t k = 0; k < 8; k++) {
        WorldScene scene = make_world_scene(ctx);
        add_floor(scene);
        BodyId scratch[8];
        for (uint32_t j = 0; j < k; j++) scratch[j] = add_unit_box(scene, {50.0f + (float)j * 3.0f, 0.5f, 0.0f});
        for (uint32_t j = 0; j < k; j++) rigid_body::remove(*scene.world, scratch[j]);
        BodyId stack[10];
        for (uint32_t i = 0; i < 10; i++) stack[i] = add_unit_box(scene, {0.0f, 0.5f + (float)i, 0.0f});
        for (uint32_t step = 0; step < 900 && count_sleeping(*scene.world, stack, 10) < 10; step++) step_world(*scene.world);
        for (uint32_t i = 0; i < 10; i++) {
            CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, stack[i])), 0.5f + (float)i, 0.02f * (float)(i + 1));
            CHECK(ctx, scalar::abs(vec3f::x(rigid_body::get_position(*scene.world, stack[i]))) < 0.5f && scalar::abs(vec3f::z(rigid_body::get_position(*scene.world, stack[i]))) < 0.5f);
        }
        release_world_scene(scene);
    }
}

namespace {

/** a pile of boxes, spheres and capsules dropped onto a floor at slight offsets */
WorldScene build_pile(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_floor(scene);
    for (uint32_t i = 0; i < 12; i++) {
        const float offset_x = 0.07f * (float)(i % 3) - 0.05f;
        const float offset_z = 0.03f * (float)(i % 4) - 0.04f;
        const Float3 position = {offset_x, 0.6f + 1.1f * (float)i, offset_z};
        Shape *shape;
        if (i % 3 == 0) shape = box::create({.half_extents = vec3f::splat(0.5f)});
        else if (i % 3 == 1) shape = sphere::create({.radius = 0.45f});
        else shape = capsule::create({.half_height_of_cylinder = 0.3f, .radius = 0.3f});
        RigidBodySettings settings = body_settings(shape, scene.moving, MotionType::DYNAMIC, position);
        settings.quaternion = axis_angle(vec3f::axis_z(), 0.1f * (float)i);
        rigid_body::create(*scene.world, settings);
    }
    return scene;
}

}  // namespace

// warm start across a change of step length

void test_update_landed_box_not_launched_by_a_longer_step(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_floor(scene);
    add_unit_box(scene, {0.0f, 0.5f, 0.0f});
    BodyId top = add_unit_box(scene, {0.0f, 3.0f, 0.0f});

    // short steps until the step that stops the falling box: its contact now holds the large stopping impulse
    const float short_step = 1.0f / 240.0f;
    float previous_velocity = 0.0f;
    for (uint32_t i = 0; i < 400; i++) {
        step_world(*scene.world, short_step);
        const float velocity = vec3f::y(rigid_body::get_linear_velocity(*scene.world, top));
        if (previous_velocity < -2.0f && scalar::abs(velocity) < 0.5f) break;
        previous_velocity = velocity;
    }
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, top)), 1.5f, 0.05f);

    // 32 times longer steps: the warm start scales by at most 4, which the solver takes back, so the box stays put
    float highest = vec3f::y(rigid_body::get_position(*scene.world, top));
    for (uint32_t i = 0; i < 30; i++) {
        step_world(*scene.world, short_step * 32.0f);
        highest = scalar::max(highest, vec3f::y(rigid_body::get_position(*scene.world, top)));
    }
    CHECK(ctx, highest < 1.51f);
    release_world_scene(scene);
}

void test_update_new_shape_not_given_the_old_shapes_cached_contacts(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.sleeping.allow_sleeping = false; });
    add_floor(scene);
    BodyId box = add_unit_box(scene, {0.0f, 0.5f, 0.0f});
    for (uint32_t i = 0; i < 60; i++) step_world(*scene.world);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, box)), 0.5f, 0.01f);

    // twice as tall, its bottom a half metre into the floor: the pair barely moved, but its cached contacts are the old
    // shape's, so it runs the narrowphase and is pushed out
    rigid_body::set_shape(*scene.world, box, box::create({.half_extents = vec3f::make(0.5f, 1.0f, 0.5f)}), false);
    for (uint32_t i = 0; i < 120; i++) step_world(*scene.world);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, box)), 1.0f, 0.03f);
    release_world_scene(scene);
}

// friction lever arms

void test_update_speculative_friction_acts_at_each_bodys_point(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.gravity_enabled = false; });
    const float radius = 0.5f;
    const float gap = 0.01f;
    // the sphere first, so it is body a
    BodyId ball = add_body(scene, sphere::create({.radius = radius}), MotionType::DYNAMIC, {0.0f, radius + gap, 0.0f});
    add_floor(scene);
    state_of(*scene.world, ball).linear_velocity = vec3f::make(1.0f, 0.0f, 0.0f);

    step_world(*scene.world);

    CHECK(ctx, scene.world->contact_constraints.rows.length == 1);
    const Contacts::Contact &contact = contact_constraints::contact_of(scene.world->contact_constraints, scene.world->contacts, 0);
    const Manifold &constraint = contact_constraints::manifold_of(scene.world->contact_constraints, scene.world->contacts, 0);
    CHECK(ctx, (uint32_t)contact.body_index[0] == record_of(*scene.world, ball).index);
    // the ball's friction acts at its own point at the bottom of the ball, the floor's at the floor, not halfway across
    // the gap
    CHECK(ctx, constraint.point_count == 1);
    CHECK_NEAR(ctx, vec3f::y(contact_constraints::world_point_a(contact, constraint.points[0], scene.world->bodies)), gap, 1e-5f);
    CHECK_NEAR(ctx, vec3f::y(contact_constraints::world_point_b(contact, constraint.points[0], scene.world->bodies)), 0.0f, 1e-5f);
    release_world_scene(scene);
}

// waking

namespace {

/** one step, checking it repeats no work: every pair record and every contact appears once in the step's events */
void step_world_checking_events(TestCtx &ctx, World &world) {
    step_world(world);
    const EventLog &log = step_events(world);
    for (uint32_t i = 0; i < log.pairs.length; i++) {
        for (uint32_t j = i + 1; j < log.pairs.length; j++) CHECK(ctx, log.pairs[i].contact_index != log.pairs[j].contact_index);
    }
    const uint32_t added = log.contacts_added.length;
    const uint32_t total = added + log.contacts_persisted.length;
    for (uint32_t i = 0; i < total; i++) {
        const int32_t contact_i = i < added ? log.contacts_added[i].contact_index : log.contacts_persisted[i - added].contact_index;
        for (uint32_t j = i + 1; j < total; j++) {
            const int32_t contact_j = j < added ? log.contacts_added[j].contact_index : log.contacts_persisted[j - added].contact_index;
            CHECK(ctx, contact_i != contact_j);
        }
    }
}

}  // namespace

void test_update_body_hitting_sleeping_stack_wakes_it_whole(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    add_floor(scene);
    BodyId stack[4];
    for (uint32_t i = 0; i < 4; i++) stack[i] = add_unit_box(scene, {0.0f, 0.5f + (float)i, 0.0f});
    for (uint32_t i = 0; i < 300 && !(rigid_body::is_sleeping(*scene.world, stack[0]) && rigid_body::is_sleeping(*scene.world, stack[1]) && rigid_body::is_sleeping(*scene.world, stack[2]) && rigid_body::is_sleeping(*scene.world, stack[3])); i++) {
        step_world(*scene.world);
    }
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, stack[0]) && rigid_body::is_sleeping(*scene.world, stack[1]) && rigid_body::is_sleeping(*scene.world, stack[2]) && rigid_body::is_sleeping(*scene.world, stack[3]));

    step_world_checking_events(ctx, *scene.world);

    // the sphere's contact wakes the top box; the contacts it slept with wake the box below, until the bottom box's floor
    // contact wakes nothing
    add_body(scene, sphere::create({.radius = 0.4f}), MotionType::DYNAMIC, {0.0f, 5.0f, 0.0f});
    for (uint32_t i = 0; i < 120 && rigid_body::is_sleeping(*scene.world, stack[3]); i++) step_world_checking_events(ctx, *scene.world);

    // the contact that woke the top box brought the contacts below it in the same step, down to the floor
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, stack[3]));
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, stack[0]) && !rigid_body::is_sleeping(*scene.world, stack[1]) && !rigid_body::is_sleeping(*scene.world, stack[2]));
    release_world_scene(scene);
}

// sleeping

void test_update_weight_hanging_from_static_anchor_stays_asleep(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    BodyId anchor = add_body(scene, sphere::create({.radius = 0.1f}), MotionType::STATIC, {0.0f, 10.0f, 0.0f});
    BodyId weight = add_body(scene, sphere::create({.radius = 0.5f}), MotionType::DYNAMIC, {0.0f, 7.0f, 0.0f});
    distance_constraint::create(*scene.world, weight, anchor,
                                {.point_a = vec3f::make(0.0f, 7.0f, 0.0f), .point_b = vec3f::make(0.0f, 10.0f, 0.0f)});

    bool slept = false;
    for (uint32_t i = 0; i < 300 && !slept; i++) {
        step_world(*scene.world);
        slept = rigid_body::is_sleeping(*scene.world, weight);
    }
    CHECK(ctx, slept);

    // the static anchor is never active, so nothing wakes the weight again
    for (uint32_t i = 0; i < 120; i++) step_world(*scene.world);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, weight));
    CHECK(ctx, vec3f::length(rigid_body::get_linear_velocity(*scene.world, weight)) == 0.0f);
    release_world_scene(scene);
}

void test_update_determinism_two_worlds_bit_identical(TestCtx &ctx) {
    WorldScene scene_a = build_pile(ctx);
    for (uint32_t i = 0; i < 200; i++) step_world(*scene_a.world);
    // the second world lives alongside the first, so its bodies are at other addresses; nothing may depend on them
    WorldScene scene_b = {};
    {
        WorldSettings settings = make_world_test_settings(scene_b.moving, scene_b.not_moving);
        scene_b.world = world::create(settings);
        step_events(*scene_b.world);
        WorldScene &scene = scene_b;
        add_floor(scene);
        for (uint32_t i = 0; i < 12; i++) {
            const float offset_x = 0.07f * (float)(i % 3) - 0.05f;
            const float offset_z = 0.03f * (float)(i % 4) - 0.04f;
            const Float3 position = {offset_x, 0.6f + 1.1f * (float)i, offset_z};
            Shape *shape;
            if (i % 3 == 0) shape = box::create({.half_extents = vec3f::splat(0.5f)});
            else if (i % 3 == 1) shape = sphere::create({.radius = 0.45f});
            else shape = capsule::create({.half_height_of_cylinder = 0.3f, .radius = 0.3f});
            RigidBodySettings settings_body = body_settings(shape, scene.moving, MotionType::DYNAMIC, position);
            settings_body.quaternion = axis_angle(vec3f::axis_z(), 0.1f * (float)i);
            rigid_body::create(*scene.world, settings_body);
        }
    }
    for (uint32_t i = 0; i < 200; i++) step_world(*scene_b.world);

    const Bodies &bodies_a = scene_a.world->bodies;
    const Bodies &bodies_b = scene_b.world->bodies;
    CHECK(ctx, bodies_a.pool.length == bodies_b.pool.length && bodies_a.pool.length == 13);
    bool identical = true;
    bool any_moved = false;
    for (uint32_t i = 0; i < bodies_a.pool.length; i++) {
        const RigidBody &a = *bodies_a.pool[i];
        const RigidBody &b = *bodies_b.pool[i];
        const BodySim &sim_a = bodies::sim(bodies_a, a);
        const BodySim &sim_b = bodies::sim(bodies_b, b);
        const Vec3f velocity_a = bodies::linear_velocity(bodies_a, a);
        const Vec3f velocity_b = bodies::linear_velocity(bodies_b, b);
        identical = identical && bits_equal(&sim_a.position, &sim_b.position, sizeof(Float3)) &&
                    bits_equal(&sim_a.quaternion, &sim_b.quaternion, sizeof(Float4)) &&
                    bits_equal(&velocity_a, &velocity_b, sizeof(Float3));
        any_moved = any_moved || vec3f::y(sim_a.position) < 0.6f + 1.1f * (float)(i - 1) - 0.5f;
    }
    CHECK(ctx, identical);
    // the pile actually fell and collided
    CHECK(ctx, any_moved);
    CHECK(ctx, vec3f::y(bodies::sim(bodies_a, *bodies_a.pool[12]).position) < 10.0f);
    release_world_scene(scene_a);
    release_world_scene(scene_b);
}

namespace {

/** the body is on the active list, or the recorder heard it leave since it was last flushed */
bool listed(const World &world, const BodyActivationRecorder &recorder, BodyId body) {
    if (rigid_body::is_active(world, body)) return true;
    for (uint32_t i = 0; i < recorder.events.length; i++) {
        if (recorder.events[i].body_id == body && !recorder.events[i].activated) return true;
    }
    return false;
}

}  // namespace

void test_update_active_list_and_deactivations_name_the_bodies_that_moved(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    BodyActivationRecorder recorder;
    body_activation::init_recorder(recorder);
    world::set_body_activation_listener(*scene.world, &recorder.listener);
    BodyId floor = add_floor(scene);
    BodyId falling = add_unit_box(scene, {0.0f, 5.0f, 0.0f});
    BodyId sleeping_box = add_unit_box(scene, {4.0f, 0.5f, 0.0f});
    rigid_body::sleep(*scene.world, sleeping_box);
    BodyId kinematic = add_body(scene, box::create({.half_extents = vec3f::splat(0.5f)}), MotionType::KINEMATIC, {-4.0f, 3.0f, 0.0f});
    state_of(*scene.world, kinematic).linear_velocity = vec3f::make(1.0f, 0.0f, 0.0f);
    BodyId all[4] = {floor, falling, sleeping_box, kinematic};
    body_activation::flush(recorder, nullptr);

    Vec3f before[4];
    for (uint32_t i = 0; i < 4; i++) before[i] = rigid_body::get_position(*scene.world, all[i]);
    step_world(*scene.world);

    // a body whose pose changed is listed, and the listed are the two awake bodies
    CHECK(ctx, world::get_num_active_bodies(*scene.world) == 2 && recorder.events.length == 0);
    for (uint32_t i = 0; i < 4; i++) {
        const bool changed = !vec3f::exact_equals(before[i], rigid_body::get_position(*scene.world, all[i]));
        CHECK(ctx, changed == listed(*scene.world, recorder, all[i]));
    }

    // a step of 0 moves nothing
    for (uint32_t i = 0; i < 4; i++) before[i] = rigid_body::get_position(*scene.world, all[i]);
    step_world(*scene.world, 0.0f);
    for (uint32_t i = 0; i < 4; i++) CHECK(ctx, vec3f::exact_equals(before[i], rigid_body::get_position(*scene.world, all[i])));

    // the step a body falls asleep in names it; the steps after do not
    scene.world->settings.gravity_enabled = false;
    state_of(*scene.world, falling).linear_velocity = vec3f::zero();
    state_of(*scene.world, kinematic).linear_velocity = vec3f::zero();
    rigid_body::set_motion_type(*scene.world, kinematic, MotionType::STATIC, false);
    body_activation::flush(recorder, nullptr);
    bool slept_listed = false;
    for (uint32_t i = 0; i < 120 && !rigid_body::is_sleeping(*scene.world, falling); i++) {
        step_world(*scene.world);
        slept_listed = listed(*scene.world, recorder, falling);
        if (!rigid_body::is_sleeping(*scene.world, falling)) body_activation::flush(recorder, nullptr);
    }
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, falling) && slept_listed);
    body_activation::flush(recorder, nullptr);
    step_world(*scene.world);
    CHECK(ctx, world::get_num_active_bodies(*scene.world) == 0 && recorder.events.length == 0);
    world::set_body_activation_listener(*scene.world, nullptr);
    release_world_scene(scene);
}


namespace {

WorldScene make_single_layer_world() {
    dispatch::init();
    WorldSettings settings = world_settings::create();
    const uint32_t layer = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, layer, layer);
    WorldScene scene = {};
    scene.world = world::create(settings);
    step_events(*scene.world);
    scene.moving = layer;
    scene.not_moving = layer;
    return scene;
}

BodyId make_pair_box(WorldScene &scene, const Float3 &position, MotionType motion_type = MotionType::DYNAMIC, float gravity_factor = 1.0f) {
    RigidBodySettings settings = body_settings(box::create({.half_extents = vec3f::splat(0.5f)}), scene.moving, motion_type, position);
    if (motion_type == MotionType::DYNAMIC) settings.mass = 1.0f;
    settings.gravity_factor = gravity_factor;
    return rigid_body::create(*scene.world, settings);
}

}  // namespace

void test_update_removal_purge_then_steps(TestCtx &ctx) {
    WorldScene scene = make_single_layer_world();
    BodyId a = make_pair_box(scene, {0.0f, 0.0f, 0.0f});
    BodyId b = make_pair_box(scene, {0.4f, 0.0f, 0.0f});
    step_world(*scene.world);
    CHECK(ctx, scene.world->contacts.contact_count == 1);

    CHECK(ctx, rigid_body::remove(*scene.world, b));
    CHECK(ctx, scene.world->contacts.contact_count == 0);
    for (uint32_t i = 0; i < 5; i++) {
        step_world(*scene.world);
        CHECK(ctx, step_events(*scene.world).pairs.length == 0);
    }
    CHECK(ctx, bodies::is_valid(scene.world->bodies, a));
    release_world_scene(scene);
}

void test_update_hub_with_spokes_then_steps(TestCtx &ctx) {
    WorldScene scene = make_single_layer_world();
    Shape *spoke_shape = box::create({.half_extents = vec3f::splat(0.1f)});
    BodyId hub = make_pair_box(scene, {0.0f, 0.0f, 0.0f}, MotionType::DYNAMIC, 0.0f);
    BodyId spokes[4];
    const Float3 spoke_positions[4] = {{0.58f, 0.0f, 0.0f}, {-0.58f, 0.0f, 0.0f}, {0.0f, 0.58f, 0.0f}, {0.0f, -0.58f, 0.0f}};
    for (uint32_t i = 0; i < 4; i++) {
        RigidBodySettings settings = body_settings(spoke_shape, scene.moving, MotionType::DYNAMIC, spoke_positions[i]);
        settings.gravity_factor = 0.0f;
        spokes[i] = rigid_body::create(*scene.world, settings);
    }
    step_world(*scene.world);
    CHECK(ctx, scene.world->contacts.contact_count == 4);
    CHECK(ctx, step_events(*scene.world).pairs.length == 4);

    CHECK(ctx, rigid_body::remove(*scene.world, spokes[0]));
    CHECK(ctx, rigid_body::remove(*scene.world, spokes[1]));
    CHECK(ctx, scene.world->contacts.contact_count == 2);

    RigidBodySettings settings = body_settings(spoke_shape, scene.moving, MotionType::DYNAMIC, spoke_positions[0]);
    settings.gravity_factor = 0.0f;
    rigid_body::create(*scene.world, settings);
    for (uint32_t i = 0; i < 5; i++) {
        step_world(*scene.world);
        CHECK(ctx, scene.world->contacts.contact_count == 3);
    }
    CHECK(ctx, bodies::is_valid(scene.world->bodies, hub));
    release_world_scene(scene);
}

void test_update_determinism_stack_60_steps(TestCtx &ctx) {
    Float3 positions[2][4];
    for (uint32_t run = 0; run < 2; run++) {
        WorldScene scene = make_single_layer_world();
        make_pair_box(scene, {0.0f, -1.0f, 0.0f}, MotionType::STATIC);
        make_pair_box(scene, {0.0f, 0.2f, 0.0f});
        make_pair_box(scene, {0.05f, 1.4f, 0.03f});
        make_pair_box(scene, {-0.03f, 2.6f, 0.02f});
        for (uint32_t i = 0; i < 60; i++) step_world(*scene.world);
        for (uint32_t i = 0; i < 4; i++) vec3f::store(positions[run][i], bodies::sim(scene.world->bodies, *scene.world->bodies.pool[i]).position);
        release_world_scene(scene);
    }
    for (uint32_t i = 0; i < 4; i++) CHECK(ctx, bits_equal(&positions[0][i], &positions[1][i], sizeof(Float3)));
}

void test_update_bodies_drifting_within_fat_bounds_form_contact(TestCtx &ctx) {
    WorldScene scene = make_single_layer_world();
    // a 0.08 gap between faces: outside tight + speculative reach (0.07) at creation, inside fat + speculative (0.12)
    BodyId body_a = make_pair_box(scene, {-0.54f, 0.0f, 0.0f}, MotionType::DYNAMIC, 0.0f);
    BodyId body_b = make_pair_box(scene, {0.54f, 0.0f, 0.0f}, MotionType::DYNAMIC, 0.0f);
    // 0.5 m/s each closes the gap to speculative range in about 4 steps, under the 0.05 escape margin
    rigid_body::set_linear_velocity(*scene.world, body_a, vec3f::make(0.5f, 0.0f, 0.0f));
    rigid_body::set_linear_velocity(*scene.world, body_b, vec3f::make(-0.5f, 0.0f, 0.0f));
    for (uint32_t i = 0; i < 6; i++) step_world(*scene.world);
    CHECK(ctx, body_contact_count(*scene.world, body_a) > 0);
    CHECK(ctx, body_contact_count(*scene.world, body_b) > 0);
    release_world_scene(scene);
}

void test_update_prisms_with_many_sided_caps_rest_cap_to_cap(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    constexpr uint32_t SIDES = 48;
    Vec3f lower[2 * SIDES], upper[2 * SIDES];
    for (uint32_t i = 0; i < SIDES; i++) {
        const float a = 6.2831853f * (float)i / (float)SIDES;
        const float b = a + 3.14159265f / (float)SIDES;
        lower[2 * i] = vec3f::make(scalar::cos(a), -0.25f, scalar::sin(a));
        lower[2 * i + 1] = vec3f::make(scalar::cos(a), 0.25f, scalar::sin(a));
        upper[2 * i] = vec3f::make(scalar::cos(b), -0.25f, scalar::sin(b));
        upper[2 * i + 1] = vec3f::make(scalar::cos(b), 0.25f, scalar::sin(b));
    }
    ConvexHullShapeSettings lower_hull;
    lower_hull.positions = lower;
    lower_hull.num_positions = 2 * SIDES;
    ConvexHullShapeSettings upper_hull;
    upper_hull.positions = upper;
    upper_hull.num_positions = 2 * SIDES;
    add_body(scene, convex_hull::create(lower_hull), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    BodyId body = add_body(scene, convex_hull::create(upper_hull), MotionType::DYNAMIC, {0.0f, 0.5f, 0.0f});

    for (uint32_t i = 0; i < 60; i++) step_world(*scene.world);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_position(*scene.world, body)), 0.5f, 0.02f);
    release_world_scene(scene);
}
