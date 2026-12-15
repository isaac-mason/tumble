#include "tumble/physics/constraints/contact_constraints.h"
#include "physics/event_log.h"

#include "../contact_test_scene.h"
#include "tumble/math/scalar.h"
#include "tumble/physics/collision/narrowphase.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/shapes/triangle_mesh.h"
#include "tumble/physics/shapes/utils/triangle_mesh_builder.h"
#include "test_math.h"


namespace {

constexpr float SPHERE_RADIUS = 0.5f;

/** a 10 x 1 x 10 static slab with its top face at y = 0 */
BodyId add_ground(ContactScene &scene, const ContactBodySettings &settings = {}) {
    return add_contact_body(scene, box::create({.half_extents = vec3f::make(5.0f, 0.5f, 5.0f)}), MotionType::STATIC, {0.0f, -0.5f, 0.0f}, settings);
}

/** a sphere resting on y = 0, touching at the origin */
BodyId add_ball(ContactScene &scene, const ContactBodySettings &settings = {}, MotionType motion_type = MotionType::DYNAMIC) {
    return add_contact_body(scene, sphere::create({.radius = SPHERE_RADIUS}), motion_type, {0.0f, SPHERE_RADIUS, 0.0f}, settings);
}

ContactManifold ball_manifold() {
    const Float3 point = {0.0f, 0.0f, 0.0f};
    return touching_manifold(&point, 1, {0.0f, 1.0f, 0.0f});
}

/** the velocity of the ball's surface at its contact point (centre of mass - r up) */
Float3 ball_contact_velocity(const ContactScene &scene, BodyId ball) {
    Float3 out;
    return vec3f::store(out, rigid_body::get_velocity_at_point_com(*scene.world, ball, vec3f::make(0.0f, -SPHERE_RADIUS, 0.0f)));
}

float sum_normal_lambdas(const Manifold &constraint) {
    float sum = 0.0f;
    for (uint32_t i = 0; i < constraint.point_count; i++) sum += constraint.points[i].normal_impulse;
    return sum;
}

/** a unit box on the ground, its bottom face's corners touching y = 0 */
struct BoxOnGround {
    BodyId ground;
    BodyId box;
    ContactManifold manifold;
};

BoxOnGround make_box_on_ground(ContactScene &scene) {
    BoxOnGround out;
    out.ground = add_ground(scene);
    out.box = add_contact_body(scene, box::create({.half_extents = vec3f::splat(0.5f)}), MotionType::DYNAMIC, {0.0f, 0.5f, 0.0f});
    const Float3 corners[4] = {{-0.5f, 0.0f, -0.5f}, {0.5f, 0.0f, -0.5f}, {0.5f, 0.0f, 0.5f}, {-0.5f, 0.0f, 0.5f}};
    out.manifold = touching_manifold(corners, 4, {0.0f, 1.0f, 0.0f});
    return out;
}

ContactSettings default_contact_settings() {
    ContactSettings settings = ContactSettings();
    return settings;
}

alignas(ContactSettings) unsigned char next_settings[sizeof(ContactSettings)];
int32_t rejected_contact_index = -1;

void change_once(EventLog &log, const ContactEvent &, ContactSettings &settings) {
    __builtin_memcpy(&settings, next_settings, sizeof(ContactSettings));
    log.change_contact = nullptr;
}

/** the next contact the scene adds or keeps is built from `settings` */
void change_next(ContactScene &scene, const ContactSettings &settings) {
    __builtin_memcpy(next_settings, &settings, sizeof(ContactSettings));
    step_events(*scene.world).change_contact = change_once;
}

bool reject_once(EventLog &log, const ContactEvent &contact) {
    rejected_contact_index = contact.contact_index;
    log.reject_contact = nullptr;
    return true;
}

/** the next contact the scene adds or keeps is rejected */
void reject_next(ContactScene &scene) { step_events(*scene.world).reject_contact = reject_once; }

}  // namespace

void test_contact_constraints_box_resting_removes_approach_and_warm_starts(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BoxOnGround scenario = make_box_on_ground(scene);
    const BodyId box = scenario.box;
    const float mass = 1.0f / rigid_body::get_inverse_mass(*scene.world, box);
    CHECK_NEAR(ctx, mass, 1000.0f, 1e-2f);

    // step 1: the box comes down at 1 m/s onto the ground
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, box)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    CHECK(ctx, add_contact(scene, scenario.ground, box, scenario.manifold));
    CHECK(ctx, scene.world->contact_constraints.rows.length == 1);
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 1 && step_events(*scene.world).contacts_persisted.length == 0);

    // the ground was made first, so it is a and the normal points from it to the box
    const Contacts::Contact &contact = contact_constraints::contact_of(scene.world->contact_constraints, scene.world->contacts, 0);
    const Manifold &constraint = contact_constraints::manifold_of(scene.world->contact_constraints, scene.world->contacts, 0);
    CHECK(ctx, contact.body_index[0] == (int32_t)bodies::get(scene.world->bodies, scenario.ground)->index && contact.body_index[1] == (int32_t)bodies::get(scene.world->bodies, box)->index);
    CHECK(ctx, constraint.point_count == 4);
    CHECK_NEAR(ctx, vec3f::length(vec3f::load(constraint.normal)), 1.0f, 1e-6f);

    solve_contact_velocities(scene, 10);

    // the approach is gone, the box neither bounces nor turns, and the impulse is the momentum it had
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, box)), 0.0f, 1e-3f);
    CHECK_NEAR(ctx, vec3f::length(rigid_body::get_angular_velocity(*scene.world, box)), 0.0f, 1e-3f);
    CHECK_NEAR(ctx, sum_normal_lambdas(constraint), mass * 1.0f, 1.0f);
    // four coplanar points over-determine the three dofs, so the split between them is the solver's, but it carries
    // no moment about the box's centre
    float moment_x = 0.0f;
    float moment_z = 0.0f;
    for (uint32_t i = 0; i < 4; i++) {
        const ContactPoint &point = constraint.points[i];
        CHECK(ctx, point.normal_impulse >= 0.0f);
        const Vec3f position_b = contact_constraints::world_point_b(contact, point, scene.world->bodies);
        moment_x += point.normal_impulse * vec3f::z(position_b);
        moment_z += point.normal_impulse * vec3f::x(position_b);
    }
    CHECK_NEAR(ctx, moment_x, 0.0f, 1.0f);
    CHECK_NEAR(ctx, moment_z, 0.0f, 1.0f);
    const float lambda_step_1 = sum_normal_lambdas(constraint);

    // step 2: the same approach again; the stored impulses carry over and warm start alone stops the box
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, box)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, box)).angular_velocity = vec3f::zero();
    CHECK(ctx, add_contact(scene, scenario.ground, box, scenario.manifold));
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 0 && step_events(*scene.world).contacts_persisted.length == 1);
    CHECK_NEAR(ctx, sum_normal_lambdas(contact_constraints::manifold_of(scene.world->contact_constraints, scene.world->contacts, 0)), lambda_step_1, 1e-3f);

    begin_contact_solve(scene);
    warm_start_contacts(scene);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, box)), 0.0f, 1e-3f);
    solve_contacts(scene, 1);
    end_contact_solve(scene);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, box)), 0.0f, 1e-3f);
    CHECK_NEAR(ctx, vec3f::length(rigid_body::get_angular_velocity(*scene.world, box)), 0.0f, 1e-3f);
    CHECK_NEAR(ctx, sum_normal_lambdas(contact_constraints::manifold_of(scene.world->contact_constraints, scene.world->contacts, 0)), lambda_step_1, 1.0f);

    release_contact_scene(scene);
}

void test_contact_constraints_event_carries_the_manifold(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BoxOnGround scenario = make_box_on_ground(scene);
    scenario.manifold.penetration_depth = 0.01f;
    for (uint32_t i = 0; i < scenario.manifold.num_contact_points; i++) {
        scenario.manifold.relative_contact_points_on_b[i] = vec3f::subtract(scenario.manifold.relative_contact_points_on_b[i], vec3f::make(0.0f, 0.01f, 0.0f));
    }
    // the event's materials are the shapes', looked up by the manifold's sub shape ids
    rigid_body::get_shape(*scene.world, scenario.ground)->material_id = 3;
    rigid_body::get_shape(*scene.world, scenario.box)->material_id = 7;

    // handed over in b, a order: the event still puts the lower id first, with the manifold swapped to match
    begin_contact_step(scene);
    ContactManifold reversed = scenario.manifold;
    manifold::swap_shapes(reversed);
    CHECK(ctx, add_contact(scene, scenario.box, scenario.ground, reversed));

    CHECK(ctx, step_events(*scene.world).contacts_added.length == 1);
    const ContactEvent &event = step_events(*scene.world).contacts_added[0];
    CHECK(ctx, event.body_id_a == scenario.ground && event.body_id_b == scenario.box);
    CHECK(ctx, event.body_index_a == bodies::get(scene.world->bodies, scenario.ground)->index && event.body_index_b == bodies::get(scene.world->bodies, scenario.box)->index);
    CHECK(ctx, event.material_id_a == 3 && event.material_id_b == 7);
    CHECK_NEAR(ctx, vec3f::y(event.normal), 1.0f, 1e-6f);
    CHECK_NEAR(ctx, event.penetration, 0.01f, 1e-7f);
    CHECK(ctx, event.num_points == 4);
    for (uint32_t i = 0; i < 4; i++) {
        CHECK(ctx, vec3f::exact_equals(event.points_a[i], scenario.manifold.relative_contact_points_on_a[i]));
        CHECK(ctx, vec3f::exact_equals(event.points_b[i], scenario.manifold.relative_contact_points_on_b[i]));
    }
    CHECK(ctx, event.contact_index == (int32_t)scene.world->contact_constraints.rows[0].contact_index);

    release_contact_scene(scene);
}

void test_contact_constraints_restitution_bounces_less_gravity(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene);
    const BodyId ball = add_ball(scene, {.restitution = 0.5f});

    // restitution combines by max: 0.5, of the approach speed the contact was made with
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -5.0f, 0.0f);
    CHECK(ctx, add_contact(scene, ground, ball, ball_manifold()));
    CHECK_NEAR(ctx, scene.world->contact_constraints.rows[0].restitution, 0.5f, 1e-7f);
    solve_contact_velocities(scene, 10);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball)), 0.5f * 5.0f, 1e-4f);
    CHECK_NEAR(ctx, contact_constraints::manifold_of(scene.world->contact_constraints, scene.world->contacts, 0).points[0].normal_impulse,
               rigid_body::get_mass(*scene.world, ball) * (5.0f + 0.5f * 5.0f), 0.1f);

    // below min_velocity_for_restitution (1 m/s) there is no bounce
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -0.5f, 0.0f);
    CHECK(ctx, add_contact(scene, ground, ball, ball_manifold()));
    solve_contact_velocities(scene, 10);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball)), 0.0f, 1e-5f);

    release_contact_scene(scene);
}

void test_contact_constraints_restitution_only_changes_eligible_lanes(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene);
    const float speeds[] = {1.0f, 0.5f, 5.0f, 5.0f};
    BodyId balls[4];
    begin_contact_step(scene);
    for (uint32_t i = 0; i < 4; i++) {
        balls[i] = add_ball(scene, {.restitution = i == 2 ? 0.0f : 0.5f});
        bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, balls[i])).linear_velocity = vec3f::make(0, -speeds[i], 0);
        ContactManifold patch = ball_manifold();
        if (i == 3) patch.relative_contact_points_on_b[0] = vec3f::make(0, 0.01f, 0);
        CHECK(ctx, add_contact(scene, ground, balls[i], patch));
    }
    begin_contact_solve(scene);
    CHECK(ctx, scene.solver.batches.length == 1);
    push_contacts(scene, 1000.0f);
    for (BodyId ball : balls) {
        bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(2, -0.25f, 0);
    }
    contact_solver::apply_restitution(scene.solver, 0, scene.solver.batches.length, 1.0f);
    for (uint32_t i = 0; i < 4; i++) {
        const Vec3f v = rigid_body::get_linear_velocity(*scene.world, balls[i]);
        CHECK_NEAR(ctx, vec3f::x(v), 2.0f, 1e-6f);
        CHECK_NEAR(ctx, vec3f::y(v), i == 0 ? 0.5f : -0.25f, 1e-6f);
    }
    end_contact_solve(scene);
    release_contact_scene(scene);
}

void test_contact_constraints_speculative_contact_allows_closing_the_gap(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene);
    const BodyId ball = add_ball(scene);

    // 1 cm apart: the ball may close the gap this step (0.01 / dt = 0.6 m/s) but no faster
    ContactManifold gap = manifold::create();
    gap.num_contact_points = 1;
    gap.world_space_normal = vec3f::make(0.0f, 1.0f, 0.0f);
    gap.relative_contact_points_on_a[0] = vec3f::make(0.0f, 0.0f, 0.0f);
    gap.relative_contact_points_on_b[0] = vec3f::make(0.0f, 0.01f, 0.0f);

    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -0.4f, 0.0f);
    CHECK(ctx, add_contact(scene, ground, ball, gap));
    solve_contact_velocities(scene, 10);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball)), -0.4f, 1e-6f);

    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -2.0f, 0.0f);
    CHECK(ctx, add_contact(scene, ground, ball, gap));
    solve_contact_velocities(scene, 10);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball)), -0.01f / CONTACT_SCENE_DELTA_TIME, 1e-4f);

    release_contact_scene(scene);
}

void test_contact_constraints_friction_slides_at_the_cone(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene, {.friction = 0.5f});
    const BodyId ball = add_ball(scene, {.friction = 0.5f});

    // mu = sqrt(0.5 * 0.5). stopping the slip would take 2 m/s / (1/m + r^2/I) = 4/7 m, more than mu * (normal impulse
    // m * 1 m/s), so the ball slides and friction takes exactly mu * 1 m/s off its centre
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(2.0f, -1.0f, 0.0f);
    CHECK(ctx, add_contact(scene, ground, ball, ball_manifold()));
    CHECK_NEAR(ctx, scene.world->contact_constraints.rows[0].friction, 0.5f, 1e-6f);
    solve_contact_velocities(scene, 10);

    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball)), 0.0f, 1e-5f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, ball)), 1.5f, 1e-4f);
    CHECK_NEAR(ctx, vec3f::z(rigid_body::get_linear_velocity(*scene.world, ball)), 0.0f, 1e-6f);
    // the friction torque spins it up: dw = (r x J) / I, r = (0, -0.5, 0), J = (-0.5 m, 0, 0), I = 2/5 m r^2
    CHECK_NEAR(ctx, vec3f::z(rigid_body::get_angular_velocity(*scene.world, ball)), -(0.5f * 0.5f) / (0.4f * 0.25f), 1e-3f);

    release_contact_scene(scene);
}

void test_contact_constraints_friction_sticks_inside_the_cone(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene, {.friction = 1.0f});
    const BodyId ball = add_ball(scene, {.friction = 1.0f});

    // mu = 1 covers the 4/7 m it takes, so the contact point stops: v = 2 - 4/7 and the ball rolls
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(2.0f, -1.0f, 0.0f);
    CHECK(ctx, add_contact(scene, ground, ball, ball_manifold()));
    solve_contact_velocities(scene, 10);

    CHECK_NEAR(ctx, vec3f::length(vec3f::load(ball_contact_velocity(scene, ball))), 0.0f, 1e-4f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, ball)), 10.0f / 7.0f, 1e-4f);

    release_contact_scene(scene);
}

void test_contact_constraints_sensor_reports_without_impulse(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene);
    const BodyId ball = add_ball(scene, {.sensor = true});

    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    CHECK(ctx, !add_contact(scene, ground, ball, ball_manifold()));
    CHECK(ctx, scene.world->contact_constraints.rows.length == 0);
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 1);
    CHECK(ctx, step_events(*scene.world).contacts_added[0].body_id_b == ball);
    solve_contact_velocities(scene, 10);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball)), -1.0f, 0.0f);

    // the contact is cached with no impulse, so the next step reports it persisted
    Manifold &contact = manifold_of(*scene.world, step_events(*scene.world).contacts_added[0]);
    CHECK(ctx, contact.point_count == 1 && contact.points[0].normal_impulse == 0.0f);
    begin_contact_step(scene);
    CHECK(ctx, !add_contact(scene, ground, ball, ball_manifold()));
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 0 && step_events(*scene.world).contacts_persisted.length == 1);

    release_contact_scene(scene);
}

void test_contact_constraints_kinematic_pushes_dynamic(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId platform =
        add_contact_body(scene, box::create({.half_extents = vec3f::make(5.0f, 0.5f, 5.0f)}), MotionType::KINEMATIC, {0.0f, -0.5f, 0.0f});
    const BodyId ball = add_ball(scene);

    // a kinematic and a static pair makes no constraint; a kinematic rising under a ball carries it up
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, platform)).linear_velocity = vec3f::make(0.0f, 1.0f, 0.0f);
    CHECK(ctx, add_contact(scene, platform, ball, ball_manifold()));
    solve_contact_velocities(scene, 10);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball)), 1.0f, 1e-5f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, platform)), 1.0f, 0.0f);

    const BodyId wall = add_contact_body(scene, box::create({.half_extents = vec3f::splat(1.0f)}), MotionType::STATIC, {0.0f, 0.0f, 4.0f});
    begin_contact_step(scene);
    CHECK(ctx, !add_contact(scene, platform, wall, ball_manifold()));
    CHECK(ctx, scene.world->contact_constraints.rows.length == 0 && step_events(*scene.world).contacts_added.length == 1);

    release_contact_scene(scene);
}

void test_contact_constraints_soft_solve_pushes_out_no_faster_than_the_cap(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene);
    const BodyId ball = add_ball(scene);
    const WorldSettings::Solver &solver = scene.world->settings.solver;
    const float substep_time = CONTACT_SCENE_DELTA_TIME / (float)solver.substeps;
    const Softness soft = softness::make(solver.contact_hertz, solver.contact_damping_ratio, substep_time);

    ContactManifold sunk = manifold::create();
    sunk.num_contact_points = 1;
    sunk.world_space_normal = vec3f::make(0.0f, 1.0f, 0.0f);
    sunk.penetration_depth = 0.1f;
    sunk.relative_contact_points_on_a[0] = vec3f::make(0.0f, 0.0f, 0.0f);
    sunk.relative_contact_points_on_b[0] = vec3f::make(0.0f, -0.1f, 0.0f);

    begin_contact_step(scene);
    CHECK(ctx, add_contact(scene, ground, ball, sunk));
    begin_contact_solve(scene, soft);
    push_contacts(scene, 1.0f / substep_time);
    end_contact_solve(scene);
    const float push = vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball));
    CHECK(ctx, push > 0.0f && push <= solver.contact_push_max_velocity + 1e-4f);

    // a speculative gap with nothing approaching takes no impulse
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::zero();
    sunk.penetration_depth = -0.01f;
    sunk.relative_contact_points_on_b[0] = vec3f::make(0.0f, 0.01f, 0.0f);
    const uint32_t other_feature = 1;
    CHECK(ctx, add_contact(scene, ground, ball, sunk, &other_feature));
    begin_contact_solve(scene, soft);
    push_contacts(scene, 1.0f / substep_time);
    end_contact_solve(scene);
    CHECK(ctx, vec3f::exact_equals(rigid_body::get_linear_velocity(*scene.world, ball), vec3f::zero()));

    release_contact_scene(scene);
}

void test_contact_constraints_from_cache_carries_the_manifold(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BoxOnGround scenario = make_box_on_ground(scene);
    const BodyId box = scenario.box;

    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, box)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    CHECK(ctx, add_contact(scene, scenario.ground, box, scenario.manifold));
    solve_contact_velocities(scene, 10);
    const float lambda_step_1 = sum_normal_lambdas(contact_constraints::manifold_of(scene.world->contact_constraints, scene.world->contacts, 0));
    const int32_t contact_index = (int32_t)scene.world->contact_constraints.rows[0].contact_index;

    // the pair barely moved: the cached manifold builds the constraint, warm started, with no narrowphase
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, box)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, box)).angular_velocity = vec3f::zero();
    CHECK(ctx, add_contact_from_cache(scene, contact_index));
    CHECK(ctx, first_manifold(*scene.world, (uint32_t)contact_index).last_processed_frame == scene.world->contacts.frame_stamp);
    CHECK(ctx, step_events(*scene.world).contacts_persisted.length == 1 && step_events(*scene.world).contacts_added.length == 0);
    const ContactEvent &event = step_events(*scene.world).contacts_persisted[0];
    CHECK(ctx, event.num_points == 4 && event.material_id_a == -1 && event.material_id_b == -1);
    CHECK_NEAR(ctx, vec3f::y(event.normal), 1.0f, 1e-6f);
    CHECK_NEAR(ctx, event.penetration, 0.0f, 1e-6f);
    for (uint32_t i = 0; i < 4; i++) {
        CHECK_NEAR(ctx, vec3f::distance(event.points_a[i], scenario.manifold.relative_contact_points_on_a[i]), 0.0f, 1e-6f);
    }
    CHECK_NEAR(ctx, sum_normal_lambdas(contact_constraints::manifold_of(scene.world->contact_constraints, scene.world->contacts, 0)), lambda_step_1, 1e-3f);

    begin_contact_solve(scene);
    warm_start_contacts(scene);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, box)), 0.0f, 1e-3f);
    end_contact_solve(scene);

    release_contact_scene(scene);
}

void test_contact_constraints_cached_contact_begins_on_first_acceptance(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BoxOnGround pair = make_box_on_ground(scene);
    World &world = *scene.world;
    begin_contact_step(scene);
    reject_next(scene);
    CHECK(ctx, !add_contact(scene, pair.ground, pair.box, pair.manifold));
    const int32_t index = rejected_contact_index;
    begin_contact_step(scene);
    CHECK(ctx, add_contact_from_cache(scene, index));
    CHECK(ctx, step_events(world).contacts_added.length == 1 && step_events(world).contacts_persisted.length == 0);

    begin_contact_step(scene);
    reject_next(scene);
    CHECK(ctx, !add_contact_from_cache(scene, index));
    begin_contact_step(scene);
    CHECK(ctx, add_contact_from_cache(scene, index));
    CHECK(ctx, step_events(world).contacts_added.length == 0 && step_events(world).contacts_persisted.length == 1);
    release_contact_scene(scene);
}

void test_contact_constraints_from_cache_keeps_the_materials(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();

    // a quad of two triangles with their own materials; the first (0, 2, 1) covers x > z
    const float positions[12] = {-10, 0, -10, 10, 0, -10, 10, 0, 10, -10, 0, 10};
    const uint32_t indices[6] = {0, 2, 1, 0, 3, 2};
    const int32_t materials[2] = {5, 9};
    const BodyId floor = add_contact_body(
        scene, triangle_mesh::create({.positions = positions, .num_positions = 4, .indices = indices, .num_indices = 6, .material_ids = materials}),
        MotionType::STATIC, {0, 0, 0}, {.friction = 0.8f});

    // resting in the middle of the first triangle, away from the shared diagonal
    const BodyId ball = add_contact_body(scene, sphere::create({.radius = SPHERE_RADIUS, .material_id = 3}), MotionType::DYNAMIC,
                                       {5.0f, SPHERE_RADIUS - 0.01f, -3.0f}, {.friction = 0.2f});

    // the narrowphase's manifold: the ball as a against the floor, from the collision's one hit
    CollideShapeCollector collector = collide_shape::create_collector(CollectorKind::ALL);
    const SubShapeIdBuilder no_sub_shape = {sub_shape::EMPTY_SUB_SHAPE_ID, 0};
    const Transform ball_pose = transform::make(rigid_body::get_position(*scene.world, ball), rigid_body::get_quaternion(*scene.world, ball));
    const Transform floor_pose = transform::make(rigid_body::get_position(*scene.world, floor), rigid_body::get_quaternion(*scene.world, floor));
    narrowphase::collide_shape_vs_shape(collector, collide_shape::default_settings(), rigid_body::get_shape(*scene.world, ball), no_sub_shape, ball_pose, rigid_body::get_shape(*scene.world, floor),
                                        no_sub_shape, floor_pose);
    CHECK(ctx, collector.hits.length == 1);
    if (collector.hits.length != 1) {
        release_contact_scene(scene);
        return;
    }
    const CollideShapeHit &hit = collector.hits[0];
    CHECK(ctx, shapes::get_shape_material(rigid_body::get_shape(*scene.world, ball), hit.sub_shape_id_a) == 3 && shapes::get_shape_material(rigid_body::get_shape(*scene.world, floor), hit.sub_shape_id_b) == 5);
    Float3 hit_point_a;
    vec3f::store(hit_point_a, hit.point_a);
    ContactManifold contact_manifold = touching_manifold(&hit_point_a, 1, {0.0f, -1.0f, 0.0f}, hit.penetration);
    contact_manifold.relative_contact_points_on_b[0] = hit.point_b;
    contact_manifold.world_space_normal = vec3f::normalize(hit.penetration_axis);
    contact_manifold.sub_shape_id_a = hit.sub_shape_id_a;
    contact_manifold.sub_shape_id_b = hit.sub_shape_id_b;

    begin_contact_step(scene);
    CHECK(ctx, add_contact(scene, ball, floor, contact_manifold));
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 1 && scene.world->contact_constraints.rows.length == 1);
    const ContactEvent added = step_events(*scene.world).contacts_added[0];
    const float added_friction = scene.world->contact_constraints.rows[0].friction;
    // body a is the floor (the lower id)
    CHECK(ctx, added.body_id_a == floor && added.material_id_a == 5 && added.material_id_b == 3);
    CHECK_NEAR(ctx, scene.world->contact_constraints.rows[0].friction, scalar::sqrt(0.8f * 0.2f), 1e-6f);
    const int32_t contact_index = (int32_t)scene.world->contact_constraints.rows[0].contact_index;

    // persisted through the cache, which keeps no materials: the same materials and friction as when first built
    for (uint32_t step = 0; step < 3; step++) {
        begin_contact_step(scene);
        CHECK(ctx, add_contact_from_cache(scene, contact_index));
        CHECK(ctx, step_events(*scene.world).contacts_persisted.length == 1 && scene.world->contact_constraints.rows.length == 1);
        const ContactEvent &persisted = step_events(*scene.world).contacts_persisted[0];
        CHECK(ctx, persisted.sub_shape_id_a == added.sub_shape_id_a && persisted.sub_shape_id_b == added.sub_shape_id_b);
        CHECK(ctx, persisted.material_id_a == added.material_id_a && persisted.material_id_b == added.material_id_b);
        CHECK(ctx, scene.world->contact_constraints.rows[0].friction == added_friction);
    }

    release_contact_scene(scene);
}

void test_contact_constraints_change_conveyor(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId belt = add_ground(scene);
    const BodyId ball = add_ball(scene);

    // frictionless by its materials; the listener turns friction on and moves the belt's surface at 2 m/s along +x.
    // the relative surface velocity is body 2's surface relative to body 1's, so the belt (a) moving gives -2
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    ContactSettings settings = default_contact_settings();
    settings.combined_friction = 1.0f;
    settings.relative_linear_surface_velocity = vec3f::make(-2.0f, 0.0f, 0.0f);
    change_next(scene, settings);
    CHECK(ctx, add_contact(scene, belt, ball, ball_manifold()));
    CHECK(ctx, scene.world->contact_constraints.rows.length == 1);
    CHECK_NEAR(ctx, scene.world->contact_constraints.rows[0].friction, 1.0f, 0.0f);
    CHECK_NEAR(ctx, scene.world->contact_constraints.rows[0].relative_linear_surface_velocity.x, -2.0f, 0.0f);

    // the ball's contact point is carried along with the belt (it sticks: 4/7 m of the m friction allows)
    solve_contact_velocities(scene, 10);
    const Float3 contact_velocity = ball_contact_velocity(scene, ball);
    CHECK_NEAR(ctx, contact_velocity.x, 2.0f, 1e-4f);
    CHECK_NEAR(ctx, contact_velocity.z, 0.0f, 1e-5f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball)), 0.0f, 1e-5f);
    CHECK_NEAR(ctx, vec3f::x(rigid_body::get_linear_velocity(*scene.world, ball)), 2.0f * 2.0f / 7.0f, 1e-4f);

    release_contact_scene(scene);
}

void test_contact_constraints_change_restitution_and_mass_scale(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene);
    const BodyId ball = add_ball(scene);

    // no restitution by its materials; the listener asks for 0.5 and the normal bias bounces
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -5.0f, 0.0f);
    ContactSettings settings = default_contact_settings();
    settings.combined_restitution = 0.5f;
    change_next(scene, settings);
    CHECK(ctx, add_contact(scene, ground, ball, ball_manifold()));
    solve_contact_velocities(scene, 10);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball)), 0.5f * 5.0f, 1e-4f);

    // half the inverse mass: the ball counts double, so stopping it takes twice the impulse
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    settings = default_contact_settings();
    settings.inv_mass_scale_2 = 0.5f;
    change_next(scene, settings);
    CHECK(ctx, add_contact(scene, ground, ball, ball_manifold()));
    CHECK_NEAR(ctx, scene.world->contact_constraints.rows[0].inv_mass_b, 0.5f * rigid_body::get_inverse_mass(*scene.world, ball), 1e-12f);
    solve_contact_velocities(scene, 10);
    CHECK_NEAR(ctx, contact_constraints::manifold_of(scene.world->contact_constraints, scene.world->contacts, 0).points[0].normal_impulse, 2.0f * rigid_body::get_mass(*scene.world, ball), 0.05f);

    // an inverse mass scale of 0 on the only dynamic body leaves no constraint
    begin_contact_step(scene);
    settings = default_contact_settings();
    settings.inv_mass_scale_2 = 0.0f;
    change_next(scene, settings);
    CHECK(ctx, !add_contact(scene, ground, ball, ball_manifold()));
    CHECK(ctx, scene.world->contact_constraints.rows.length == 0);

    release_contact_scene(scene);
}

void test_contact_constraints_reject_drops_and_zeroes_the_cache(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene);
    const BodyId ball = add_ball(scene);
    const BodyId other = add_contact_body(scene, sphere::create({.radius = SPHERE_RADIUS}), MotionType::DYNAMIC, {3.0f, SPHERE_RADIUS, 0.0f});
    const Float3 other_point = {3.0f, 0.0f, 0.0f};
    const ContactManifold other_manifold = touching_manifold(&other_point, 1, {0.0f, 1.0f, 0.0f});

    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    CHECK(ctx, add_contact(scene, ground, ball, ball_manifold()));
    const int32_t ball_contact_index = (int32_t)scene.world->contact_constraints.rows[0].contact_index;
    solve_contact_velocities(scene, 10);
    CHECK(ctx, first_manifold(*scene.world, (uint32_t)ball_contact_index).points[0].normal_impulse > 0.0f);

    // persisted with last step's impulse, plus a second contact; the listener rejects the first
    begin_contact_step(scene);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, other)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    reject_next(scene);
    CHECK(ctx, !add_contact(scene, ground, ball, ball_manifold()));
    CHECK(ctx, add_contact(scene, ground, other, other_manifold));
    CHECK(ctx, step_events(*scene.world).contacts_persisted.length == 0 && step_events(*scene.world).contacts_added.length == 1);
    CHECK(ctx, rejected_contact_index == ball_contact_index);
    Manifold &rejected = first_manifold(*scene.world, (uint32_t)rejected_contact_index);

    // the other ball's contact was added, untouched. the ball's, rejected, makes no constraint and caches no impulse
    CHECK(ctx, scene.world->contact_constraints.rows.length == 1);
    CHECK(ctx, (int32_t)scene.world->contact_constraints.rows[0].contact_index != rejected_contact_index);
    CHECK(ctx, rejected.points[0].normal_impulse == 0.0f && rejected.friction_impulse_1 == 0.0f && rejected.friction_impulse_2 == 0.0f &&
                   rejected.twist_impulse == 0.0f);

    // nothing holds the rejected ball up
    solve_contact_velocities(scene, 10);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball)), -1.0f, 0.0f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, other)), 0.0f, 1e-5f);

    // changed to a sensor, it drops the constraint likewise
    begin_contact_step(scene);
    ContactSettings sensor = default_contact_settings();
    sensor.is_sensor = true;
    change_next(scene, sensor);
    CHECK(ctx, !add_contact(scene, ground, other, other_manifold));
    CHECK(ctx, scene.world->contact_constraints.rows.length == 0);

    release_contact_scene(scene);
}

void test_contact_constraints_dynamic_body_without_mass_makes_a_constraint(TestCtx &ctx) {
    // whether to make a constraint goes by the motion type and the inverse mass scale, not the inverse mass: a dynamic
    // body whose translation is locked (inverse mass 0) still turns against the ground
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene);
    const BodyId ball = add_ball(scene);
    bodies::sim(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).motion.inv_mass = 0.0f;

    begin_contact_step(scene);
    CHECK(ctx, add_contact(scene, ground, ball, ball_manifold()));
    CHECK(ctx, scene.world->contact_constraints.rows.length == 1);

    // and a change that scales the dynamic body's inverse mass to 0 makes none
    begin_contact_step(scene);
    ContactSettings no_mass = default_contact_settings();
    no_mass.inv_mass_scale_2 = 0.0f;
    change_next(scene, no_mass);
    CHECK(ctx, !add_contact(scene, ground, ball, ball_manifold()));
    CHECK(ctx, scene.world->contact_constraints.rows.length == 0);

    release_contact_scene(scene);
}

void test_contact_combine_materials(TestCtx &ctx) {
    // a side whose material id the table holds takes the table's values; -1 or an id past the end takes its body's
    RigidBody body_a = {};
    RigidBody body_b = {};
    body_a.friction = 0.2f;
    body_a.restitution = 0.0f;
    body_a.friction_combine_mode = MaterialCombineMode::GEOMETRIC_MEAN;
    body_a.restitution_combine_mode = MaterialCombineMode::MAX;
    body_b = body_a;
    body_b.friction = 0.8f;

    ContactConstraints table = contact_constraints::create();
    ContactSettings settings = ContactSettings();
    contact_constraints::combine_materials(settings, table, body_a, 3, body_b, -1);
    CHECK_NEAR(ctx, settings.combined_friction, scalar::sqrt(0.2f * 0.8f), 1e-6f);
    CHECK(ctx, settings.combined_restitution == 0.0f);

    table.materials.push({0.0f, 0.0f});
    table.materials.push({0.0f, 0.0f});
    table.materials.push({0.0f, 0.0f});
    table.materials.push({0.5f, 0.9f});
    contact_constraints::combine_materials(settings, table, body_a, 3, body_b, -1);
    CHECK_NEAR(ctx, settings.combined_friction, scalar::sqrt(0.5f * 0.8f), 1e-6f);
    CHECK_NEAR(ctx, settings.combined_restitution, 0.9f, 0.0f);
    // the other side's id, and one past the end
    contact_constraints::combine_materials(settings, table, body_a, 4, body_b, 3);
    CHECK_NEAR(ctx, settings.combined_friction, scalar::sqrt(0.2f * 0.5f), 1e-6f);
    // both sides from the table: ice under anything is ice
    contact_constraints::combine_materials(settings, table, body_a, 0, body_b, 3);
    CHECK(ctx, settings.combined_friction == 0.0f);
}

void test_recycled_contact_keeps_normal_under_passive_reporting(TestCtx &ctx) {
    for (int mode = 0; mode < 3; ++mode) {
        ContactScene scene = make_contact_scene();
        BoxOnGround pair = make_box_on_ground(scene);
        if (mode != 1) world::set_contact_listener(*scene.world, nullptr);
        bodies::get(scene.world->bodies, pair.box)->observes_contacts = mode == 2;
        begin_contact_step(scene);
        CHECK(ctx, add_contact(scene, pair.ground, pair.box, pair.manifold));
        if (mode == 2) CHECK(ctx, scene.world->events.contact_begins.length == 1);
        const int32_t contact_index = (int32_t)scene.world->contact_constraints.rows[0].contact_index;
        begin_contact_step(scene);
        bodies::set_transform(*scene.world, *bodies::get(scene.world->bodies, pair.box), rigid_body::get_position(*scene.world, pair.box), quatf::set_axis_angle(vec3f::make(0, 0, 1), 0.002f), false);
        CHECK(ctx, add_contact_from_cache(scene, contact_index));
        CHECK(ctx, vec3f::exact_equals(vec3f::load(first_manifold(*scene.world, (uint32_t)contact_index).normal), pair.manifold.world_space_normal));
        if (mode == 1) CHECK(ctx, step_events(*scene.world).contacts_persisted.length == 1);
        if (mode == 2) CHECK(ctx, scene.world->events.contact_begins.length == 1);
        release_contact_scene(scene);
    }
}

void test_twist_radius_ignores_normal_spread(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene, {.friction = 1.0f});
    const BodyId ball = add_ball(scene, {.friction = 1.0f});
    const Float3 points[] = {{-0.15f, -0.2f, -0.5f}, {0.15f, 0.2f, 0.5f}};
    begin_contact_step(scene);
    CHECK(ctx, add_contact(scene, ground, ball, touching_manifold(points, 2, {0.6f, 0.8f, 0.0f})));
    begin_contact_solve(scene);
    CHECK_NEAR(ctx, v4f::lane<0>(scene.solver.points[0].lever_arm), 0.5f, 1e-6f);
    CHECK_NEAR(ctx, v4f::lane<0>(scene.solver.points[1].lever_arm), 0.5f, 1e-6f);
    end_contact_solve(scene);
    release_contact_scene(scene);
}

void test_contact_twist_unordered_delta_uses_upper_limit(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene, {.friction = 1.0f});
    const BodyId ball = add_ball(scene, {.friction = 1.0f});
    const Float3 points[] = {{-0.375f, 0, 0}, {0.375f, 0, 0}};
    begin_contact_step(scene);
    rigid_body::set_linear_velocity(*scene.world, ball, vec3f::make(0, -1, 0));
    CHECK(ctx, add_contact(scene, ground, ball, touching_manifold(points, 2, {0, 1, 0})));
    begin_contact_solve(scene);
    scene.solver.batches[0].twist_velocity = v4f::splat(__builtin_nanf(""));
    solve_contacts(scene, 1);
    end_contact_solve(scene);
    const Manifold &row = contact_constraints::manifold_of(scene.world->contact_constraints, scene.world->contacts, 0);
    CHECK(ctx, row.twist_impulse > 0.0f);
    CHECK_NEAR(ctx, row.twist_impulse, 0.375f * sum_normal_lambdas(row), 1e-6f);
    release_contact_scene(scene);
}

void test_normal_spread_alone_cannot_brake_spin(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene, {.friction = 1.0f});
    const BodyId ball = add_ball(scene, {.friction = 1.0f});
    const Float3 points[] = {{0, 0, 0}, {0, 0.01f, 0}};
    begin_contact_step(scene);
    rigid_body::set_linear_velocity(*scene.world, ball, vec3f::make(0, -1, 0));
    rigid_body::set_angular_velocity(*scene.world, ball, vec3f::make(0, 10, 0));
    CHECK(ctx, add_contact(scene, ground, ball, touching_manifold(points, 2, {0, 1, 0})));
    solve_contact_velocities(scene, 1);
    const Manifold &row = contact_constraints::manifold_of(scene.world->contact_constraints, scene.world->contacts, 0);
    CHECK(ctx, sum_normal_lambdas(row) > 0.0f);
    CHECK(ctx, row.twist_impulse == 0.0f);
    CHECK_NEAR(ctx, vec3f::y(rigid_body::get_angular_velocity(*scene.world, ball)), 10.0f, 1e-6f);
    release_contact_scene(scene);
}

void test_rotating_surface_uses_weighted_friction_centre(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    scene.world->settings.narrowphase.speculative_contact_distance = 0.125f;
    const BodyId ground = add_ground(scene);
    const BodyId ball = add_ball(scene);
    const Float3 points[] = {{-0.375f, 0, 0}, {0.375f, 0, 0}};
    ContactManifold manifold = touching_manifold(points, 2, {0, 1, 0});
    manifold.relative_contact_points_on_b[1] = vec3f::make(0.375f, 0.1875f, 0);
    ContactSettings settings = default_contact_settings();
    settings.combined_friction = 1.0f;
    settings.relative_angular_surface_velocity = vec3f::make(0, 2, 0);
    begin_contact_step(scene);
    change_next(scene, settings);
    CHECK(ctx, add_contact(scene, ground, ball, manifold));
    begin_contact_solve(scene);
    const ContactBatch &batch = scene.solver.batches[0];
    CHECK_NEAR(ctx, v4f::lane<0>(batch.centre_a[0]), -0.125f, 1e-6f);
    CHECK_NEAR(ctx, v4f::lane<0>(batch.tangent_velocity_1), 0.25f, 1e-6f);
    CHECK_NEAR(ctx, v4f::lane<0>(batch.twist_velocity), -2.0f, 1e-6f);
    end_contact_solve(scene);

    begin_contact_step(scene);
    change_next(scene, settings);
    CHECK(ctx, add_contact(scene, ground, ball, touching_manifold(points, 1, {0, 1, 0})));
    begin_contact_solve(scene);
    const ContactBatch &single = scene.solver.batches[0];
    CHECK_NEAR(ctx, v4f::lane<0>(single.tangent_velocity_1), 0.75f, 1e-6f);
    CHECK(ctx, v4f::lane<0>(single.twist_mass) == 0.0f);
    CHECK(ctx, v4f::lane<0>(single.twist_velocity) == 0.0f);
    end_contact_solve(scene);
    release_contact_scene(scene);
}

void test_zero_speculative_distance_friction_centre(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    scene.world->settings.narrowphase.speculative_contact_distance = 0.0f;
    BoxOnGround pair = make_box_on_ground(scene);
    begin_contact_step(scene);
    CHECK(ctx, add_contact(scene, pair.ground, pair.box, pair.manifold));
    Manifold &row = contact_constraints::manifold_of(scene.world->contact_constraints, scene.world->contacts, 0);
    // The two left corners touch. The two right corners lie outside speculative range.
    row.points[1].separation = row.points[2].separation = 0.01f;
    begin_contact_solve(scene);
    CHECK_NEAR(ctx, v4f::lane<0>(scene.solver.batches[0].centre_a[0]), -0.5f, 1e-6f);
    CHECK_NEAR(ctx, v4f::lane<0>(scene.solver.batches[0].centre_a[2]), 0.0f, 1e-6f);
    end_contact_solve(scene);
    release_contact_scene(scene);
}

void test_passive_contact_reporting_preserves_stack_motion(TestCtx &ctx) {
    struct State {
        Vec3f position;
        Quatf rotation;
        Vec3f linear_velocity;
        Vec3f angular_velocity;
    };
    State reference[20][8];
    for (int mode = 0; mode < 3; ++mode) {
        dispatch::init();
        WorldSettings settings = world_settings::create();
        settings.solver.contact_hertz = 30.0f;
        settings.solver.substeps = 4;
        settings.solver.relax_passes = settings.solver.push_passes = 1;
        settings.sleeping.allow_sleeping = false;
        settings.gravity = vec3f::make(0.1f, -9.81f, 0.0f);
        const auto layer = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
        world_settings::enable_collision(settings, layer, layer);
        World *world = world::create(settings);
        ContactListener listener{};
        listener.on_contact_persisted = [](ContactListener &, const ContactEvent &, ContactSettings &) {};
        if (mode == 1) world::set_contact_listener(*world, &listener);
        Ref<Shape> floor = box::create({.half_extents = vec3f::make(128, 1, 128)});
        Ref<Shape> cube = box::create({.half_extents = vec3f::splat(0.5f)});
        rigid_body::create(*world, {.shape = floor, .object_layer = layer, .motion_type = MotionType::STATIC,
                                    .position = vec3f::make(0, -1, 0), .friction = 0.8f});
        BodyId body_ids[8];
        for (int i = 0; i < 8; ++i) {
            RigidBodySettings body{.shape = cube, .object_layer = layer, .motion_type = MotionType::DYNAMIC};
            body.mass = i == 7 ? 100.0f : 1.0f;
            body.friction = 0.8f;
            body.position = vec3f::make((i & 1) ? 0.001f : -0.001f, 0.5f + i, 0);
            body.observes_contacts = mode == 2;
            body_ids[i] = rigid_body::create(*world, body);
        }
        for (int frame = 0; frame < 20; ++frame) {
            world::step(*world, 1.0f / 60.0f);
            for (int i = 0; i < 8; ++i) {
                State state{rigid_body::get_position(*world, body_ids[i]), rigid_body::get_quaternion(*world, body_ids[i]),
                            rigid_body::get_linear_velocity(*world, body_ids[i]), rigid_body::get_angular_velocity(*world, body_ids[i])};
                if (mode == 0) reference[frame][i] = state;
                else {
                    const State &expected = reference[frame][i];
                    CHECK(ctx, vec3f::exact_equals(state.position, expected.position));
                    CHECK(ctx, vec3f::exact_equals(quatf::xyz(state.rotation), quatf::xyz(expected.rotation)) &&
                               quatf::w(state.rotation) == quatf::w(expected.rotation));
                    CHECK(ctx, vec3f::exact_equals(state.linear_velocity, expected.linear_velocity));
                    CHECK(ctx, vec3f::exact_equals(state.angular_velocity, expected.angular_velocity));
                }
            }
        }
        world::destroy(world);
    }
}

void test_contact_constraints_pack_manifolds_in_descending_count_with_masked_points(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    Ref<Shape> slab = box::create({.half_extents = vec3f::splat(0.5f)});
    const CompoundShapeSettings::Child children[] = {{vec3f::make(-0.5f, 0, 0), quatf::identity(), slab},
                                                     {vec3f::make(0.5f, 0, 0), quatf::identity(), slab},
                                                     {vec3f::make(0, 0, 0.5f), quatf::identity(), slab}};
    const BodyId ground = add_contact_body(scene, compound::create({.children = children, .num_children = 3}), MotionType::STATIC, {0, -0.5f, 0});
    const Float3 points[] = {{0, 0, 0}, {0.1f, 0, 0}, {0.1f, 0, 0.1f}, {0, 0, 0.1f}};
    const uint32_t counts[][2] = {{2, 1}, {4, 1}, {1, 4}};
    begin_contact_step(scene);
    for (uint32_t contact = 0; contact < 13; contact++) {
        const BodyId ball = add_ball(scene);
        const uint32_t manifolds = contact == 0 ? 3 : contact < 11 ? 2 : 1;
        for (uint32_t manifold = 0; manifold < manifolds; manifold++) {
            const uint32_t count = manifold == 2 ? 1 : counts[contact % 3][manifold];
            ContactManifold patch = touching_manifold(points, count, {0, 1, 0});
            SubShapeIdBuilder child;
            sub_shape::push_index(child, sub_shape::builder(), manifold, 3);
            patch.sub_shape_id_a = child.value;
            CHECK(ctx, add_contact(scene, ground, ball, patch));
        }
    }
    begin_contact_solve(scene);
    const auto bytes = [](const auto &span) { return util::align_up(span.length * sizeof(*span.data), util::MIN_ALIGNMENT); };
    const auto &solver = scene.solver;
    CHECK(ctx, solver.lane_order.length == 11);
    CHECK(ctx, scene.world->temp_allocator.demand ==
                   bytes(solver.bodies) + bytes(solver.spans) + bytes(solver.lane_order) + bytes(solver.batches) + bytes(solver.points));
    CHECK(ctx, solver.batches.length == 9);
    if (solver.batches.length == 9) {
        const auto &tail = solver.batches[4];
        CHECK(ctx, tail.bundle_end == 5 && tail.lane_count == 1 && tail.num_points == 1);
        CHECK(ctx, tail.row_index[0] == solver.batches[2].row_index[0] + 2);
        const uint32_t starts[] = {2, 5, 7};
        for (uint32_t first : starts) {
            const auto &a = solver.batches[first];
            const auto &b = solver.batches[first + 1];
            const uint32_t lanes = first == 7 ? 3 : 4;
            CHECK(ctx, a.num_points == 4 && b.num_points == 4);
            if (first == 2) {
                CHECK(ctx, v4f::lane<0>(scene.solver.points[a.first_point + 2].normal_mass) == 0.0f);
                CHECK(ctx, v4f::lane<1>(scene.solver.points[a.first_point + 2].normal_mass) > 0.0f);
                CHECK(ctx, v4f::lane<0>(scene.solver.points[b.first_point + 1].normal_mass) == 0.0f);
            }
            CHECK(ctx, a.lane_count == lanes && b.lane_count == lanes);
            const uint32_t end = first == 2 ? 5 : first + 2;
            CHECK(ctx, a.bundle_end == end && b.bundle_end == end);
            const auto &rows = scene.world->contact_constraints.rows;
            for (uint32_t lane = 0; lane < lanes; lane++) {
                const ContactRow &row_a = rows[a.row_index[lane]];
                const ContactRow &row_b = rows[b.row_index[lane]];
                CHECK(ctx, row_a.contact_index == row_b.contact_index);
                CHECK(ctx, row_a.manifold_index == 0);
                CHECK(ctx, row_b.manifold_index == 1);
                for (uint32_t prior = 0; prior < lane; prior++) CHECK(ctx, rows[a.row_index[prior]].contact_index != row_a.contact_index);
            }
        }
    }
    end_contact_solve(scene);
    release_contact_scene(scene);
}

void test_contact_constraints_preserve_overflow_pair_and_manifold_order(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ball = add_ball(scene);
    Ref<Shape> slab = box::create({.half_extents = vec3f::splat(0.5f)});
    const CompoundShapeSettings::Child children[] = {{vec3f::make(-0.5f, 0, 0), quatf::identity(), slab},
                                                     {vec3f::make(0.5f, 0, 0), quatf::identity(), slab}};
    const Ref<Shape> shape = compound::create({.children = children, .num_children = 2});
    const Float3 points[] = {{0, 0, 0}, {0.1f, 0, 0}, {0.1f, 0, 0.1f}, {0, 0, 0.1f}};
    begin_contact_step(scene);
    for (uint32_t i = 0; i < constraint_graph::COLOUR_COUNT; i++) {
        const BodyId ground = add_contact_body(scene, shape, MotionType::STATIC, {0, -0.5f, 0});
        for (uint32_t j = 0; j < 2; j++) {
            ContactManifold patch = touching_manifold(points, j == 0 ? 4 : 1, {0, 1, 0});
            SubShapeIdBuilder child;
            sub_shape::push_index(child, sub_shape::builder(), j, 2);
            patch.sub_shape_id_a = child.value;
            CHECK(ctx, add_contact(scene, ground, ball, patch));
        }
    }
    begin_contact_solve(scene);
    const auto &ids = scene.world->islands.graph.group(0).contacts;
    CHECK(ctx, ids.length >= 2);
    CHECK(ctx, scene.solver.group_batch_start[1] == ids.length * 2);
    for (uint32_t i = 0; i < scene.solver.group_batch_start[1]; i++) {
        const auto &batch = scene.solver.batches[i];
        CHECK(ctx, batch.lane_count == 1);
        CHECK(ctx, batch.row_index[0] == scene.world->contacts.row_ranges[ids[i / 2]].first + i % 2);
    }
    end_contact_solve(scene);
    release_contact_scene(scene);
}

void test_contact_constraints_hook_cannot_disable_body_sensor(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    const BodyId ground = add_ground(scene, {.sensor = true});
    const BodyId ball = add_ball(scene);
    step_events(*scene.world).change_contact = [](EventLog &, const ContactEvent &, ContactSettings &settings) {
        settings.is_sensor = false;
    };
    bodies::state(scene.world->bodies, *bodies::get(scene.world->bodies, ball)).linear_velocity = vec3f::make(0.0f, -1.0f, 0.0f);
    for (uint32_t i = 0; i < 2; i++) {
        begin_contact_step(scene);
        CHECK(ctx, !add_contact(scene, ground, ball, ball_manifold()));
        CHECK(ctx, scene.world->contact_constraints.rows.length == 0);
        const EventLog &log = step_events(*scene.world);
        CHECK(ctx, i == 0 ? log.contacts_added.length == 1 : log.contacts_persisted.length == 1);
        solve_contact_velocities(scene, 10);
        CHECK_NEAR(ctx, vec3f::y(rigid_body::get_linear_velocity(*scene.world, ball)), -1.0f, 0.0f);
    }
    release_contact_scene(scene);
}
