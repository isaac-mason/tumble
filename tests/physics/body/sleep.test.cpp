#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/shapes/box.h"
#include "test.h"
#include "tumble/physics/shapes/dispatch.h"
#include "test_math.h"


// the default sleep settings: time_before_sleep 0.5 s, point velocity threshold 0.03 m/s,
// so a test point may wander max_movement = 0.03 * 0.5 m before the timer restarts
static constexpr float TIME_BEFORE_SLEEP = 0.5f;
static constexpr float MAX_MOVEMENT = 0.03f * TIME_BEFORE_SLEEP;
static constexpr float DT = 1.0f / 60.0f;

/** the stored point within 1e-5 of (x, y, z) */
static bool near_point(Vec3f a, float x, float y, float z) { return vec3f::distance(a, vec3f::make(x, y, z)) < 1e-5f; }

/** a dynamic body over `shape` (whose aabb the test sets) at `com`, unrotated, allowed to sleep */
struct SleepBody {
    Bodies bodies;
    RigidBody body = {};
    BodySim *sim;
};

static void make_body(SleepBody &out, BoxShape &shape, const Box3f &aabb, const Float3 &com) {
    shape.type = ShapeType::BOX;
    shape.aabb = aabox::load(aabb);
    shapes::set_embedded(&shape);
    out.body.shape = &shape;
    out.body.motion_type = MotionType::DYNAMIC;
    BodySim sim = {};
    sim.center_of_mass_position = vec3f::load(com);
    sim.quaternion = quatf::identity();
    sim.motion = motion_properties::create();
    solver_sets::add_body(out.bodies, out.body, solver_set::AWAKE, sim);
    out.sim = &bodies::sim(out.bodies, out.body);
}

void test_sleep_test_points(TestCtx &ctx) {
    dispatch::init();
    // half extents 0.5, 1, 2: x is smallest, so the points sit on the y and z axes
    const Box3f aabb = {{-0.5f, -1.0f, -2.0f}, {0.5f, 1.0f, 2.0f}};
    BoxShape shape{};
    SleepBody fixture;
    make_body(fixture, shape, aabb, {1.0f, 2.0f, 3.0f});
    RigidBody &body = fixture.body;
    BodySim &sim = *fixture.sim;
    Vec3f points[3];
    sleep::get_sleep_test_points(points, body, sim);
    CHECK(ctx, near_point(points[0], 1.0f, 2.0f, 3.0f));
    CHECK(ctx, near_point(points[1], 1.0f, 3.0f, 3.0f));
    CHECK(ctx, near_point(points[2], 1.0f, 2.0f, 5.0f));

    // a quarter turn about x carries y to z and z to -y
    sim.quaternion = axis_angle(vec3f::axis_x(), scalar::PI * 0.5f);
    sleep::get_sleep_test_points(points, body, sim);
    CHECK(ctx, near_point(points[1], 1.0f, 2.0f, 4.0f));
    CHECK(ctx, near_point(points[2], 1.0f, 0.0f, 3.0f));

    // y smallest: x and z axes; z smallest: x and y axes
    sim.quaternion = quatf::identity();
    shape.aabb = aabox::make(vec3f::make(-2.0f, -0.1f, -1.0f), vec3f::make(2.0f, 0.1f, 1.0f));
    sleep::get_sleep_test_points(points, body, sim);
    CHECK(ctx, near_point(points[1], 3.0f, 2.0f, 3.0f));
    CHECK(ctx, near_point(points[2], 1.0f, 2.0f, 4.0f));
    shape.aabb = aabox::make(vec3f::make(-2.0f, -1.0f, -0.1f), vec3f::make(2.0f, 1.0f, 0.1f));
    sleep::get_sleep_test_points(points, body, sim);
    CHECK(ctx, near_point(points[1], 3.0f, 2.0f, 3.0f));
    CHECK(ctx, near_point(points[2], 1.0f, 3.0f, 3.0f));

    // equal extents: a cube tests its x and z axes
    shape.aabb = aabox::make(vec3f::splat(-0.5f), vec3f::splat(0.5f));
    sleep::get_sleep_test_points(points, body, sim);
    CHECK(ctx, near_point(points[1], 1.5f, 2.0f, 3.0f));
    CHECK(ctx, near_point(points[2], 1.0f, 2.0f, 3.5f));
}

/** steps a body moving at `velocity` and spinning at `spin` rad/s about y; the step on which it may first sleep, or -1. */
static int steps_until_sleep(TestCtx &ctx, const Float3 &velocity, float spin, int max_steps) {
    BoxShape shape{};
    SleepBody fixture;
    make_body(fixture, shape, {{-0.5f, -0.5f, -0.5f}, {0.5f, 0.5f, 0.5f}}, {0.0f, 1.0f, 0.0f});
    RigidBody &body = fixture.body;
    BodySim &sim = *fixture.sim;
    sleep::reset_sleep_timer(fixture.bodies, body);
    CHECK(ctx, sim.motion.sleep_test_timer == 0.0f && sim.motion.sleep_test_spheres[0].radius == 0.0f);
    for (int step = 1; step <= max_steps; step++) {
        sim.center_of_mass_position = vec3f::scale_and_add(sim.center_of_mass_position, vec3f::load(velocity), DT);
        sim.quaternion = quatf::multiply(axis_angle(vec3f::axis_y(), spin * DT), sim.quaternion);
        if (sleep::update_sleep_state(body, sim, DT, MAX_MOVEMENT, TIME_BEFORE_SLEEP)) {
            return step;
        }
    }
    return -1;
}

void test_sleep_update_sleep_state(TestCtx &ctx) {
    dispatch::init();
    // at rest the timer runs out after time_before_sleep: 30 steps of 1/60 s, give or take float rounding
    const int at_rest = steps_until_sleep(ctx, {0.0f, 0.0f, 0.0f}, 0.0f, 120);
    CHECK(ctx, at_rest >= 30 && at_rest <= 31);

    // creeping below the threshold (0.02 m/s covers 0.01 m in 0.5 s) still sleeps on time
    const int creeping = steps_until_sleep(ctx, {0.02f, 0.0f, 0.0f}, 0.0f, 120);
    CHECK(ctx, creeping == at_rest);

    // each sphere grows to just hold its point's path, so a straight drift is measured by half its length: 0.05 m/s
    // covers 0.025 m in 0.5 s, a 0.0125 m sphere, inside the 0.015 m allowed, and sleeps on time
    CHECK(ctx, steps_until_sleep(ctx, {0.05f, 0.0f, 0.0f}, 0.0f, 120) == at_rest);

    // 0.07 m/s spans the 0.03 m diameter in 0.43 s, so the timer keeps restarting
    CHECK(ctx, steps_until_sleep(ctx, {0.07f, 0.0f, 0.0f}, 0.0f, 600) == -1);

    // spinning in place: the centre of mass stays but the axis points sweep, so no sleep
    CHECK(ctx, steps_until_sleep(ctx, {0.0f, 0.0f, 0.0f}, 1.0f, 600) == -1);
}

void test_sleep_reset_and_exclusions(TestCtx &ctx) {
    dispatch::init();
    BoxShape shape{};
    SleepBody fixture;
    make_body(fixture, shape, {{-0.5f, -0.5f, -0.5f}, {0.5f, 0.5f, 0.5f}}, {0.0f, 0.0f, 0.0f});
    RigidBody &body = fixture.body;
    BodySim &sim = *fixture.sim;
    MotionProperties &mp = sim.motion;
    sleep::reset_sleep_timer(fixture.bodies, body);

    // a sensor, or a body not allowed to sleep, never may and its timer does not run
    body.sensor = true;
    CHECK(ctx, !sleep::update_sleep_state(body, sim, 10.0f, MAX_MOVEMENT, TIME_BEFORE_SLEEP));
    body.sensor = false;
    mp.allow_sleeping = false;
    CHECK(ctx, !sleep::update_sleep_state(body, sim, 10.0f, MAX_MOVEMENT, TIME_BEFORE_SLEEP));
    mp.allow_sleeping = true;
    CHECK(ctx, mp.sleep_test_timer == 0.0f);

    // a jump past max_movement recentres every sphere on the new points and zeroes the timer
    mp.sleep_test_timer = 0.4f;
    sim.center_of_mass_position = vec3f::make(1.0f, 0.0f, 0.0f);
    CHECK(ctx, !sleep::update_sleep_state(body, sim, DT, MAX_MOVEMENT, TIME_BEFORE_SLEEP));
    CHECK(ctx, mp.sleep_test_timer == 0.0f);
    CHECK(ctx, near_point(vec3f::load(mp.sleep_test_spheres[0].center), 1.0f, 0.0f, 0.0f) && mp.sleep_test_spheres[0].radius == 0.0f);
    CHECK(ctx, mp.sleep_test_spheres[1].radius == 0.0f && mp.sleep_test_spheres[2].radius == 0.0f);

    // resetting the timer only touches dynamic bodies
    sim.center_of_mass_position = vec3f::zero();
    mp.sleep_test_timer = 0.3f;
    body.motion_type = MotionType::KINEMATIC;
    sleep::reset_sleep_timer(fixture.bodies, body);
    CHECK(ctx, mp.sleep_test_timer == 0.3f);
    CHECK(ctx, near_point(vec3f::load(mp.sleep_test_spheres[0].center), 1.0f, 0.0f, 0.0f));
    body.motion_type = MotionType::DYNAMIC;
    sleep::reset_sleep_timer(fixture.bodies, body);
    CHECK(ctx, mp.sleep_test_timer == 0.0f && near_point(vec3f::load(mp.sleep_test_spheres[0].center), 0.0f, 0.0f, 0.0f));

    CHECK(ctx, sleep::INACTIVE_BODY_INDEX == 0xffffffffu);
}
