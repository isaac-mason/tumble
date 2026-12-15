#include <math.h>

#include "app/app.h"
#include "app/examples.h"
#include "app/model.h"
#include "app/random.h"
#include "tumble/math/quatf.h"
#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/convex_hull.h"
#include "tumble/physics/shapes/sphere.h"

using namespace tumble;

static constexpr float MAXWELL_SCALE = 0.1f;
/** maxwell.glb's body is its first primitive, these vertices; its whiskers follow, and stay out of the hull */
static constexpr uint32_t MAXWELL_BODY_VERTICES = 345;
static constexpr float MOVEMENT_RANGE = 2.5f;
static constexpr float MOVEMENT_SPEED = 2.0f;
static constexpr float ROTATION_SPEED = scalar::PI * 1.5f;
static constexpr float SPAWN_HEIGHT = 12.0f;
/** a ball every this many steps: 0.05 s */
static constexpr int SPAWN_STEPS = 3;
static constexpr int MAX_BALLS = 100;
/** balls further than this from the y axis start again from the top */
static constexpr float RESPAWN_RADIUS = 15.0f;

static struct {
    app::Layers layers;
    BodyId maxwell;
    Shape *ball;
    /** oldest first */
    collections::Array<BodyId> balls;
    float time;
    int steps;
    Random random;
} state;

static Color hex(uint32_t rgb) { return color::make((rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255); }

static Color hsl(float hue, float saturation, float lightness) {
    const auto channel = [&](float n) {
        const float k = fmodf(n + hue * 12.0f, 12.0f);
        const float a = saturation * fminf(lightness, 1.0f - lightness);
        return (uint8_t)((lightness - a * fmaxf(-1.0f, fminf(fminf(k - 3.0f, 9.0f - k), 1.0f))) * 255.0f + 0.5f);
    };
    return color::make(channel(0.0f), channel(8.0f), channel(4.0f));
}

/** somewhere over the cat's path, high up, at rest */
static void reset_ball(App &app, BodyId ball) {
    const float x = (seeded::next(state.random) - 0.5f) * MOVEMENT_RANGE * 2.0f;
    rigid_body::set_position(*app.world, ball, vec3f::make(x, SPAWN_HEIGHT, 0.0f), true);
    app::snap(app, ball);
    rigid_body::set_linear_velocity(*app.world, ball, vec3f::zero());
    rigid_body::set_angular_velocity(*app.world, ball, vec3f::zero());
}

static void spawn_ball(App &app) {
    if (state.balls.length >= MAX_BALLS) {
        rigid_body::remove(*app.world, state.balls[0]);
        for (uint32_t i = 1; i < state.balls.length; i++) state.balls[i - 1] = state.balls[i];
        state.balls.length--;
    }
    RigidBodySettings settings;
    settings.shape = state.ball;
    settings.object_layer = state.layers.moving;
    settings.motion_type = MotionType::DYNAMIC;
    settings.position = vec3f::make(0.0f, SPAWN_HEIGHT, 0.0f);
    settings.restitution = 0.6f;
    settings.friction = 0.4f;
    BodyId ball = rigid_body::create(*app.world, settings);
    reset_ball(app, ball);
    const float hue = seeded::next(state.random);
    const float saturation = 0.65f + seeded::next(state.random) * 0.25f;
    const float lightness = 0.55f + seeded::next(state.random) * 0.15f;
    app::set_color(app, ball, hsl(hue, saturation, lightness));
    state.balls.push(ball);
}

static void init(App &app) {
    state.balls.length = 0;
    state.time = 0.0f;
    state.steps = 0;
    state.random = {11};
    app.world = app::create_world(state.layers);

    RigidBodySettings ground;
    ground.shape = app::keep(app, box::create({.half_extents = vec3f::make(50.0f, 0.5f, 50.0f)}));
    ground.object_layer = state.layers.not_moving;
    ground.motion_type = MotionType::STATIC;
    ground.position = vec3f::make(0.0f, -0.5f, 0.0f);
    ground.restitution = 0.2f;
    ground.friction = 0.5f;
    app::set_color(app, rigid_body::create(*app.world, ground), hex(0x666666));

    // maxwell the cat, as the hull of its body's vertices
    Model maxwell = model::load("maxwell.glb");
    collections::Array<Vec3f> points = model::points(maxwell, MAXWELL_BODY_VERTICES);
    for (uint32_t i = 0; i < points.length; i++) points[i] = vec3f::scale(points[i], MAXWELL_SCALE);
    model::release(maxwell);
    Shape *hull = convex_hull::create({.positions = points.data, .num_positions = points.length});
    points.release();
    if (hull != nullptr) {
        RigidBodySettings settings;
        settings.shape = app::keep(app, hull);
        settings.object_layer = state.layers.moving;
        settings.motion_type = MotionType::KINEMATIC;
        settings.position = vec3f::make(0.0f, 3.0f, 0.0f);
        settings.restitution = 0.5f;
        settings.friction = 0.3f;
        state.maxwell = rigid_body::create(*app.world, settings);
        app::set_color(app, state.maxwell, hex(0x66ccff));
    } else {
        state.maxwell = body_id::INVALID_BODY_ID;
    }

    state.ball = app::keep(app, sphere::create({.radius = 0.15f}));
    camera::look_at(app.camera, {0.0f, 5.0f, 10.0f}, {0.0f, 3.0f, 0.0f});
}

static void step(App &app, float delta_time) {
    // balls that rolled away start again from the top
    for (uint32_t i = 0; i < state.balls.length; i++) {
        const Vec3f position = rigid_body::get_position(*app.world, state.balls[i]);
        const float x = vec3f::x(position), z = vec3f::z(position);
        if (x * x + z * z > RESPAWN_RADIUS * RESPAWN_RADIUS) reset_ball(app, state.balls[i]);
    }

    // side to side along x, spinning about y
    state.time += delta_time;
    if (state.maxwell != body_id::INVALID_BODY_ID) {
        const Vec3f target = vec3f::make(scalar::sin(state.time * MOVEMENT_SPEED) * MOVEMENT_RANGE, 3.0f, 0.0f);
        const Quatf rotation = quatf::set_axis_angle(vec3f::axis_y(), state.time * ROTATION_SPEED);
        rigid_body::move_kinematic(*app.world, state.maxwell, target, rotation, delta_time);
    }

    if (++state.steps < SPAWN_STEPS) return;
    state.steps = 0;
    spawn_ball(app);
}

static void shutdown(App &) { state.balls.release(); }

static const Example EXAMPLE_KINEMATIC = {"Kinematic Body", init, step, nullptr, nullptr, shutdown, nullptr};
static const examples::Registration REGISTERED(EXAMPLE_KINEMATIC);
