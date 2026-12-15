#include "car.h"

#include <algorithm>
#include <cmath>

using namespace tumble;

Start spawn(const Track &track, int i) {
    return {center(i), {}, track.grid[i].turn()};
}

Car::Car(World &world, RaceLayers layers, const Tuning &tune, Start start)
    : world(world), tune(tune), road(filter::create(world.settings.layers)), ray(cast_ray::create_collector(CollectorKind::CLOSEST)) {
    filter::disable_object_layer(road, world.settings.layers, layers.moving);
    filter::disable_object_layer(road, world.settings.layers, layers.fixed);
    Ref<Shape> chassis = box::create({.half_extents = vec3f::make(1.04f, .35f, 2.05f)});
    body = rigid_body::create(world, {.shape = chassis,
                                      .object_layer = layers.moving,
                                      .motion_type = MotionType::DYNAMIC,
                                      .motion_quality = MotionQuality::LINEAR_CAST,
                                      .allowed_degrees_of_freedom = dof::DOF_TRANSLATION_ONLY | dof::ROTATION_Y,
                                      .gravity_factor = tune.gravity / 9.81f,
                                      .linear_damping = .03f,
                                      .angular_damping = .4f,
                                      .friction = .08f,
                                      .mass = tune.mass});
    reset(start);
}

void Car::reset(Start start) {
    state = start;
    speed = hypotf(state.velocity.x, state.velocity.z);
    if (!state.position.y) state.position.y = tune.ride;
    rigid_body::set_transform(world, body, vec3f::load(state.position), quatf::load(state.rotation), true);
    rigid_body::set_linear_velocity(world, body, vec3f::load(state.velocity));
    rigid_body::set_angular_velocity(world, body, vec3f::make(0, state.yaw, 0));
}

Float3 Car::mount(int wheel) const {
    return {wheel % 2 ? tune.half_track : -tune.half_track, 0, wheel < 2 ? -tune.axle : tune.axle};
}

float Car::suspension() {
    constexpr float travel = 1.24f;
    float lift = 0, pitch = 0;
    int contacts = 0;
    for (int wheel = 0; wheel < 4; ++wheel) {
        Float3 at = vec::add(state.position, vec::rotate(state.rotation, mount(wheel)));
        cast_ray::reset(ray);
        query::cast_ray(world, ray, cast_ray::default_settings(),
                        {vec3f::load(at), vec3f::negate(vec3f::axis_y()), travel}, road);
        const auto *hit = cast_ray::hit(ray);
        if (!hit) continue;
        float compression = tune.ride - travel * hit->fraction;
        float force = tune.gravity + compression * tune.spring - state.velocity.y * tune.damping;
        lift += std::clamp(force, 0.f, 165.f) * .25f;
        pitch += (wheel < 2 ? 1 : -1) * compression / (4 * tune.axle);
        ++contacts;
    }
    grounded = contacts >= 2;
    if (!grounded) pitch = std::clamp(state.velocity.y * .025f, -.18f, .2f);
    state.pitch += (pitch - state.pitch) * .26f;
    return lift;
}

void Car::drive(const Track &track, unsigned keys) {
    float lift = suspension();
    Float3 forward = vec::rotate(state.rotation, {0, 0, -1});
    Float3 right = vec::rotate(state.rotation, {1, 0, 0});
    float along = vec::dot(state.velocity, forward);
    float slip = vec::dot(state.velocity, right);
    int throttle = bool(keys & GAS) - bool(keys & REVERSE);
    int turn = bool(keys & LEFT) - bool(keys & RIGHT);
    state.steer += (turn - state.steer) * .19f;
    state.spin -= along * STEP / tune.wheel_radius;
    state.boost = std::max(0.f, state.boost - STEP);
    sliding = grounded && speed > 4 && ((keys & BRAKE) || fabsf(slip) > 6);
    Float3 acceleration{0, lift, 0};
    if (grounded) {
        bool drift = keys & BRAKE;
        int i = cell_at(state.position);
        bool on_road = track.asphalt(state.position);
        if (on_road && track.grid[i].piece == BOOST && vec::dot(forward, track.grid[i].forward()) > .35f) {
            Float3 delta = vec::subtract(state.position, center(i));
            if (vec::dot(delta, delta) < 32) state.boost = tune.boost_time;
        }
        float limit = on_road ? tune.top_speed : 10;
        float drive = std::clamp((throttle * (throttle < 0 ? 11 : limit) - along) * 2, -tune.brake, tune.acceleration);
        if (!throttle) drive = -along * .64f;
        if (state.boost > 0 && throttle >= 0) drive = (tune.boost_speed - along) * 4;
        if (drift) drive = -along * .45f;
        float grip = drift ? tune.drift_grip : tune.grip;
        float steering = tune.turn_rate * std::clamp(along * .2f, -1.f, 1.f);
        float target = state.steer * steering * (drift ? tune.drift_turn : 1);
        float yaw = state.yaw + (target - state.yaw) * .23f;
        rigid_body::set_angular_velocity(world, body, vec3f::make(0, yaw, 0));
        acceleration = vec::scale_and_add(acceleration, forward, drive);
        acceleration = vec::scale_and_add(acceleration, right, -slip * grip);
    }
    rigid_body::add_impulse(world, body, vec3f::scale(vec3f::load(acceleration), tune.mass * STEP));
}

void Car::read() {
    vec3f::store(state.position, rigid_body::get_position(world, body));
    quatf::store(state.rotation, rigid_body::get_quaternion(world, body));
    vec3f::store(state.velocity, rigid_body::get_linear_velocity(world, body));
    state.yaw = vec3f::y(rigid_body::get_angular_velocity(world, body));
    speed = hypotf(state.velocity.x, state.velocity.z);
}

void Car::draw(Frame &frame, bool ghost) const {
    Float4 pose = vec::quat_multiply(state.rotation, vec::quat_axis_angle({1, 0, 0}, state.pitch));
    auto part = [&](Mesh mesh, Float3 p, Float4 q, Float3 size, uint32_t rgb, Material mat = PLAIN) {
        frame.instances.push_back({vec::add(state.position, vec::rotate(pose, p)), vec::quat_multiply(pose, q),
                                   size, tint(rgb, ghost ? GHOST : mat), mesh});
    };
    Float4 lean = vec::quat_axis_angle({0, 0, 1}, -.0035f * state.steer * speed);
    part(RACER, {0, -.02f, 0}, vec::quat_multiply(lean, {0, 1, 0, 0}), {1.9f, 1.12f, 4.6f}, tune.color, BODY);
    for (int i = 0; i < 4; ++i) {
        Float3 p = mount(i);
        p.y = tune.wheel_radius - tune.ride;
        Float4 steer = vec::quat_axis_angle({0, 1, 0}, i < 2 ? state.steer * .45f : 0);
        Float4 wheel = vec::quat_multiply(steer, vec::quat_axis_angle({1, 0, 0}, state.spin));
        part(WHEEL, p, wheel, {i % 2 ? .53f : -.53f, .9f, .9f}, 0x26233a);
    }
    for (float sign : {-1.f, 1.f}) {
        part(BLOCK, {sign * .44f, -.33f, -2.08f}, identity, {.38f, .15f, .24f}, 0xfff4b2, LIGHTS);
        part(BLOCK, {sign * .46f, -.12f, 2.21f}, identity, {.36f, .13f, .19f}, 0xff233c, LIGHTS);
    }
}
