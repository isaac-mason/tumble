#include <math.h>

#include "app/app.h"
#include "app/examples.h"
#include "app/vec.h"
#include "imgui.h"
#include "tumble/physics/shapes/box.h"

using namespace tumble;

static constexpr float AMPLITUDE = 6.0f;
static constexpr float FREQUENCY = 1.0f;

static struct {
    app::Layers layers;
    BodyId sensor;
    bool intersecting;
    int steps;
} state;

static Color hex(uint32_t rgb, float alpha = 1.0f) {
    return color::make((rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255, (uint8_t)(alpha * 255.0f + 0.5f));
}

/** a world-space label as crashcat's sprites are: a box `width` by `height` facing the camera, its text a fraction of the height */
static void init(App &app) {
    state.steps = 0;
    state.intersecting = false;
    app.world = app::create_world(state.layers, {0.0f, 0.0f, 0.0f});

    // a kinematic sensor swept side to side
    RigidBodySettings sensor;
    sensor.shape = app::keep(app, box::create({.half_extents = vec3f::make(1.5f, 1.0f, 1.5f)}));
    sensor.object_layer = state.layers.moving;
    sensor.motion_type = MotionType::KINEMATIC;
    sensor.position = vec3f::make(-8.0f, 1.0f, 0.0f);
    sensor.sensor = true;
    state.sensor = rigid_body::create(*app.world, sensor);

    Shape *cube = app::keep(app, box::create({.half_extents = vec3f::splat(0.5f)}));
    RigidBodySettings dynamic_box;
    dynamic_box.shape = cube;
    dynamic_box.object_layer = state.layers.moving;
    dynamic_box.motion_type = MotionType::DYNAMIC;
    dynamic_box.position = vec3f::make(-2.0f, 1.0f, 0.0f);
    dynamic_box.restitution = 0.3f;
    dynamic_box.friction = 0.5f;
    rigid_body::create(*app.world, dynamic_box);

    RigidBodySettings static_box = dynamic_box;
    static_box.object_layer = state.layers.not_moving;
    static_box.motion_type = MotionType::STATIC;
    static_box.position = vec3f::make(2.0f, 1.0f, 0.0f);
    rigid_body::create(*app.world, static_box);

    // no ground here
    app.drawing.grid = false;
    camera::look_at(app.camera, {0.0f, 5.0f, 15.0f}, {0.0f, 2.0f, 0.0f});
}

static void step(App &app, float) {
    // crashcat's clock, as steps
    state.steps++;
    const float time = (float)state.steps / 60.0f;
    rigid_body::set_position(*app.world, state.sensor, vec3f::make(sinf(time * FREQUENCY) * AMPLITUDE, 1.0f, 0.0f), false);
}

static void note_sensor_contact(ContactListener &, const ContactEvent &contact, ContactSettings &) {
    if (contact.body_id_a == state.sensor || contact.body_id_b == state.sensor) state.intersecting = true;
}

/** the step's contacts, added or kept, tell whether anything touches the sensor */
static void step_world(App &app, float delta_time) {
    ContactListener listener = {};
    listener.on_contact_added = note_sensor_contact;
    listener.on_contact_persisted = note_sensor_contact;
    state.intersecting = false;
    world::set_contact_listener(*app.world, &listener);
    world::step(*app.world, delta_time);
    world::set_contact_listener(*app.world, nullptr);
}

static void update(App &app, float) {
    app::label(app, {vec3f::x(rigid_body::get_position(*app.world, state.sensor)), 3.5f, 0.0f}, state.intersecting ? "hit" : "no hit", {4.0f, 1.0f, 0.5f, hex(0x5f5f5f),
          state.intersecting ? hex(0x4caf50) : hex(0xf44336)});
}

static void ui(App &app) {
    bool collide = rigid_body::collides_kinematic_vs_non_dynamic(*app.world, state.sensor);
    if (ImGui::Checkbox("Collide with Non-Dynamic", &collide)) rigid_body::set_collide_kinematic_vs_non_dynamic(*app.world, state.sensor, collide);
}

static const Example EXAMPLE_SENSOR = {"Sensor", init, step, update, ui, nullptr, step_world};
static const examples::Registration REGISTERED(EXAMPLE_SENSOR);
