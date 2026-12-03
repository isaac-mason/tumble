#include <stdio.h>

#include "tumble/tumble.h"

using namespace tumble;

/* SNIPPET_START: layers */
// object layers decide what collides with what. each one maps to a broadphase layer, which has
// its own tree. a query or the pair search only walks trees whose layers can collide
struct ObjectLayers {
    uint32_t moving;
    uint32_t not_moving;
    uint32_t debris;
};

WorldSettings make_settings(ObjectLayers &out) {
    WorldSettings settings = world_settings::create();
    const uint32_t broadphase_moving = world_settings::add_broadphase_layer(settings);
    const uint32_t broadphase_not_moving = world_settings::add_broadphase_layer(settings);

    out.moving = world_settings::add_object_layer(settings, broadphase_moving);
    out.not_moving = world_settings::add_object_layer(settings, broadphase_not_moving);
    out.debris = world_settings::add_object_layer(settings, broadphase_moving);

    world_settings::enable_collision(settings, out.moving, out.moving);
    world_settings::enable_collision(settings, out.moving, out.not_moving);
    // debris lands on the ground and nothing else
    world_settings::enable_collision(settings, out.debris, out.not_moving);
    return settings;
}
/* SNIPPET_END: layers */

/* SNIPPET_START: listener */
// a contact listener hears each step's pairs and contacts as it finds them, and can reject or
// change them. here pairs with a body whose user data is 7 are rejected, so that body passes
// through everything, and no contact bounces
static bool skip_ghost(ContactListener &, const PairEvent &pair) {
    return pair.user_data_a != 7 && pair.user_data_b != 7;
}

static void no_bounce(ContactListener &, const ContactEvent &, ContactSettings &settings) {
    settings.combined_restitution = 0.0f;
}

ContactListener no_ghost_no_bounce = {
    .on_body_pair_validate = skip_ghost,
    .on_contact_added = no_bounce,
    .on_contact_persisted = no_bounce,
};
/* SNIPPET_END: listener */

/* SNIPPET_START: events */
// a listener can keep what it hears for after the step: here it counts the contacts the step
// found, kept and lost
struct ContactCounts {
    uint32_t added;
    uint32_t persisted;
    uint32_t removed;
};

static ContactCounts &counts(ContactListener &listener) {
    return *static_cast<ContactCounts *>(listener.context);
}

static void count_added(ContactListener &listener, const ContactEvent &, ContactSettings &) {
    counts(listener).added++;
}

static void count_persisted(ContactListener &listener, const ContactEvent &, ContactSettings &) {
    counts(listener).persisted++;
}

static void count_removed(ContactListener &listener, const ContactRemovedEvent &) {
    counts(listener).removed++;
}

void print_counts(const World &world, const ContactCounts &counted) {
    printf("%u added, %u kept, %u removed\n", counted.added, counted.persisted, counted.removed);
    printf("%u bodies active\n", world::get_num_active_bodies(world));
}
/* SNIPPET_END: events */

int main() {
    dispatch::init();

    /* SNIPPET_START: settings */
    ObjectLayers layers;
    WorldSettings settings = make_settings(layers);
    settings.gravity = vec3f::make(0.0f, -20.0f, 0.0f);
    settings.solver.substeps = 8;
    settings.sleeping.time_before_sleep = 1.0f;
    World *world = world::create(settings);

    // a second world from the same settings is independent
    World *preview = world::create(settings);
    /* SNIPPET_END: settings */

    Ref<Shape> ground_shape = box::create({.half_extents = vec3f::make(20.0f, 0.5f, 20.0f)});
    Ref<Shape> ball_shape = sphere::create({.radius = 0.5f});
    rigid_body::create(*world, {
        .shape = ground_shape,
        .object_layer = layers.not_moving,
        .motion_type = MotionType::STATIC,
        .position = vec3f::make(0.0f, -0.5f, 0.0f),
    });
    BodyId ball = rigid_body::create(*world, {
        .shape = ball_shape,
        .object_layer = layers.moving,
        .motion_type = MotionType::DYNAMIC,
        .position = vec3f::make(0.0f, 3.0f, 0.0f),
    });
    BodyId ghost = rigid_body::create(*world, {
        .shape = ball_shape,
        .object_layer = layers.moving,
        .motion_type = MotionType::DYNAMIC,
        .user_data = 7,
        .position = vec3f::make(2.0f, 0.5f, 0.0f),
    });

    /* SNIPPET_START: fixed-step */
    // whatever the frame time, the world advances in steps of 1/60 s. a long frame catches up a
    // few steps at most
    const float step_time = 1.0f / 60.0f;
    const int max_steps_per_frame = 4;
    float accumulator = 0.0f;

    const float frame_times[] = {0.016f, 0.017f, 0.033f, 0.2f};
    for (float frame_time : frame_times) {
        accumulator += frame_time;
        for (int steps = 0; accumulator >= step_time && steps < max_steps_per_frame; steps++) {
            world::step(*world, step_time);
            accumulator -= step_time;
        }
        if (accumulator > step_time) accumulator = 0.0f;
    }
    /* SNIPPET_END: fixed-step */

    /* SNIPPET_START: activation */
    // the listener hears each body join or leave the active list, whatever moved it. a recorder is
    // a listener that keeps what it hears, so you can hand it on later, here after the steps
    BodyActivationRecorder recorder;
    body_activation::init_recorder(recorder);
    world::set_body_activation_listener(*world, &recorder.listener);
    /* SNIPPET_END: activation */

    // the ghost passes through everything, and nothing bounces
    world::set_contact_listener(*world, &no_ghost_no_bounce);
    for (int i = 0; i < 60; i++) world::step(*world, step_time);
    ContactCounts counted = {};
    ContactListener counter = no_ghost_no_bounce;
    counter.on_contact_added = count_added;
    counter.on_contact_persisted = count_persisted;
    counter.on_contact_removed = count_removed;
    counter.context = &counted;
    world::set_contact_listener(*world, &counter);
    world::step(*world, step_time);
    print_counts(*world, counted);
    world::set_contact_listener(*world, &no_ghost_no_bounce);
    for (int i = 61; i < 120; i++) world::step(*world, step_time);
    world::set_contact_listener(*world, nullptr);

    /* SNIPPET_START: activation-flush */
    // the bodies the steps put to sleep and woke, in order
    const auto on_wake = [](BodyActivationListener &, BodyId body, uint64_t) {
        printf("%u woke\n", body_id::index(body));
    };
    const auto on_sleep = [](BodyActivationListener &, BodyId body, uint64_t) {
        printf("%u slept\n", body_id::index(body));
    };
    BodyActivationListener print = {on_wake, on_sleep, nullptr};
    body_activation::flush(recorder, &print);
    world::set_body_activation_listener(*world, nullptr);
    /* SNIPPET_END: activation-flush */

    /* HIDE_START */
    // the ball came to rest on the ground; the ghost, whose pairs were rejected, fell through it
    const bool ball_rests = vec3f::y(rigid_body::get_position(*world, ball)) > 0.45f && vec3f::y(rigid_body::get_position(*world, ball)) < 0.55f;
    if (!ball_rests || vec3f::y(rigid_body::get_position(*world, ghost)) > 0.0f || preview == world) return 1;
    /* HIDE_END */

    world::destroy(preview);
    world::destroy(world);
    ball_shape = nullptr;
    ground_shape = nullptr;
    return 0;
}
