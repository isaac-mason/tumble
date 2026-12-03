#include <stdio.h>

#include "tumble/tumble.h"

using namespace tumble;

/* SNIPPET_START: events */
// the last step's contacts that began and ended, for bodies observing contacts
void print_events(const World &world) {
    const collections::Span<const ContactBeginEvent> begins = world::contact_begin_events(world);
    for (uint32_t i = 0; i < begins.length; i++) {
        const ContactBeginEvent &begin = begins[i];
        const uint32_t a = body_id::index(begin.body_id_a);
        const uint32_t b = body_id::index(begin.body_id_b);
        printf("began: body %u touches body %u\n", a, b);
    }
    const collections::Span<const ContactEndEvent> ends = world::contact_end_events(world);
    for (uint32_t i = 0; i < ends.length; i++) {
        const ContactEndEvent &end = ends[i];
        const uint32_t a = body_id::index(end.body_id_a);
        const uint32_t b = body_id::index(end.body_id_b);
        printf("ended: body %u and body %u\n", a, b);
    }
}
/* SNIPPET_END: events */

/* SNIPPET_START: data */
// what a body touches now, as the last step left it
void print_touching(const World &world, BodyId body) {
    BodyContactData touching[8];
    const uint32_t count = rigid_body::get_contact_data(touching, 8, world, body);
    for (uint32_t i = 0; i < count; i++) {
        const BodyContactData &contact = touching[i];
        const uint32_t other = body_id::index(contact.other_body_id);
        printf("touching body %u, %u points\n", other, contact.num_points);
    }
}
/* SNIPPET_END: data */

int main() {
    dispatch::init();
    WorldSettings settings = world_settings::create();
    const uint32_t moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    const uint32_t not_moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, moving, moving);
    world_settings::enable_collision(settings, moving, not_moving);
    World *world = world::create(settings);
    Ref<Shape> ground_shape = box::create({.half_extents = vec3f::make(20.0f, 0.5f, 20.0f)});
    Ref<Shape> ball_shape = sphere::create({.radius = 0.5f});
    rigid_body::create(*world, {
        .shape = ground_shape,
        .object_layer = not_moving,
        .motion_type = MotionType::STATIC,
        .position = vec3f::make(0.0f, -0.5f, 0.0f),
    });

    /* SNIPPET_START: observe */
    // manifolds of a body observing contacts give events. observe the few a game reacts to
    BodyId ball = rigid_body::create(*world, {
        .shape = ball_shape,
        .object_layer = moving,
        .motion_type = MotionType::DYNAMIC,
        .position = vec3f::make(0.0f, 2.0f, 0.0f),
        .restitution = 0.6f,
        .observes_contacts = true,
    });
    /* SNIPPET_END: observe */

    /* HIDE_START */
    uint32_t began = 0;
    uint32_t ended = 0;
    bool printed = false;
    for (int i = 0; i < 120; i++) {
        world::step(*world, 1.0f / 60.0f);
        began += world::contact_begin_events(*world).length;
        ended += world::contact_end_events(*world).length;
        if (!printed && world::contact_begin_events(*world).length > 0) {
            print_events(*world);
            print_touching(*world, ball);
            printed = true;
        }
    }
    // the ball bounced: it touched the ground, left it in the air, and touched it again
    if (began < 2 || ended < 1 || vec3f::y(rigid_body::get_position(*world, ball)) > 0.6f) return 1;
    /* HIDE_END */

    world::destroy(world);
    ball_shape = nullptr;
    ground_shape = nullptr;
    return 0;
}
