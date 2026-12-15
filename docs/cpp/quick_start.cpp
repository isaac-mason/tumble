/* SNIPPET_START: quick-start */
#include <stdio.h>

#include "tumble/tumble.h"

using namespace tumble;

int main() {
    // register the shape types and their pair functions, once before anything collides
    dispatch::init();

    // one object layer for what moves and one for what does not, each with its own broadphase tree
    WorldSettings settings = world_settings::create();
    const uint32_t broadphase_moving = world_settings::add_broadphase_layer(settings);
    const uint32_t broadphase_not_moving = world_settings::add_broadphase_layer(settings);
    const uint32_t moving = world_settings::add_object_layer(settings, broadphase_moving);
    const uint32_t not_moving = world_settings::add_object_layer(settings, broadphase_not_moving);
    world_settings::enable_collision(settings, moving, moving);
    world_settings::enable_collision(settings, moving, not_moving);

    // the world copies the settings
    World *world = world::create(settings);

    // a static floor with its top at y = 0
    Ref<Shape> floor_shape = box::create({.half_extents = vec3f::make(20.0f, 0.5f, 20.0f)});
    rigid_body::create(*world, {
        .shape = floor_shape,
        .object_layer = not_moving,
        .motion_type = MotionType::STATIC,
        .position = vec3f::make(0.0f, -0.5f, 0.0f),
    });

    // a box and a ball, dropped onto it
    Ref<Shape> box_shape = box::create({.half_extents = vec3f::splat(0.5f)});
    BodyId box = rigid_body::create(*world, {
        .shape = box_shape,
        .object_layer = moving,
        .motion_type = MotionType::DYNAMIC,
        .position = vec3f::make(0.0f, 4.0f, 0.0f),
    });

    Ref<Shape> ball_shape = sphere::create({.radius = 0.5f});
    BodyId ball = rigid_body::create(*world, {
        .shape = ball_shape,
        .object_layer = moving,
        .motion_type = MotionType::DYNAMIC,
        .position = vec3f::make(0.2f, 6.0f, 0.0f),
    });

    // two seconds at 60 steps a second
    for (int i = 0; i < 120; i++) world::step(*world, 1.0f / 60.0f);
    const float box_height = vec3f::y(rigid_body::get_position(*world, box));
    const float ball_height = vec3f::y(rigid_body::get_position(*world, ball));
    printf("box at y %.2f, ball at y %.2f\n", box_height, ball_height);
    /* HIDE_START */
    // the box rests on the floor and the ball on the box or the floor, nothing fell through
    if (box_height < 0.45f || box_height > 0.55f || ball_height < 0.45f) return 1;
    /* HIDE_END */

    // the world frees its bodies. your shapes are freed once nothing uses them
    world::destroy(world);
    ball_shape = nullptr;
    box_shape = nullptr;
    floor_shape = nullptr;
    return 0;
}
/* SNIPPET_END: quick-start */
