#include <stdio.h>
#include <string.h>

#include "tumble/tumble.h"

using namespace tumble;

/** the pile's hash, the same natively, in the wasm, and through the js package */
static constexpr uint32_t PILE_HASH = 0xbc63abb9u;

static constexpr int PILE_BODIES = 21;

static World *make_pile(Shape *ground_shape, Shape *ball_shape, BodyId (&ids)[PILE_BODIES]) {
    WorldSettings settings = world_settings::create();
    const uint32_t moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    const uint32_t not_moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, moving, moving);
    world_settings::enable_collision(settings, moving, not_moving);
    World *world = world::create(settings);
    ids[0] = rigid_body::create(*world, {
        .shape = ground_shape,
        .object_layer = not_moving,
        .motion_type = MotionType::STATIC,
        .position = vec3f::make(0.0f, -0.5f, 0.0f),
    });
    for (int i = 0; i < 20; i++) {
        // offsets exact in every float type, so js builds the same pile
        const float x = 0.0625f * (float)(i % 3);
        const float y = 0.625f + 1.125f * (float)i;
        const float z = 0.03125f * (float)(i % 4);
        ids[1 + i] = rigid_body::create(*world, {
            .shape = ball_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(x, y, z),
        });
    }
    return world;
}

int main() {
    dispatch::init();
    Ref<Shape> ground_shape = box::create({.half_extents = vec3f::make(10.0f, 0.5f, 10.0f)});
    Ref<Shape> ball_shape = sphere::create({.radius = 0.45f});

    /* SNIPPET_START: replay */
    // the same scene, built in the same order and stepped the same way, gives exactly the same
    // result. this holds in another world, another run, another machine, or the browser
    BodyId first_ids[PILE_BODIES], second_ids[PILE_BODIES];
    World *first = make_pile(ground_shape, ball_shape, first_ids);
    World *second = make_pile(ground_shape, ball_shape, second_ids);
    for (int i = 0; i < 300; i++) {
        world::step(*first, 1.0f / 60.0f);
        world::step(*second, 1.0f / 60.0f);
    }
    bool same = true;
    for (int i = 0; i < PILE_BODIES; i++) {
        const Vec3f a_position = rigid_body::get_position(*first, first_ids[i]);
        const Vec3f b_position = rigid_body::get_position(*second, second_ids[i]);
        const Quatf a_quaternion = rigid_body::get_quaternion(*first, first_ids[i]);
        const Quatf b_quaternion = rigid_body::get_quaternion(*second, second_ids[i]);
        if (memcmp(&a_position, &b_position, sizeof(Vec3f)) != 0) same = false;
        if (memcmp(&a_quaternion, &b_quaternion, sizeof(Quatf)) != 0) same = false;
    }
    printf("%s\n", same ? "bit for bit the same" : "they differ");
    /* SNIPPET_END: replay */
    /* HIDE_START */
    if (!same) return 1;
    // the pile's poses, hashed as js/docs/determinism.ts hashes them: the js package must give the same bits
    uint32_t hash = 2166136261u;
    const auto word = [&hash](uint32_t w) {
        for (int k = 0; k < 4; k++) {
            hash ^= (w >> (k * 8)) & 0xffu;
            hash *= 16777619u;
        }
    };
    for (int i = 0; i < PILE_BODIES; i++) {
        const Vec3f position = rigid_body::get_position(*first, first_ids[i]);
        const Quatf quaternion = rigid_body::get_quaternion(*first, first_ids[i]);
        const float values[7] = {vec3f::x(position),   vec3f::y(position),   vec3f::z(position),  quatf::x(quaternion),
                                 quatf::y(quaternion), quatf::z(quaternion), quatf::w(quaternion)};
        for (float value : values) {
            uint32_t bits;
            memcpy(&bits, &value, sizeof bits);
            word(bits);
        }
    }
    printf("pile 0x%08x\n", hash);
    if (hash != PILE_HASH) return 1;
    /* HIDE_END */

    world::destroy(first);
    world::destroy(second);
    ball_shape = nullptr;
    ground_shape = nullptr;
    return 0;
}
