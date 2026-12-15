#pragma once

#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/broadphase/broadphase.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/pairs.h"
#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/capsule.h"
#include "tumble/physics/shapes/dispatch.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/physics/update.h"
#include "tumble/physics/world.h"
#include "physics/event_log.h"
#include "test.h"

constexpr float WORLD_TEST_DELTA_TIME = 1.0f / 60.0f;

/** a soft step's integration of one axis from velocity and position over the world's substeps: accelerate, damp, move */
inline void substep_motion(float &velocity, float &position, float acceleration, float damping, float delta_time, uint32_t substeps) {
    const float substep_time = delta_time / (float)substeps;
    for (uint32_t i = 0; i < substeps; i++) {
        velocity = (velocity + acceleration * substep_time) * (1.0f - damping * substep_time);
        position += velocity * substep_time;
    }
}

/** a moving and a not moving layer */
struct WorldScene {
    World *world;
    uint32_t moving;
    uint32_t not_moving;
};

inline WorldSettings make_world_test_settings(uint32_t &out_moving, uint32_t &out_not_moving) {
    WorldSettings settings = world_settings::create();
    const uint32_t broadphase_moving = world_settings::add_broadphase_layer(settings);
    const uint32_t broadphase_not_moving = world_settings::add_broadphase_layer(settings);
    out_moving = world_settings::add_object_layer(settings, broadphase_moving);
    out_not_moving = world_settings::add_object_layer(settings, broadphase_not_moving);
    world_settings::enable_collision(settings, out_moving, out_moving);
    world_settings::enable_collision(settings, out_moving, out_not_moving);
    return settings;
}

/** a world over the two layers; `tune` adjusts the settings first */
inline WorldScene make_world_scene(TestCtx &ctx, void (*tune)(WorldSettings &) = nullptr) {
    dispatch::init();
    WorldScene scene = {};
    WorldSettings settings = make_world_test_settings(scene.moving, scene.not_moving);
    if (tune != nullptr) tune(settings);
    scene.world = world::create(settings);
    CHECK(ctx, scene.world != nullptr);
    step_events(*scene.world);
    return scene;
}

inline void release_world_scene(WorldScene &scene) { world::destroy(scene.world); }

inline RigidBodySettings body_settings(Shape *shape, uint32_t object_layer, MotionType motion_type, const Float3 &position) {
    RigidBodySettings settings;
    settings.shape = shape;
    settings.object_layer = object_layer;
    settings.motion_type = motion_type;
    settings.position = vec3f::load(position);
    return settings;
}

inline BodyId add_body(WorldScene &scene, Shape *shape, MotionType motion_type, const Float3 &position) {
    const uint32_t layer = motion_type == MotionType::STATIC ? scene.not_moving : scene.moving;
    return rigid_body::create(*scene.world, body_settings(shape, layer, motion_type, position));
}

inline void step_world(World &world, float delta_time = WORLD_TEST_DELTA_TIME) { world::step(world, delta_time); }

/** the manifold record a contact event reports */
inline Manifold &manifold_of(World &world, const ContactEvent &event) {
    return *contacts::find_manifold(world.contacts, world.contacts.contacts[(uint32_t)event.contact_index], event.sub_shape_id_a, event.sub_shape_id_b);
}

/** the contact's first manifold record */
inline Manifold &first_manifold(World &world, uint32_t contact_index) {
    return contacts::manifolds_of(world.contacts, world.contacts.contacts[contact_index])[0];
}

/** the manifolds of the contact of the two bodies, 0 when there is no contact */
inline uint32_t pair_contact_count(const World &world, BodyId a, BodyId b) {
    const int32_t index = contacts::find_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    return index == contacts::INVALID_CONTACT_KEY ? 0 : world.contacts.contacts[(uint32_t)index].manifold_count;
}

/** the live manifolds of a body, through its contact edges */
inline uint32_t body_contact_count(const World &world, BodyId body_id) {
    uint32_t count = 0;
    int32_t key = bodies::get(world.bodies, body_id)->head_pair_key;
    while (key != contacts::INVALID_CONTACT_KEY) {
        const Contacts::Contact &contact = world.contacts.contacts[(uint32_t)contacts::edge_contact(key)];
        count += contact.manifold_count;
        key = contact.edges[contacts::edge_side(key)].next;
    }
    return count;
}

/** whether the body index is in this step's moved buffer */
