#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/constraints/constraint_id.h"
#include "tumble/physics/constraints/contact_settings.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

/** two bodies whose bounds overlap, before the narrowphase: a lower motion type first, then a lower id */
struct PairEvent {
    uint32_t body_index_a;
    uint32_t body_index_b;
    BodyId body_id_a;
    BodyId body_id_b;
    uint64_t user_data_a;
    uint64_t user_data_b;
    /** the pair's persistent contact, stable for the step */
    int32_t contact_index;
};

/** a contact the narrowphase made or kept, with its manifold */
struct ContactEvent {
    /** the pair's contact, and the manifold's place among its manifolds */
    int32_t contact_index;
    uint32_t manifold_index;
    uint32_t body_index_a;
    uint32_t body_index_b;
    BodyId body_id_a;
    BodyId body_id_b;
    uint64_t user_data_a;
    uint64_t user_data_b;
    SubShapeId sub_shape_id_a;
    SubShapeId sub_shape_id_b;
    int32_t material_id_a;
    int32_t material_id_b;
    /** unit, world space, from a to b */
    Vec3f normal;
    float penetration;
    uint32_t num_points;
    /** world space */
    Vec3f points_a[manifold::MAX_CONTACT_POINTS];
    Vec3f points_b[manifold::MAX_CONTACT_POINTS];
};

/** a contact that was there last step and is gone; the bodies may be gone too */
struct ContactRemovedEvent {
    BodyId body_id_a;
    BodyId body_id_b;
    SubShapeId sub_shape_id_a;
    SubShapeId sub_shape_id_b;
};

/** a manifold of a body observing contacts that began touching: new, and kept by the listener */
struct ContactBeginEvent {
    BodyId body_id_a;
    BodyId body_id_b;
    SubShapeId sub_shape_id_a;
    SubShapeId sub_shape_id_b;
    int32_t contact_index;
};

/** a manifold reported in a begin event that is gone; the bodies may be gone too */
struct ContactEndEvent {
    BodyId body_id_a;
    BodyId body_id_b;
    SubShapeId sub_shape_id_a;
    SubShapeId sub_shape_id_b;
};

/** a joint whose constraint force or torque reached its threshold this step */
struct JointEvent {
    ConstraintId constraint_id;
    uint64_t user_data;
};

struct ContactListener;
/** false and the pair does not collide this step: no contacts, and the ones it had are removed */
typedef bool (*OnBodyPairValidate)(ContactListener &listener, const PairEvent &pair);
/** false drops the contact from this step's solve; called before on_contact_added or on_contact_persisted */
typedef bool (*OnContactValidate)(ContactListener &listener, const ContactEvent &contact);
/** the settings are what its constraint is built from: the combined material, no scales, no surface velocity */
typedef void (*OnContactAdded)(ContactListener &listener, const ContactEvent &contact, ContactSettings &settings);
typedef void (*OnContactPersisted)(ContactListener &listener, const ContactEvent &contact, ContactSettings &settings);
/** the bodies may be gone; a removed body's contacts are reported by the next step */
typedef void (*OnContactRemoved)(ContactListener &listener, const ContactRemovedEvent &removed);

/**
 * hears a step's pairs and contacts as it finds them, inside the step: read the world, do not change it. any callback
 * may be null, and a step with none set builds no events
 */
struct ContactListener {
    OnBodyPairValidate on_body_pair_validate;
    OnContactValidate on_contact_validate;
    OnContactAdded on_contact_added;
    OnContactPersisted on_contact_persisted;
    OnContactRemoved on_contact_removed;
    void *context;
};

struct WorldEvents {
    ContactListener *listener;
    /** by the solve, in the solve's order */
    collections::Array<JointEvent> joints;
    /** manifolds that began touching this step, one side observing contacts, in the order the narrowphase kept them */
    collections::Array<ContactBeginEvent> contact_begins;
    /** manifolds that stopped, as the listener hears them removed, and the ones removed since the last step */
    collections::Array<ContactEndEvent> contact_ends;
};

namespace events {

inline WorldEvents create_events() {
    WorldEvents e = {};
    return e;
}

inline bool reports_contacts(const WorldEvents &events) {
    const ContactListener *listener = events.listener;
    return listener != nullptr && (listener->on_contact_validate != nullptr || listener->on_contact_added != nullptr ||
                                   listener->on_contact_persisted != nullptr);
}

/** whether the listener has a callback the collide makes, each of which runs on the calling thread in pair order */
inline bool has_collide_hooks(const WorldEvents &events) {
    const ContactListener *listener = events.listener;
    return listener != nullptr && (listener->on_body_pair_validate != nullptr || listener->on_contact_validate != nullptr ||
                                   listener->on_contact_added != nullptr || listener->on_contact_persisted != nullptr ||
                                   listener->on_contact_removed != nullptr);
}

/** false when the listener rejects the contact; the settings as its added or persisted hook left them */
inline bool report_contact(WorldEvents &events, bool persisted, const ContactEvent &contact, ContactSettings &settings) {
    ContactListener &listener = *events.listener;
    if (listener.on_contact_validate != nullptr && !listener.on_contact_validate(listener, contact)) return false;
    const OnContactAdded hook = persisted ? listener.on_contact_persisted : listener.on_contact_added;
    if (hook != nullptr) hook(listener, contact, settings);
    return true;
}

}  // namespace events

TUMBLE_NAMESPACE_END
