#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/motion_properties.h"

TUMBLE_NAMESPACE_BEGIN

struct RigidBody;

namespace sleep {

/** an index that names no place in the awake set, and no island */
constexpr uint32_t INACTIVE_BODY_INDEX = 0xffffffffu;

/** the centre of mass, and it plus the largest and the second largest bounding box axes */
void get_sleep_test_points(Vec3f out_points[3], const RigidBody &body, const BodySim &sim);

/** centred on the points, radius 0 */
void reset_sleep_test_spheres(MotionProperties &motion_properties, const Vec3f points[3]);

/** true if the body can sleep */
bool update_sleep_state(const RigidBody &body, BodySim &sim, float delta_time, float max_movement, float time_before_sleep);

/** when a body wakes or its velocity is set */
void reset_sleep_timer(Bodies &bodies, const RigidBody &body);

/** the activation listener told that the body joined the awake set */
void notify_activated(const Bodies &bodies, const RigidBody &body);

/**
 * the only way into the awake set: a dynamic or kinematic body's sleep timer reset, and, if it was in another set,
 * appended to the awake set and the activation listener told. a static body is left as it is
 */
void wake(Bodies &bodies, RigidBody *body);

/**
 * a body of the awake set into a new sleeping set of its own: its velocities zeroed and the activation listener told. a
 * body out of the awake set is left as it is
 */
void sleep(Bodies &bodies, RigidBody *body);

/** as sleep, into the sleeping set `set_index`, which the bodies of one island share */
void sleep_into(Bodies &bodies, RigidBody *body, uint32_t set_index);

}  // namespace sleep

TUMBLE_NAMESPACE_END
