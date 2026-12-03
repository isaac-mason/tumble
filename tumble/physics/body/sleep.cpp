#include "tumble/physics/body/sleep.h"

#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/world.h"

TUMBLE_NAMESPACE_BEGIN

namespace sleep {

/** column i of the rotation matrix of q, straight from the quaternion */
static Vec3f rotation_axis(Quatf q, int i) {
    const float qx = quatf::x(q), qy = quatf::y(q), qz = quatf::z(q), qw = quatf::w(q);
    if (i == 0) return vec3f::make(1.0f - 2.0f * (qy * qy + qz * qz), 2.0f * (qx * qy + qw * qz), 2.0f * (qx * qz - qw * qy));
    if (i == 1) return vec3f::make(2.0f * (qx * qy - qw * qz), 1.0f - 2.0f * (qx * qx + qz * qz), 2.0f * (qy * qz + qw * qx));
    return vec3f::make(2.0f * (qx * qz + qw * qy), 2.0f * (qy * qz - qw * qx), 1.0f - 2.0f * (qx * qx + qy * qy));
}

void get_sleep_test_points(Vec3f out_points[3], const RigidBody &body, const BodySim &sim) {
    // center of mass is the first position
    const Vec3f com = sim.center_of_mass_position;
    out_points[0] = com;

    // half-sizes of shape AABB
    const AABox &shape_aabb = body.shape->aabb;
    const float extents[3] = {(vec3f::x(shape_aabb.max) - vec3f::x(shape_aabb.min)) * 0.5f, (vec3f::y(shape_aabb.max) - vec3f::y(shape_aabb.min)) * 0.5f,
                              (vec3f::z(shape_aabb.max) - vec3f::z(shape_aabb.min)) * 0.5f};

    // the two largest extents pick the two rotated axes to test, along the rotation's columns. the smallest extent's
    // index, ties going to the later axis but z only when strictly smallest (a cube tests x and z)
    const float ex = extents[0], ey = extents[1], ez = extents[2];
    const int lowest = ex < ey ? (ez < ex ? 2 : 0) : (ez < ey ? 2 : 1);
    const int first = lowest == 0 ? 1 : 0;
    const int second = lowest == 2 ? 1 : 2;
    out_points[1] = vec3f::scale_and_add(com, rotation_axis(sim.quaternion, first), extents[first]);
    out_points[2] = vec3f::scale_and_add(com, rotation_axis(sim.quaternion, second), extents[second]);
}

void reset_sleep_test_spheres(MotionProperties &motion_properties, const Vec3f points[3]) {
    for (int i = 0; i < 3; i++) {
        vec3f::store(motion_properties.sleep_test_spheres[i].center, points[i]);
        motion_properties.sleep_test_spheres[i].radius = 0.0f;
    }
    motion_properties.sleep_test_timer = 0.0f;
}

/**
 * grows the sphere just enough to hold the point: its diameter becomes the old radius plus the point's distance, and the
 * centre moves toward the point, so a body drifting one way is measured by half its travel
 */
static void encapsulate_point(Spheref &sphere, Vec3f point) {
    const Vec3f center = vec3f::load(sphere.center);
    const Vec3f to_point = vec3f::subtract(point, center);
    const float distance_sq = vec3f::squared_length(to_point);
    if (distance_sq > sphere.radius * sphere.radius) {
        const float distance = scalar::sqrt(distance_sq);
        const float radius = 0.5f * (sphere.radius + distance);
        vec3f::store(sphere.center, vec3f::scale_and_add(center, to_point, (radius - sphere.radius) / distance));
        sphere.radius = radius;
    }
}

bool update_sleep_state(const RigidBody &body, BodySim &sim, float delta_time, float max_movement, float time_before_sleep) {
    MotionProperties &mp = sim.motion;

    // sensors and bodies with allow_sleeping=false never sleep
    if (!mp.allow_sleeping || body.sensor) {
        return false;  // cannot sleep
    }

    // get current test points
    Vec3f points[3];
    get_sleep_test_points(points, body, sim);

    // check if any sphere exceeds max movement
    for (int i = 0; i < 3; i++) {
        Spheref &sphere = mp.sleep_test_spheres[i];

        encapsulate_point(sphere, points[i]);

        // if exceeded threshold, reset and return cannot sleep
        if (sphere.radius > max_movement) {
            reset_sleep_test_spheres(mp, points);
            return false;
        }
    }

    // accumulate sleep time
    mp.sleep_test_timer += delta_time;
    return mp.sleep_test_timer >= time_before_sleep;  // can sleep
}

void reset_sleep_timer(Bodies &bodies, const RigidBody &body) {
    if (body.motion_type != MotionType::DYNAMIC) {
        return;
    }

    BodySim &sim = bodies::sim(bodies, body);
    Vec3f points[3];
    get_sleep_test_points(points, body, sim);
    reset_sleep_test_spheres(sim.motion, points);
}

void notify_activated(const Bodies &bodies, const RigidBody &body) {
    BodyActivationListener *listener = bodies.activation_listener;
    if (listener != nullptr && listener->on_body_activated != nullptr) listener->on_body_activated(*listener, body.id, body.user_data);
}

void notify_deactivated(const Bodies &bodies, const RigidBody &body) {
    BodyActivationListener *listener = bodies.activation_listener;
    if (listener != nullptr && listener->on_body_deactivated != nullptr) listener->on_body_deactivated(*listener, body.id, body.user_data);
}

void wake(World &world, RigidBody *body) {
    if (body->motion_type == MotionType::STATIC) return;

    // so it does not go straight back to sleep
    reset_sleep_timer(world.bodies, *body);

    if (body->set_index == solver_set::AWAKE) return;
    if (body->set_index >= solver_set::FIRST_SLEEPING) {
        islands::wake_set(world, body->set_index);
        return;
    }
    solver_sets::move_body(world.bodies, *body, solver_set::AWAKE);
    notify_activated(world.bodies, *body);
}

void sleep_into(Bodies &bodies, RigidBody *body, uint32_t set_index) {
    if (body->set_index != solver_set::AWAKE) return;
    solver_sets::move_body(bodies, *body, set_index);
    bodies.deactivated_body_indices.push(body->index);
    notify_deactivated(bodies, *body);
}

void sleep(World &world, RigidBody *body) {
    if (body->set_index != solver_set::AWAKE) return;
    if (body->island.island == islands::NONE) {
        islands::sleep_lone_body(world, *body);
    } else {
        islands::sleep_body(world, *body);
    }
}

}  // namespace sleep

TUMBLE_NAMESPACE_END
