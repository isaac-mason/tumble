#pragma once

#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/body_sim.h"
#include "test.h"

inline void rotate_by_axis_angle(BodySim &sim, Vec3f angular_velocity_times_delta_time) {
    const float len = vec3f::length(angular_velocity_times_delta_time);
    if (len > 1.0e-6f) {
        const Vec3f axis = vec3f::scale(angular_velocity_times_delta_time, 1.0f / len);
        const Quatf rotation = quatf::set_axis_angle(axis, len);
        sim.quaternion = quatf::normalize(quatf::multiply(rotation, sim.quaternion));
    }
}
