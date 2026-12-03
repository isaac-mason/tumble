#include "tumble/physics/body/rigid_body_step.h"

#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/rigid_body.h"

TUMBLE_NAMESPACE_BEGIN

namespace rigid_body_step {

/** the centre of mass moved by step along the allowed translation axes; a locked axis keeps its value bit for bit */
static void move_center_of_mass(BodySim &sim, Vec3f moved) {
    const uint32_t allowed = sim.motion.allowed_degrees_of_freedom & 0b111;
    if (allowed == 0b111) {
        sim.center_of_mass_position = moved;
        return;
    }
    const int32_t x = (allowed & 0b001) ? -1 : 0;
    const int32_t y = (allowed & 0b010) ? -1 : 0;
    const int32_t z = (allowed & 0b100) ? -1 : 0;
    sim.center_of_mass_position = {v4f::select(moved.v, sim.center_of_mass_position.v, v4i::make(x, y, z, z))};
}

void add_position_step(BodySim &sim, Vec3f linear_velocity_times_delta_time) {
    move_center_of_mass(sim, vec3f::add(sim.center_of_mass_position, linear_velocity_times_delta_time));
}

/** the body's rotation turned by the rotation vector, its length about its direction */
static void rotate_by(BodySim &sim, Vec3f angular_velocity_times_delta_time) {
    // the exact rotation, not the first-order R + 1/2 w R dt, which falls apart for a large step (a kinematic ragdoll
    // driven to a new pose); normalized, or drift would make it stop being a rotation
    const float len = vec3f::length(angular_velocity_times_delta_time);
    if (len > 1.0e-6f) {
        const Vec3f axis = vec3f::scale(angular_velocity_times_delta_time, 1.0f / len);
        const Quatf rotation = quatf::set_axis_angle(axis, len);
        sim.quaternion = quatf::normalize(quatf::multiply(rotation, sim.quaternion));
    }
}

void add_rotation_step(BodySim &sim, Vec3f angular_velocity_times_delta_time) {
    rotate_by(sim, angular_velocity_times_delta_time);
}

void derive_transform(const RigidBody &body, BodySim &sim) {
    const Vec3f shape_center_of_mass_in_world_space =
        vec3f::transform_quat(body.shape->center_of_mass, sim.quaternion);
    sim.position = vec3f::subtract(sim.center_of_mass_position, shape_center_of_mass_in_world_space);

    bodies::update_aabb(body, sim);
}

}  // namespace rigid_body_step

TUMBLE_NAMESPACE_END
