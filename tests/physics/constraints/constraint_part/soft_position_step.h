#pragma once

#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/rigid_body_step.h"
#include "tumble/physics/constraints/constraint_part/softness.h"
#include "test.h"

// a soft solve from rest with Softness{baumgarte, 1, 0}, integrated over unit time, is the old baumgarte position step: the
// bodies move by -K^-1 baumgarte C through their inverse masses, their velocities and the part's impulse left as they were

template <typename Part, typename Solve>
bool soft_position_step(const Part &part, RigidBody &a, RigidBody &b, float baumgarte, Solve &&solve) {
    const Vec3f linear_a = a.motion_properties.linear_velocity;
    const Vec3f angular_a = a.motion_properties.angular_velocity;
    const Vec3f linear_b = b.motion_properties.linear_velocity;
    const Vec3f angular_b = b.motion_properties.angular_velocity;
    a.motion_properties.linear_velocity = vec3f::zero();
    a.motion_properties.angular_velocity = vec3f::zero();
    b.motion_properties.linear_velocity = vec3f::zero();
    b.motion_properties.angular_velocity = vec3f::zero();

    Part scratch = part;
    const bool applied = solve(scratch, Softness{baumgarte, 1.0f, 0.0f});

    RigidBody *bodies[2] = {&a, &b};
    for (RigidBody *body : bodies) {
        if (body->motion_type != MotionType::DYNAMIC) continue;
        rigid_body_step::add_position_step(body, body->motion_properties.linear_velocity);
        rigid_body_step::add_rotation_step(body, body->motion_properties.angular_velocity);
    }

    a.motion_properties.linear_velocity = linear_a;
    a.motion_properties.angular_velocity = angular_a;
    b.motion_properties.linear_velocity = linear_b;
    b.motion_properties.angular_velocity = angular_b;
    return applied;
}
