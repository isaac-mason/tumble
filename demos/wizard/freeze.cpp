#include "village.h"

using namespace tumble;

void Village::freeze(bool cast) {
    Zone &ice = lights.ice;
    if (ice.tick) {
        if (!cast && tick - ice.tick < 240) return;
        for (const Frozen &item : frozen) {
            if (!rigid_body::is_valid(world, item.body)) continue;
            rigid_body::set_motion_type(world, item.body, MotionType::DYNAMIC, true);
            rigid_body::set_linear_velocity(world, item.body, item.linear);
            rigid_body::set_angular_velocity(world, item.body, item.angular);
        }
        frozen.clear();
        ice = {};
        return;
    }
    if (!cast) return;
    ice = {.center = target().point, .radius = 10, .tick = tick};
    for (BodyId body : nearby(ice)) {
        if (rigid_body::get_motion_type(world, body) != MotionType::DYNAMIC) continue;
        frozen.push_back({.body = body, .linear = rigid_body::get_linear_velocity(world, body),
                          .angular = rigid_body::get_angular_velocity(world, body)});
        rigid_body::set_motion_type(world, body, MotionType::KINEMATIC, true);
        rigid_body::set_linear_velocity(world, body, vec3f::zero());
        rigid_body::set_angular_velocity(world, body, vec3f::zero());
    }
}
