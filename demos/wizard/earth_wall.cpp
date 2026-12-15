#include "village.h"
#include "draw_math.h"

#include <algorithm>

using namespace tumble;

static void raise(Village &v) {
    const Float3 forward = {sinf(v.view.yaw), 0, -cosf(v.view.yaw)};
    const Float3 across = {-forward.z, 0, forward.x};
    const Float3 hit = v.target().point;
    const float reach = std::clamp(vec::dot(vec::subtract(hit, v.eye()), forward) - 1.6f, 3.f, 26.f);
    Float3 center = vec::scale_and_add(v.eye(), forward, reach);
    center.y = 0;
    v.lights.wall = {.center = center, .radius = 4, .tick = v.tick};
    auto shape = box_shape(stone_size);
    for (int row = 0; row < 4; ++row) {
        for (int column = -3; column <= 3; ++column) {
            Stone &stone = v.stones[v.raised++ % MAX_STONES];
            if (stone.body != NONE) rigid_body::remove(v.world, stone.body);
            Float3 goal = vec::scale_and_add(center, across, column * (stone_size.x + .02f));
            goal.y = (row + .5f) * stone_size.y + .02f;
            Vec3f start = vec3f::make(goal.x, goal.y - 3.5f, goal.z);
            BodyId body = rigid_body::create(v.world, {.shape = shape, .object_layer = v.moving,
                .motion_type = MotionType::KINEMATIC, .position = start,
                .quaternion = quatf::set_axis_angle(vec3f::axis_y(), -v.view.yaw), .friction = .8f, .mass = 115});
            stone = {.body = body, .goal = goal, .start = v.tick};
        }
    }
}

void Village::earth_wall(bool cast) {
    if (cast) raise(*this);
    for (const Stone &stone : stones) {
        const uint32_t age = tick - stone.start;
        if (stone.body == NONE || age > RISE) continue;
        if (age == RISE) {
            rigid_body::set_motion_type(world, stone.body, MotionType::DYNAMIC, true);
            rigid_body::set_linear_velocity(world, stone.body, vec3f::zero());
            continue;
        }
        const float left = 1 - float(age + 1) / RISE;
        Float3 p = stone.goal;
        p.y -= 3.5f * left * left;
        rigid_body::move_kinematic(world, stone.body, vec3f::load(p), rigid_body::get_quaternion(world, stone.body), STEP);
    }
}
