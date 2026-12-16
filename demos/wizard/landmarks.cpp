#include "layout.h"
#include "draw_math.h"

using namespace tumble;
using namespace layout;

static BodyId windmill(Village &v) {
    const int first = int(v.chunks.size());
    for (int row = 0; row < 11; ++row) {
        float span = 5 - .16f * row;
        v.chunk({.center = {mill_x, row + .5f, mill_z}, .size = {span, 1, span},
                 .color = row % 4 == 0 ? oak : canvas, .mesh = DRUM});
    }
    for (int row = 0; row < 5; ++row) {
        float span = 5 - row;
        v.chunk({.center = {mill_x, 11.3f + .6f * row, mill_z}, .size = {span, .6f, span},
                 .color = tile, .surface = TILES, .mesh = DRUM});
    }
    v.chunk({.center = {mill_x, 9.5f, mill_z + 2.39f}, .size = {.6f, .6f, 1.22f}, .color = oak});
    v.connect_building(first);
    return v.chunks.back().body;
}

static BodyId belfry(Village &v) {
    const int first = int(v.chunks.size());
    for (int row = 0; row < 7; ++row) {
        for (int column = -2; column <= 2; ++column)
            v.chunk({.center = {bell_x + column, row + .5f, bell_z}, .size = {1, 1, 4},
                     .color = stone[(row + column + 2) % 5], .surface = BRICKS});
    }
    for (float dx : {-2.f, 2.f})
        for (float dz : {-1.7f, 1.7f})
            v.chunk({.center = {bell_x + dx, 9, bell_z + dz}, .size = {.52f, 4, .52f}, .color = oak});
    v.chunk({.center = {bell_x, 11.25f, bell_z}, .size = {5.5f, .5f, 4.5f}, .color = oak});
    BodyId beam = v.chunks.back().body;
    for (int row = 0; row < 6; ++row) {
        float span = 6 - row;
        v.chunk({.center = {bell_x, 11.9f + row * .8f, bell_z}, .size = {span, .8f, span},
                 .color = row == 5 ? gold : teal, .surface = TILES});
    }
    v.connect_building(first);
    return beam;
}

static ConstraintId hinge(Village &v, BodyId frame, BodyId body, Float3 pivot) {
    const Vec3f point = vec3f::load(pivot);
    return hinge_constraint::create(v.world, frame, body, {.point_a = point, .point_b = point,
        .hinge_axis_a = vec3f::axis_z(), .hinge_axis_b = vec3f::axis_z(),
        .normal_axis_a = vec3f::axis_x(), .normal_axis_b = vec3f::axis_x()});
}

static void sails(Village &v, BodyId axle) {
    constexpr Float3 center = {mill_x, 9.5f, mill_z + 3.3f};
    const auto arm = box_shape({1.3f, 5.4f, .22f});
    CompoundShapeSettings::Child blades[4];
    std::vector<Part> parts;
    for (int i = 0; i < 4; ++i) {
        const float angle = i * quarter_turn;
        Float4 rotation = vec::quat_axis_angle({0, 0, 1}, angle);
        Float3 cloth = vec::rotate(rotation, {.42f, 3.6f, 0});
        blades[i] = {.position = vec3f::load(cloth), .quaternion = quatf::set_axis_angle(vec3f::axis_z(), angle), .shape = arm};
        parts.push_back({.center = cloth, .size = {1.3f, 5.4f, .22f}, .color = canvas, .rotation = rotation});
        parts.push_back({.center = vec::rotate(rotation, {0, 3.2f, .12f}), .size = {.22f, 6.4f, .25f},
                         .color = oak, .rotation = rotation});
        for (int j = 1; j <= 6; ++j)
            parts.push_back({.center = vec::rotate(rotation, {.42f, float(j), .15f}), .size = {1.4f, .11f, .14f},
                             .color = pine, .rotation = rotation});
    }
    parts.push_back({.center = {}, .size = {1.3f, 1.3f, 1.3f}, .color = gold, .mesh = BALL});
    auto rotor = v.place(center, {.shape = compound::create({.children = blades, .num_children = 4}), .mass = 120, .parts = parts});
    auto *motor = hinge_constraint::get(v.world, hinge(v, axle, rotor, center));
    motor->motor_settings.max_motor_torque = 1e6f;
    hinge_constraint::set_motor_state(*motor, MotorState::VELOCITY);
    hinge_constraint::set_target_angular_velocity(*motor, -.72f);
}

void Village::landmarks() {
    BodyId axle = windmill(*this);
    BodyId beam = belfry(*this);
    sails(*this, axle);
    constexpr Part bell[] = {
        {.center = {0, .92f, 0}, .size = {.32f, .92f, .32f}, .color = oak},
        {.center = {0, .45f, 0}, .size = {1.33f, 1, 1.33f}, .color = gold, .mesh = BALL},
        {.center = {}, .size = {1.55f, .94f, 1.55f}, .color = gold, .mesh = DRUM},
        {.center = {0, -.5f, 0}, .size = {2.06f, .3f, 2.06f}, .color = 0xe88927, .mesh = DRUM},
        {.center = {0, -.88f, 0}, .size = {.52f, .65f, .52f}, .color = gold, .mesh = BALL},
    };
    BodyId body = place({bell_x, 9.6f, bell_z}, {.shape = box_shape({1.9f, 1.8f, 1.9f}), .mass = 85, .parts = bell});
    hinge(*this, beam, body, {bell_x, 11, bell_z});
    rigid_body::set_angular_velocity(world, body, vec3f::make(0, 0, 1.6f));
}
