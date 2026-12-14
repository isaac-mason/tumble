#include "store.h"

#include <cmath>

using namespace tumble;

static uint32_t rgba(uint32_t rgb) { return 0xff000000 | (rgb & 255) << 16 | (rgb & 0xff00) | (rgb >> 16); }

void Store::decorate(Float3 p, Float3 size, uint32_t color, Mesh mesh) {
    objects.push_back({body_id::INVALID_BODY_ID, {p, {0, 0, 0, 1}, size, rgba(color), mesh}});
}

BodyId Store::spawn(Shape *shape, Float3 p, float mass, MotionQuality quality) {
    ++bodies;
    RigidBodySettings body{};
    body.shape = shape;
    body.position = vec3f::load(p);
    body.object_layer = mass ? moving : fixed;
    body.motion_type = mass ? MotionType::DYNAMIC : MotionType::STATIC;
    body.motion_quality = mass ? quality : MotionQuality::DISCRETE;
    body.mass = mass ? mass : -1;
    body.friction = 0.42f;
    body.restitution = mass ? 0.28f : 0;
    body.angular_damping = 0.6f;
    return rigid_body::create(world, body);
}

void Store::attach(BodyId body, size_t begin) {
    for (size_t i = begin; i < objects.size(); ++i)
        objects[i].body = body;
    rigid_body::sleep(world, body);
}

BodyId Store::product(Shape *shape, Float3 p, Float3 size, uint32_t color, Mesh mesh, float mass) {
    BodyId body = spawn(shape, p, mass);
    objects.push_back({body, {{}, {0, 0, 0, 1}, size, rgba(color), mesh}});
    rigid_body::sleep(world, body);
    return body;
}

static Ref<Shape> block(Float3 size) { return box::create({.half_extents = vec3f::scale(vec3f::load(size), 0.5f)}); }

void Store::build() {
    interior();
    auto fixture = [&](Float3 p, Float3 size, uint32_t color, Mesh mesh = CUBE) {
        spawn(block(size), p, 0);
        decorate(p, size, color, mesh);
    };
    fixture({0, -0.5f, 0}, {52, 1, 64}, 0xffebce, FLOOR);
    for (float side : {-1.f, 1.f}) {
        fixture({side * 25, 5, 0}, {1, 10, 64}, 0x8ad6cc);
        fixture({0, 5, side * 31}, {51, 10, 1}, 0x8ad6cc);
    }
    BodyId ceiling = spawn(block({50, .4f, 62}), {0, 10.2f, 0}, 0);
    Ref<Shape> sign = block({2.72f, 1.75f, .18f});
    for (int aisle = 0; aisle < 6; aisle++) {
        float x = (aisle - 2.5f) * 7;
        BodyId body = spawn(sign, {x, 7, 16.5f}, 9);
        Vec3f pivot = vec3f::make(x, 10, 16.5f);
        hinge_constraint::create(world, ceiling, body,
                                 {.point_a = pivot,
                                  .point_b = pivot,
                                  .hinge_axis_a = vec3f::axis_x(),
                                  .hinge_axis_b = vec3f::axis_x(),
                                  .normal_axis_a = vec3f::axis_y(),
                                  .normal_axis_b = vec3f::axis_y(),
                                  .limits_min = -1.1f,
                                  .limits_max = 1.1f});
        size_t first = objects.size();
        sign_details(aisle);
        attach(body, first);
    }
    Ref<Shape> fridge = block({2, 3.6f, 1.4f});
    for (int i = -10; i <= 10; ++i) {
        size_t first = objects.size();
        BodyId body = product(fridge, {2.1f * i, 1.8f, -29.4f}, {2, 3.6f, 1.4f}, 0xb9dcfa, FRIDGE, 140);
        fixtures.push_back({body, first, objects.size(), objects.size(), {1, 1.8f, .7f}});
    }
    Ref<Shape> counter = block({2, 1.5f, 5});
    Ref<Shape> till = block({1, .88f, .7f});
    for (float x : {-18.f, -12.f, -6.f, 6.f, 12.f, 18.f}) {
        BodyId body = spawn(counter, {x, .75f, 24}, 125);
        size_t first = objects.size();
        checkout_details();
        attach(body, first);
        size_t stock = objects.size();
        BodyId terminal = spawn(till, {x, 1.94f, 25}, 8);
        register_details();
        attach(terminal, stock);
        fixtures.push_back({body, first, stock, stock + 1, {1, .75f, 2.5f}});
    }

    Ref<Shape> board = block({1.2f, 0.09f, 5.7f});
    Ref<Shape> back = block({0.12f, 3.4f, 5.7f});
    constexpr float pitch = 0.73f;
    Ref<Shape> end_panel = block({1.21f, 3.4f, 0.1f});
    CompoundShapeSettings::Child parts[8];
    parts[6] = {vec3f::make(0, 1.7f, -2.9f), quatf::identity(), end_panel};
    parts[7] = {vec3f::make(0, 1.7f, 2.9f), quatf::identity(), end_panel};
    parts[0] = {vec3f::make(0, 1.7f, 0), quatf::identity(), back};
    for (int i = 0; i < 5; ++i)
        parts[i + 1] = {vec3f::make(0, 0.21f + pitch * i, 0), quatf::identity(), board};
    Ref<Shape> rack = compound::create({parts, 8});
    Ref<Shape> can = cylinder::create({.half_height = 0.23f, .radius = 0.17f, .sides = 8});
    Ref<Shape> carton = block({0.32f, 0.57f, 0.32f});
    Ref<Shape> bottle = capsule::create({.half_height_of_cylinder = 0.15f, .radius = 0.14f});
    Ref<Shape> fruit = sphere::create({.radius = 0.18f});
    Ref<Shape> cereal = block({0.32f, 0.56f, 0.36f});
    const uint32_t colors[] = {0xf44b48, 0xffbc35, 0x45bf9e, 0x4694ef, 0xfd7643};
    for (int aisle = 0; aisle < 6; ++aisle) {
        float x = (aisle - 2.5f) * 7;
        for (int section = 0; section < 4; ++section) {
            float z = (section - 1.5f) * 9;
            BodyId shelf = spawn(rack, {x, 0, z}, 185, MotionQuality::DISCRETE);
            size_t details = objects.size();
            rack_details();
            attach(shelf, details);
            size_t stock = objects.size();
            for (int level = 0; level < 5; ++level) {
                float y = 0.21f + pitch * level;
                int type = (aisle + level + section) % 5;
                for (float side : {-1.f, 1.f}) {
                    for (int i = 0; i < 14; ++i) {
                        float a = x + side * 0.53f, b = z + (i - 6.5f) * 0.4f, h = y + 0.046f;
                        uint32_t color = colors[(section + level + i / 5) % 5];
                        switch (type) {
                        case 0:
                            product(can, {a, h + 0.23f, b}, {0.34f, 0.46f, 0.34f}, color, CAN);
                            break;
                        case 1:
                            product(carton, {a, h + 0.285f, b}, {0.32f, 0.57f, 0.32f}, color, CARTON);
                            break;
                        case 2:
                            product(fruit, {a, h + 0.18f, b}, {0.36f, 0.36f, 0.36f}, 0xf14133, APPLE);
                            break;
                        case 3:
                            product(bottle, {a, h + 0.29f, b}, {0.28f, 0.58f, 0.28f}, color, BOTTLE);
                            break;
                        case 4:
                            product(cereal, {a, h + 0.28f, b}, {0.32f, 0.56f, 0.36f}, color, CEREAL);
                            break;
                        }
                    }
                }
            }
            fixtures.push_back({shelf, details, stock, objects.size(), {.61f, 1.7f, 2.95f}, true});
        }
    }

    for (int row = 0; row < 10; ++row) {
        for (int i = 0; i < 18 - row; ++i) {
            for (int j = 0; j < 3; ++j) {
                displays[0].push_back(product(can, {(i - (17 - row) * 0.5f) * 0.344f, 0.23f + 0.46f * row, 9 + (j - 1) * 0.344f},
                                              {0.34f, 0.46f, 0.34f}, colors[row % 2], CAN));
            }
        }
    }
    Ref<Shape> crate = block({0.64f, 0.55f, 0.5f});
    for (int row = 0; row < 8; ++row) {
        for (int i = 0; i < 9; ++i) {
            for (int j = 0; j < 2; ++j) {
                displays[1].push_back(product(crate, {(i - 4) * 0.65f, 0.275f + 0.55f * row, -9 + (j - .5f) * 0.51f},
                                              {0.64f, 0.55f, 0.5f}, colors[(i / 3 + row / 2) % 5], CEREAL, 3));
            }
        }
    }

    Ref<Shape> basket = block({0.9f, 0.7f, 1.45f});
    Ref<Shape> base = block({0.85f, 0.5f, 1.3f});
    for (float x : {-14.f, -7.f, 0.f, 7.f, 14.f}) {
        float z = x == 0 ? -17 : 5;
        BodyId a = product(base, {x, 0.25f, z}, {0.85f, 0.5f, 1.3f}, 0x222137, CASTERS, 12);
        BodyId b = product(basket, {x, 0.85f, z}, {0.9f, 0.7f, 1.45f}, 0xaacde0, BASKET, 8);
        fixed_constraint::create(world, a, b, {.auto_detect_point = true});
        rigid_body::sleep(world, a);
    }
}

void Store::collapse_displays() {
    auto hits = world::contact_begin_events(world);
    for (uint32_t i = 0; i < hits.length && approach_speed > 3; i++) {
        const auto &hit = hits[i];
        if (hit.body_id_a != truck && hit.body_id_b != truck) continue;
        BodyId other = hit.body_id_a == truck ? hit.body_id_b : hit.body_id_a;
        for (Fixture &rack : fixtures) {
            if (rack.body != other || rack.tipped || !rack.is_rack) continue;
            rack.tipped = true;
            Vec3f center = rigid_body::get_center_of_mass_position(world, other);
            Vec3f away = vec3f::subtract(center, rigid_body::get_position(world, truck));
            Vec3f side = vec3f::transform_quat(vec3f::axis_x(), rigid_body::get_quaternion(world, other));
            float sign = vec3f::dot(away, side) < 0 ? -1.f : 1.f;
            float kick = sign * scalar::min(approach_speed * .95f, 8.f) / rigid_body::get_inverse_mass(world, other);
            rigid_body::add_impulse_at_position(world, other, vec3f::with_y(vec3f::scale(side, kick), std::abs(kick) * .4f),
                                                vec3f::scale_and_add(center, vec3f::axis_y(), 1.65f));
        }
    }
    for (Fixture &display : fixtures) {
        if (display.disturbed || rigid_body::is_sleeping(world, display.body)) continue;
        display.disturbed = true;
        for (size_t j = display.stock; j < display.end; j++)
            rigid_body::wake(world, objects[j].body);
    }

    for (auto &stack : displays) {
        bool disturbed = false;
        for (BodyId body : stack) {
            if (!rigid_body::is_sleeping(world, body)) {
                disturbed = true;
                break;
            }
        }
        if (!disturbed) continue;
        Vec3f center = rigid_body::get_position(world, truck);
        float speed = vec3f::length(rigid_body::get_linear_velocity(world, truck));
        for (BodyId body : stack) {
            rigid_body::wake(world, body);
            Vec3f delta = vec3f::subtract(rigid_body::get_position(world, body), center);
            if (speed < 5 || vec3f::squared_length(delta) > 26) continue;
            uint32_t seed = body * 2654435761u;
            float strength = scalar::min(speed, 16) * (0.3f + (seed >> 24) * 0.002f);
            Vec3f burst = vec3f::make(vec3f::x(delta) * 0.34f, 0.8f, ((seed >> 16) & 255) * 0.005f - 0.4f);
            rigid_body::add_linear_velocity(world, body, vec3f::scale(burst, strength));
        }
        stack.clear();
    }
}
