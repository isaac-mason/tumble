#include "store.h"

#include <cmath>

using namespace tumble;

static uint32_t rgba(uint32_t rgb) { return (rgb & 0xff00ff00) | (rgb & 255) << 16 | ((rgb >> 16) & 255); }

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
    body.observes_contacts = mass > 0;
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

Ref<Shape> Store::block(Float3 size) { return box::create({.half_extents = vec3f::scale(vec3f::load(size), 0.5f)}); }

void Store::stand(Float3 p, Float3 size, uint32_t color, float mass, float yaw) {
    size_t first = objects.size();
    BodyId body = product(block(size), p, size, color, CUBE, mass);
    if (yaw) rigid_body::set_quaternion(world, body, quatf::set_axis_angle(vec3f::axis_y(), yaw), false);
    fixtures.push_back({body, first, objects.size(), objects.size(), {size.x * .5f, size.y * .5f, size.z * .5f}});
}

void Store::trim(Float3 p, Float3 size, uint32_t color, Mesh mesh) {
    decorate(p, size, color, mesh);
    objects.back().body = fixtures.back().body;
    fixtures.back().stock = fixtures.back().end = objects.size();
}

void Store::stocked() { fixtures.back().end = objects.size(); }

struct Product {
    Mesh mesh;
    Float3 size;
    float mass;
    enum ShapeType { BOXED, ROUND, DRINK, CYLINDER } shape = BOXED;
};

static constexpr Product catalog[] = {
    {CEREAL, {.33f, .57f, .39f}, .5f},
    {CAN, {.35f, .46f, .35f}, .44f, Product::CYLINDER},
    {CEREAL, {.32f, .58f, .32f}, .65f},
    {SAUCE, {.27f, .59f, .27f}, .6f, Product::DRINK},
    {BAG, {.39f, .59f, .44f}, .12f},
    {BOTTLE, {.30f, .60f, .30f}, 1.4f, Product::DRINK},
    {SAUCE, {.39f, .57f, .39f}, 2, Product::DRINK},
    {SACK, {.48f, .48f, .66f}, 8},
    {TOY, {.49f, .49f, .49f}, .24f, Product::ROUND},
    {CARTON, {.36f, .57f, .36f}, 1.2f},
    {WRAP, {.83f, .53f, .62f}, 12},
    {ROUND_FRUIT, {.69f, .69f, .69f}, 4, Product::ROUND},
    {APPLE, {.43f, .43f, .43f}, .22f, Product::ROUND},
    {ORANGE, {.43f, .43f, .43f}, .26f, Product::ROUND},
    {BANANA, {.29f, .32f, .55f}, .32f},
    {AVOCADO, {.35f, .48f, .35f}, .3f, Product::DRINK},
    {CARROT, {.22f, .67f, .22f}, .15f, Product::DRINK},
    {PUMPKIN, {.62f, .58f, .62f}, 3, Product::ROUND},
    {LETTUCE, {.53f, .53f, .53f}, .54f, Product::ROUND},
    {LOAF, {.51f, .43f, .37f}, .58f},
    {BAGUETTE, {.26f, 1.13f, .27f}, .4f, Product::DRINK},
    {CAKE, {.73f, .53f, .73f}, 1.1f},
    {STEAK, {.51f, .16f, .61f}, .8f},
    {FISH, {.36f, .36f, .79f}, 1.3f},
    {CARTON, {.35f, .64f, .35f}, 1},
    {CEREAL, {.44f, .26f, .49f}, .53f},
    {EGG, {.205f, .28f, .205f}, .075f, Product::DRINK},
    {CANDY, {.31f, .14f, .19f}, .09f},
    {PARCEL, {1.18f, .87f, .94f}, 9},
};
static_assert(std::size(catalog) == GOODS_COUNT);

float Store::height(Goods kind) { return catalog[kind].size.y; }

void Store::put(Goods kind, float x, float bottom, float z, uint32_t color) {
    const auto &item = catalog[kind];
    Float3 size = item.size;
    auto &shape = shapes[kind];
    if (!shape) {
        switch (item.shape) {
        case Product::BOXED:
            shape = block(size);
            break;
        case Product::ROUND:
            shape = sphere::create({.radius = size.y * .5f});
            break;
        case Product::DRINK:
            shape = capsule::create({.half_height_of_cylinder = (size.y - size.x) * .5f, .radius = size.x * .5f});
            break;
        case Product::CYLINDER:
            shape = cylinder::create({.half_height = size.y * .5f, .radius = size.x * .5f, .sides = 8});
            break;
        }
    }
    BodyId body = product(shape, {x, bottom + size.y * .5f, z}, size, color, item.mesh, item.mass);
    if (kind == BALL) rigid_body::set_restitution(world, body, .91f);
}

void Store::build() {
    objects.reserve(20000);
    interior();
    auto wall = [&](Float3 p, Float3 size, uint32_t color, Mesh mesh = CUBE) {
        spawn(block(size), p, 0);
        decorate(p, size, color, mesh);
    };
    wall({0, -.5f, 0}, {96, 1, 96}, 0xffebce, FLOOR);
    for (float side : {-1.f, 1.f}) {
        wall({side * (WALL + .5f), 5, 0}, {1, 10, 96}, 0x8ad6cc);
        wall({0, 5, side * (WALL + .5f)}, {94, 10, 1}, 0x8ad6cc);
    }
    ceiling = spawn(block({94, .4f, 94}), {0, 10.2f, 0}, 0);
    entrance();
    front();
    produce();
    fresh();
    chilled();
    receiving();
    aisles();
    promotions();
}

static constexpr uint32_t colors[] = {0xf44b48, 0xffbc35, 0x45bf9e, 0x4694ef, 0xfd7643};
static constexpr uint32_t aisle_colors[] = {0xf5ac29, 0xe54742, 0x358a51, 0xed6735, 0x3094c6, 0x339991, 0xb56e46, 0xb54885};
static constexpr Goods groups[][2] = {{FLAKES, JUICE}, {TIN, TIN},         {SPAGHETTI, KETCHUP}, {CRISPS, CRISPS},
                                      {SODA, TIN},     {CLEANER, CLEANER}, {KIBBLE, KIBBLE},     {BALL, BALL}};

void Store::aisles() {
    Ref<Shape> sign = block({3.6f, 2.15f, .18f});
    for (int aisle = 0; aisle < 8; aisle++) {
        float x = (aisle - 3.5f) * 7;
        BodyId body = spawn(sign, {x, 7, SIGN_ROW}, 9);
        Vec3f pivot = vec3f::make(x, 10, SIGN_ROW);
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
    for (int aisle = 0; aisle < 8; aisle++) {
        float x = (aisle - 3.5f) * 7;
        for (int section = 0; section < 5; section++) {
            float z = section < 3 ? -21.f + 7 * section : 6.f + 7 * (section - 3);
            BodyId shelf = spawn(rack, {x, 0, z}, 185, MotionQuality::DISCRETE);
            size_t details = objects.size();
            rack_details(aisle_colors[aisle]);
            attach(shelf, details);
            size_t stock = objects.size();
            for (int level = 0; level < 5; level++) {
                Goods kind = groups[aisle][(section + level) % 2];
                const auto &item = catalog[kind];
                int count = int(5.55f / (item.size.z + .034f));
                for (float side : {-1.f, 1.f}) {
                    for (int i = 0; i < count; i++) {
                        auto color = level % 2 ? aisle_colors[aisle] : colors[(section + level + i / 4) % 5];
                        if (kind == BALL) color = colors[(level + i) % 5];
                        put(kind, x + side * .37f, .256f + pitch * level, z + ((i + .5f) / count - .5f) * 5.56f, color);
                    }
                }
            }
            fixtures.push_back({shelf, details, stock, objects.size(), {.61f, 1.7f, 2.95f}, true});
        }
        for (float end : {-25.f, 17.f}) {
            stand({x, .19f, end}, {2.44f, .38f, 1.85f}, aisle_colors[aisle], 36);
            Goods kind = groups[aisle][0];
            if (aisle == 4) kind = WATER;
            const auto &item = catalog[kind];
            int width = int(2.35f / (item.size.x + .024f));
            for (int row = 0; row < 5; row++) {
                int n = width - (kind == TIN ? row : row / 3);
                for (int i = 0; i < n; i++)
                    for (int j : {-1, 1})
                        put(kind, x + (i - (n - 1) * .5f) * (item.size.x + .024f), .38f + row * item.size.y, end + j * .39f,
                            row % 2 ? aisle_colors[aisle] : colors[(i / 3 + aisle) % 5]);
            }
            stocked();
        }
    }
}

void Store::promotions() {
    for (int row = 0; row < 10; row++) {
        for (int i = 0; i < 18 - row; i++)
            for (int j = -1; j <= 1; j++) {
                put(TIN, (i - (17 - row) * .5f) * .355f, .46f * row, 27 + j * .36f, colors[row % 2]);
                displays[0].push_back(objects.back().body);
            }
    }
    for (int row = 0; row < 7; row++) {
        for (int i = 0; i < 6; i++)
            for (float j : {-.32f, .32f}) {
                put(WATER, (i - 2.5f) * .85f, .53f * row, j, row % 2 ? 0x32aeeb : 0x2b5aaf);
                displays[1].push_back(objects.back().body);
            }
    }
    for (float side : {-1.f, 1.f}) {
        shelving({side * 16.f, 0, -38}, 2.64f, 2.2f, .25f, .8f, 4, 0x258db2);
        for (int level = 0; level < 4; level++)
            for (int i = 0; i < 6; i++)
                for (int j = -2; j <= 2; j++)
                    put(SODA, side * 16 + (i - 2.5f) * .37f, .33f + level * .8f, -38 + j * .37f, colors[level]);
        stocked();
        float x = side * 4.55f;
        pallet(x, 0, 27);
        for (int layer = 0; layer < 3; layer++)
            for (int i = 0; i < 3 - layer; i++)
                for (int j = 0; j < 3 - layer; j++)
                    put(MELON, x + (i - 1 + layer * .5f) * .7f, .32f + layer * .481f, 27 + (j - 1 + layer * .5f) * .7f, 0x61b740);
        stocked();
    }
}

void Store::cart(float x, float z) {
    Ref<Shape> basket = block({0.9f, 0.7f, 1.45f});
    Ref<Shape> base = block({0.85f, 0.5f, 1.3f});
    BodyId a = product(base, {x, 0.25f, z}, {0.85f, 0.5f, 1.3f}, 0x222137, CASTERS, 12);
    BodyId b = product(basket, {x, 0.85f, z}, {0.9f, 0.7f, 1.45f}, 0xaacde0, BASKET, 8);
    fixed_constraint::create(world, a, b, {.auto_detect_point = true});
    rigid_body::sleep(world, a);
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

void Store::record_impacts() {
    ++tick;
    const auto hits = world::contact_begin_events(world);
    unsigned direct = 0, indirect = 0;
    for (uint32_t j = 0; j < hits.length; ++j) {
        const auto &hit = hits[j];
        const bool truck_hit = hit.body_id_a == truck || hit.body_id_b == truck;
        if (truck_hit ? direct >= 12 : indirect >= 12) continue;
        if (hit.contact_index < 0) continue;
        auto &pair = world.contacts.contacts[hit.contact_index];
        auto *m = contacts::find_manifold(world.contacts, pair, hit.sub_shape_id_a, hit.sub_shape_id_b);
        if (!m || !m->point_count) continue;
        float impulse = 0;
        Vec3f offset = vec3f::zero();
        for (uint32_t i = 0; i < m->point_count; i++) {
            impulse += m->points[i].normal_impulse;
            offset = vec3f::add(offset, vec3f::load(m->points[i].anchor_a));
        }
        float a = rigid_body::get_inverse_mass(world, hit.body_id_a), b = rigid_body::get_inverse_mass(world, hit.body_id_b);
        Float3 normal = m->normal;
        if (hit.body_id_a == truck) vec3f::store(normal, vec3f::negate(vec3f::load(normal)));
        float speed = impulse * (a + b);
        if (truck_hit) speed = scalar::max(speed, -vec3f::dot(approach, vec3f::load(normal)));
        if (speed < (truck_hit ? 9.f : 13.f)) continue;
        Float3 point;
        vec3f::store(point, vec3f::scale_and_add(rigid_body::get_center_of_mass_position(world, hit.body_id_a), offset,
                                                 1.f / m->point_count));
        auto record = [&](BodyId id, float inverse_mass) {
            if (id == truck) return;
            auto &view = views[body_id::index(id)];
            if (tick < view.next_hit || (!view.first && !truck_hit)) return;
            bool fixture = inverse_mass < .04f;
            if (!truck_hit && (inverse_mass == 0 || (fixture && impulse < 100))) return;
            view.next_hit = tick + 45;
            bool crash = truck_hit && impulse > 550;
            impacts.data[impacts.total++ % HIT_LIMIT] = {point,   normal, scalar::min(speed, 24), view.first, view.end, truck_hit,
                                                         fixture, crash};
            if (truck_hit) ++direct;
            else ++indirect;
        };
        record(hit.body_id_a, a);
        record(hit.body_id_b, b);
    }
}
