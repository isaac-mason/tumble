#include "store.h"

#include <cmath>

using namespace tumble;

enum PartIndex { CHASSIS, FLOOR_PANEL, LEFT_WALL, RIGHT_WALL, FRONT_WALL, BACK_WALL, SHOPPER, PART_COUNT };

void Store::create_trolley() {
    constexpr float w = Trolley::width, d = Trolley::depth, t = Trolley::wall;
    constexpr float floor = Trolley::base, height = Trolley::rim - floor, middle = floor + height * .5f;
    auto platform = block({w - .15f, floor - .17f, d});
    auto base = block({w, t, d});
    auto side = block({t, height, d});
    auto end = block({w - 2 * t, height, t});
    const auto straight = quatf::identity();
    const CompoundShapeSettings::Child parts[] = {
        {vec3f::make(0, (floor - .01f) * .5f, 0), straight, platform},
        {vec3f::make(0, floor - .5f * t, 0), straight, base},
        {vec3f::make((w - t) * .5f, middle, 0), straight, side},
        {vec3f::make((t - w) * .5f, middle, 0), straight, side},
        {vec3f::make(0, middle, (d - t) * .5f), straight, end},
        {vec3f::make(0, middle, (t - d) * .5f), straight, end},
        {vec3f::make(0, 1.05f, Shopper::stance), straight, shopper.character->shape},
    };
    static_assert(std::size(parts) == PART_COUNT);
    attached_shape = compound::create({parts, PART_COUNT});
    empty_shape = compound::create({parts, SHOPPER});
    trolley = rigid_body::create(world, {.shape = attached_shape,
                                         .object_layer = moving,
                                         .motion_type = MotionType::DYNAMIC,
                                         .position = vec3f::load(Trolley::start),
                                         .motion_quality = MotionQuality::LINEAR_CAST,
                                         .allowed_degrees_of_freedom = dof::TRANSLATION_X | dof::TRANSLATION_Z | dof::ROTATION_Y,
                                         .linear_damping = 0,
                                         .angular_damping = 1,
                                         .max_linear_velocity = 30,
                                         .max_angular_velocity = 4,
                                         .friction = .08f,
                                         .observes_contacts = true,
                                         .mass = Trolley::mass});
    pushed_mass = rigid_body::get_mass_properties(world, trolley);
    rigid_body::sleep(world, trolley);
}

void Store::reset_trolley() {
    if (shopper.activity != Activity::PUSHING) set_rolling(false);
    for (auto [body, joint] : cargo) {
        views[body_id::index(body)].stock = BodyView::LOOSE;
        constraints::remove(world, joint);
    }
    cargo.clear();
    rigid_body::set_transform(world, trolley, vec3f::load(Trolley::start), quatf::identity(), true);
    rigid_body::set_linear_velocity(world, trolley, vec3f::zero());
    rigid_body::set_angular_velocity(world, trolley, vec3f::zero());
    shopper.reset(world);
}

void Store::collect_groceries() {
    if (shopper.activity == Activity::FLYING || rigid_body::is_sleeping(world, trolley)) return;
    const Vec3f origin = rigid_body::get_position(world, trolley);
    const Quatf inverse = quatf::conjugate(rigid_body::get_quaternion(world, trolley));
    const auto hits = world::contact_begin_events(world);
    for (uint32_t i = 0; i < hits.length; ++i) {
        BodyId item = hits[i].body_id_a, support = hits[i].body_id_b;
        if (views[body_id::index(item)].stock != BodyView::LOOSE) std::swap(item, support);
        BodyView &view = views[body_id::index(item)];
        if (view.stock != BodyView::LOOSE) continue;
        if (support == trolley) {
            SubShapeIdBuilder::PopResult part;
            const auto surface = support == hits[i].body_id_a ? hits[i].sub_shape_id_a : hits[i].sub_shape_id_b;
            sub_shape::pop_index(part, surface, PART_COUNT);
            if (part.value != FLOOR_PANEL) continue;
        } else if (views[body_id::index(support)].stock != BodyView::PACKED) continue;

        const Vec3f offset = vec3f::subtract(rigid_body::get_position(world, item), origin);
        if (vec3f::y(offset) < Trolley::base || vec3f::y(offset) > Trolley::rim) continue;
        const Vec3f local = vec3f::transform_quat(offset, inverse);
        if (std::abs(vec3f::x(local)) > Trolley::width * .5f - Trolley::wall - .07f ||
            std::abs(vec3f::z(local)) > Trolley::depth * .5f - Trolley::wall - .07f) continue;
        cargo.push_back({item, fixed_constraint::create(world, trolley, item, {.auto_detect_point = true})});
        view.stock = BodyView::PACKED;
    }
}
