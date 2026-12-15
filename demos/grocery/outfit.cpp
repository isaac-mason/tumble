#include "store.h"
#include "draw_math.h"

#include <cmath>

using namespace tumble;
using namespace layout;

struct Model {
    Frame &frame;
    Vec3f origin;
    Quatf heading;

    Model pivot(Vec3f center, Quatf rotation) const {
        const auto delta = vec3f::subtract(center, vec3f::transform_quat(center, rotation));
        return {frame, vec3f::add(origin, vec3f::transform_quat(delta, heading)), quatf::multiply(heading, rotation)};
    }

    void part(Float3 center, Float3 size, uint32_t color, Quatf tilt = quatf::identity(), Mesh mesh = CUBE) {
        Instance &item = frame.instances[frame.count++];
        vec3f::store(item.position, vec3f::add(origin, vec3f::transform_quat(vec3f::load(center), heading)));
        quatf::store(item.rotation, quatf::multiply(heading, tilt));
        item.size = size;
        item.color = swap_red_blue(color);
        item.mesh = mesh;
    }

    void limb(Float3 start, Float3 end, float width, uint32_t color) {
        const Float3 span = vec::subtract(end, start);
        auto angle = quatf::set_axis_angle(vec3f::axis_x(), atan2f(span.z, span.y));
        if (span.x != 0) {
            const float roll = -atan2f(span.x, sqrtf(span.y * span.y + span.z * span.z));
            angle = quatf::multiply(angle, quatf::set_axis_angle(vec3f::axis_z(), roll));
        }
        part(vec::lerp(start, end, .5f), {width, vec::length(span) + .05f, width}, color, angle);
    }

    void shadow() { frame.casters[frame.caster_count++] = frame.count; }
};

void Store::snapshot_trolley(Frame &frame) const {
    const Vec3f origin = rigid_body::get_position(world, trolley);
    const Quatf heading = rigid_body::get_quaternion(world, trolley);
    Model cart{frame, origin, heading};
    constexpr float w = Trolley::width, d = Trolley::depth, rim = Trolley::rim;
    constexpr float bottom = Trolley::base - Trolley::wall, radius = Trolley::axle;
    constexpr uint32_t steel = 0x9ec6dc;
    cart.shadow();
    cart.part({0, (bottom + rim) * .5f, 0}, {w, rim - bottom, d}, steel, quatf::identity(), TROLLEY);
    for (float z : {-.8f, .8f}) {
        auto swivel = quatf::set_axis_angle(vec3f::axis_y(), z < 0 ? shopper.turn * .26f : 0);
        auto rotation = quatf::multiply(swivel, quatf::set_axis_angle(vec3f::axis_x(), shopper.spin));
        for (float x : {-.67f, .67f})
            cart.part({x, radius, z}, {.15f, 2 * radius, 2 * radius}, 0x232342, rotation, CASTER);
    }
    for (float s : {-1.f, 1.f}) {
        cart.part({s * .67f, .34f, .16f}, {.11f, .15f, 2.18f}, navy);
        cart.part({s * .77f, rim, 0}, {.1f, .09f, d}, ice);
        cart.part({0, rim, s * .97f}, {w, .09f, .1f}, ice);
        cart.part({s * .77f, .94f, -.97f}, {.11f, 1.1f, .11f}, red);
        cart.limb({s * .67f, .36f, .84f}, {s * .67f, rim, Trolley::handle}, .10f, steel);
    }
    cart.part({0, rim, Trolley::handle}, {1.51f, .14f, .15f}, red);
    cart.part({0, .225f, 1.35f}, {1.08f, .12f, .53f}, navy);
    cart.part({0, .225f, 1.62f}, {1.08f, .11f, .035f}, yellow);
    shopper.draw(frame, origin, heading);
}

void Shopper::draw(Frame &frame, Vec3f origin, Quatf heading) const {
    constexpr uint32_t skin = 0xffad71, hair = 0x502735, denim = 0x2953a0, shoe = 0xeb3047;
    frame.hip = frame.count;
    frame.activity = activity;
    quatf::store(frame.facing, character->quaternion);
    const bool flying = activity == Activity::FLYING;
    const float sit = seated();
    const Float3 foot = attached() ? feet() : Float3{};
    Model root{frame, attached() ? origin : character->position, attached() ? heading : character->quaternion};
    const float running = stride * (1 - ride);
    const float swing = sinf(phase) * running;
    const float hip = foot.y + .79f - .53f * sit + .07f * std::abs(swing) - .09f * ride;
    const float back = foot.z + .08f * ride;
    const float pitch = .11f + .28f * running - .16f * ride;
    const float neck = back - pitch * .68f;
    const auto tilt = quatf::set_axis_angle(vec3f::axis_x(), -pitch);
    const auto pivot = vec3f::make(0, hip, back);
    const auto spin = quatf::set_axis_angle(vec3f::axis_x(), tumble_angle);
    Model legs = flying ? root.pivot(pivot, spin) : root;
    const float bank = .42f * lean;
    Model man = attached() ? root.pivot(pivot, quatf::set_axis_angle(vec3f::axis_z(), bank)) : root.pivot(pivot, spin);

    man.part({0, hip, back}, {.59f, .26f, .41f}, denim, tilt);
    man.part({0, hip + .38f, (back + neck) * .5f}, {.69f, .64f, .46f}, yellow, tilt);
    man.part({0, hip + .22f, back - .22f * pitch}, {.7f, .09f, .47f}, cream, tilt);
    man.part({0, hip + .69f, neck}, {.45f, .12f, .37f}, red, tilt);
    const float face = hip + 1.02f;
    man.part({0, face, neck}, {.68f, .61f, .61f}, skin);
    man.part({0, face + .045f, neck + .22f}, {.72f, .5f, .24f}, hair);
    man.part({0, face + .33f, neck}, {.79f, .26f, .76f}, red);
    man.part({0, face + .48f, neck}, {.63f, .08f, .61f}, red);
    man.part({0, face + .23f, neck - .46f}, {.76f, .075f, .31f}, red);
    man.part({0, face + .27f, neck + .39f}, {.34f, .09f, .035f}, cream);
    man.part({0, face - .09f, neck - .32f}, {.14f, .11f, .1f}, 0xf98257);

    for (float s : {-1.f, 1.f}) {
        man.part({s * .16f, face, neck - .31f}, {.072f, .14f, .04f}, navy);
        man.part({s * .35f, face + .085f, neck + .06f}, {.09f, .29f, .21f}, hair);
        man.part({s * .36f, face - .05f, neck + .055f}, {.11f, .16f, .16f}, skin);
        const float arm = s * .41f;
        const Float3 shoulder{arm, hip + .56f, neck};
        Float3 hand{arm, Trolley::rim, Trolley::handle};
        if (attached()) {
            const float height = Trolley::rim - hip;
            hand.x = arm * cosf(bank) + height * sinf(bank);
            hand.y = hip + height * cosf(bank) - arm * sinf(bank);
        } else if (flying) hand = {s * .78f, hip + .85f, back - .49f + s * .23f};
        else hand = {arm, hip - .09f, back - .11f - s * swing * .45f - sit * .26f};
        auto elbow = vec::lerp(shoulder, hand, .47f);
        elbow.y -= .13f + .12f * ride;
        man.limb(shoulder, elbow, .23f, yellow);
        man.limb(elbow, hand, .16f, skin);
        man.part(hand, {.21f, .21f, .23f}, skin);

        const float leg = s * .17f;
        const float lift = scalar::max(0, -s * cosf(phase)) * running;
        const float kick = s > 0 ? ride : 0;
        const float tuck = flying ? .32f + s * .14f : 0;
        const float height = foot.y + .11f + lift * .29f + .34f * kick + tuck;
        const float shoe_z = foot.z + s * swing * .44f - .13f * ride + .86f * kick - .72f * sit + s * tuck;
        const Float3 thigh{leg, hip, back};
        const Float3 ankle{leg, height, shoe_z};
        auto knee = vec::lerp(thigh, ankle, .5f);
        knee.z -= .06f + lift * .18f + .12f * ride;
        knee.y += .18f * sit - .13f * kick;
        knee.z -= tuck;
        legs.limb(thigh, knee, .25f, denim);
        legs.limb(knee, ankle, .19f, navy);
        legs.shadow();
        legs.part({leg, height, shoe_z - .07f}, {.25f, .16f, .4f}, shoe);
        legs.part({leg, height - .07f, shoe_z - .07f}, {.26f, .06f, .41f}, cream);
    }
}
