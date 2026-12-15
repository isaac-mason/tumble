#include "city.h"

#include <cassert>
#include <cstring>
#include "samples/app/vec.h"

using namespace tumble;

Instance model(Part part) {
    const uint32_t rgb = part.color;
    const uint32_t rgba = (part.surface << 24) | ((rgb & 255) << 16) | (rgb & 0xff00) | (rgb >> 16);
    return {part.center, {0, 0, 0, 1}, part.size, rgba, part.mesh};
}

City::City(World &world, uint32_t moving, uint32_t fixed)
    : world(world), moving(moving), fixed(fixed), filter(filter::create(world.settings.layers)) {
    instances.reserve(MAX_INSTANCES);
    chunks.reserve(MAX_INSTANCES);
    skyline();
    streets();
    assert(instances.size() + MAX_CHARGES + MAX_BALLS <= MAX_INSTANCES);
    create_player();
}

City::~City() { kcc::remove(world, *player); }

void City::snapshot(Frame &frame) const {
    frame.count = int(instances.size());
    frame.chunks = int(chunks.size());
    frame.dynamic = int(loose.size() + props.size());
    frame.eye = eye();
    frame.tick = tick;
    frame.awake = world::get_num_active_bodies(world);
    std::memcpy(frame.instances, instances.data(), instances.size() * sizeof(Instance));
    std::memcpy(frame.blasts, blasts, sizeof(blasts));
    for (int i : loose) {
        vec3f::store(frame.instances[i].position, rigid_body::get_position(world, chunks[i].body));
        quatf::store(frame.instances[i].rotation, rigid_body::get_quaternion(world, chunks[i].body));
    }
    for (const Prop &prop : props) {
        Float3 center;
        Float4 rotation;
        vec3f::store(center, rigid_body::get_position(world, prop.body));
        quatf::store(rotation, rigid_body::get_quaternion(world, prop.body));
        for (int i = prop.first; i < prop.end; ++i) {
            Instance &item = frame.instances[i];
            item.position = vec::add(center, vec::rotate(rotation, item.position));
            item.rotation = vec::quat_multiply(rotation, item.rotation);
        }
    }
    frame.weapon = weapon;
    frame.placed = placed;
    frame.fired = fired;
    frame.sway = stride.sway;
    std::memcpy(frame.trails, trails, sizeof(trails));
    frame.shot_start = frame.count;
    auto display = [&](const Shot &shot, Part part) {
        if (shot.body == body_id::INVALID_BODY_ID) return;
        ++frame.dynamic;
        frame.shot_ids[frame.count - frame.shot_start] = shot.body;
        Instance &item = frame.instances[frame.count++];
        item = model(part);
        vec3f::store(item.position, rigid_body::get_position(world, shot.body));
        quatf::store(item.rotation, rigid_body::get_quaternion(world, shot.body));
    };
    for (const Shot &ball : balls)
        display(ball, {.center = {}, .size = {.84f, .84f, .84f}, .color = 0x353549, .mesh = BALL});
    for (const Shot &charge : charges)
        display(charge, {.center = {}, .size = {.46f, .38f, .46f}, .color = 0xff4935, .surface = STRIPE});
    for (const Shot &rocket : rockets)
        if (rocket.body != body_id::INVALID_BODY_ID) ++frame.dynamic;
    frame.bodies = frame.chunks + frame.dynamic - int(loose.size()) + 1;
}
