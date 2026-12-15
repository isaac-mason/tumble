#include "village.h"

#include <cassert>
#include <cstring>
#include "draw_math.h"

using namespace tumble;

Instance model(Part part) {
    const uint32_t rgb = part.color;
    const uint32_t rgba = (part.surface << 24) | ((rgb & 255) << 16) | (rgb & 0xff00) | (rgb >> 16);
    return {part.center, part.rotation, part.size, rgba, part.mesh};
}

Village::Village(World &world, uint32_t moving, uint32_t fixed)
    : world(world), moving(moving), fixed(fixed), filter(filter::create(world.settings.layers)) {
    instances.reserve(MAX_INSTANCES);
    chunks.reserve(MAX_INSTANCES);
    castle();
    landmarks();
    market();
    grab.anchor = rigid_body::create(world, {.object_layer = fixed, .motion_type = MotionType::STATIC});
    assert(instances.size() + MAX_STONES + MAX_SHOTS <= MAX_INSTANCES);
    create_player();
}

Village::~Village() { kcc::remove(world, *player); }

void Village::snapshot(Frame &frame) const {
    frame.count = int(instances.size());
    frame.chunks = int(chunks.size());
    frame.dynamic = int(loose.size() + props.size());
    frame.eye = eye();
    frame.tick = tick;
    frame.awake = world::get_num_active_bodies(world);
    std::memcpy(frame.instances, instances.data(), instances.size() * sizeof(Instance));
    frame.lights = lights;
    frame.lights.holding = grab.body != NONE && rigid_body::is_valid(world, grab.body);
    if (frame.lights.holding) vec3f::store(frame.lights.tether, rigid_body::get_position(world, grab.body));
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
    frame.spell = spell;
    frame.fired = fired;
    frame.sway = stride.sway;
    frame.spawn_start = frame.count;
    frame.flights = 0;
    auto display = [&](BodyId body, Part part) {
        frame.spawn_ids[frame.count - frame.spawn_start] = body;
        Instance &item = frame.instances[frame.count++];
        item = model(part);
        vec3f::store(item.position, rigid_body::get_position(world, body));
        quatf::store(item.rotation, rigid_body::get_quaternion(world, body));
    };
    for (const Stone &stone : stones) {
        if (stone.body == NONE) continue;
        if (tick - stone.start >= RISE) ++frame.dynamic;
        const Surface finish = tick - stone.start < 54 ? RUNES : BRICKS;
        display(stone.body, {.center = {}, .size = stone_size, .color = 0xb77950, .surface = finish});
    }
    for (const Shot &shot : shots) {
        if (shot.body == NONE) continue;
        ++frame.dynamic;
        Flight &flight = frame.flight[frame.flights++];
        flight.age = (tick - shot.start + 1) * STEP;
        flight.spell = shot.spell;
        vec3f::store(flight.position, rigid_body::get_position(world, shot.body));
        vec3f::store(flight.velocity, rigid_body::get_linear_velocity(world, shot.body));
        if (shot.spell == METEORS)
            display(shot.body, {.center = {}, .size = {1.04f, 1.04f, 1.04f}, .color = 0x69293c, .mesh = BALL});
    }
    for (const Frozen &item : frozen)
        if (rigid_body::is_valid(world, item.body)) --frame.dynamic;
    frame.bodies = world.bodies.pool.length - world.bodies.free_indices.length;
}
