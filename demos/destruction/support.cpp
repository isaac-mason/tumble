#include "city.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include "draw_math.h"

using namespace tumble;

static constexpr float SEAM = .034f;

void City::chunk(Part part) {
    const Float3 size = part.size;
    const auto half = vec3f::scale(vec3f::subtract(vec3f::load(size), vec3f::splat(SEAM)), .5f);
    Ref<Shape> shape = box::create({.half_extents = half});
    RigidBodySettings settings{};
    settings.shape = shape;
    settings.object_layer = fixed;
    settings.motion_type = MotionType::STATIC;
    settings.user_data = chunks.size() + 1;
    settings.position = vec3f::load(part.center);
    settings.mass = 25 + 60 * size.x * size.y * size.z;
    settings.angular_damping = .65f;
    settings.friction = .54f;
    settings.observes_contacts = true;
    chunks.push_back({.body = rigid_body::create(world, settings),
                      .building = int(buildings.size()),
                      .bonds = {},
                      .mass = settings.mass,
                      .foundation = part.center.y <= size.y * .5f + .01f ? 1.f : 0.f});
    instances.push_back(model(part));
}

static float contact_area(const Instance &a, const Instance &b) {
    Float3 half = vec::scale(vec::add(a.size, b.size), .5f);
    Float3 d = vec::subtract(a.position, b.position);
    Float3 overlap = {half.x - std::abs(d.x), half.y - std::abs(d.y), half.z - std::abs(d.z)};
    if (std::min({overlap.x, overlap.y, overlap.z}) < -.01f) return 0;
    if (overlap.x < .01f) return overlap.y * overlap.z;
    if (overlap.y < .01f) return overlap.x * overlap.z;
    return overlap.x * overlap.y;
}

static float strength(const Instance &item) {
    switch (item.color >> 24) {
    case WINDOW:
    case LIT_WINDOW: return 16000;
    case BRICKS: return 42000;
    default: return 130000;
    }
}

void City::connect_building(int first) {
    const int end = int(chunks.size());
    buildings.push_back({.first = first, .end = end});
    std::vector<int> order(end - first);
    std::iota(order.begin(), order.end(), first);
    auto bottom = [&](int i) { return instances[i].position.y - instances[i].size.y * .5f; };
    std::sort(order.begin(), order.end(), [&](int a, int b) { return bottom(a) < bottom(b); });
    for (int i = 0; i < end - first; ++i) {
        int a = order[i];
        float top = bottom(a) + instances[a].size.y;
        for (int j = i + 1; j < end - first && bottom(order[j]) <= top + .01f; ++j) {
            int b = order[j];
            float area = contact_area(instances[a], instances[b]);
            if (area < .01f) continue;
            float capacity = area * std::min(strength(instances[a]), strength(instances[b]));
            chunks[a].bonds.push_back(int(bonds.size()));
            chunks[b].bonds.push_back(int(bonds.size()));
            bonds.push_back({.a = a, .b = b, .capacity = capacity});
        }
    }
}

void City::damage(BodyId body, float amount) {
    const auto tag = rigid_body::get_user_data(world, body);
    if (!tag || chunks[tag - 1].loose) return;
    Chunk &chunk = chunks[tag - 1];
    auto weaken = [&](float &health) {
        if (health <= 0) return;
        health -= amount;
        buildings[chunk.building].dirty = true;
    };
    weaken(chunk.foundation);
    for (int link : chunk.bonds)
        weaken(bonds[link].health);
}

std::vector<int> City::support_order(const Building &building) {
    std::vector<int> queue;
    queue.reserve(building.end - building.first);
    for (int i = building.first; i < building.end; ++i) {
        Chunk &chunk = chunks[i];
        chunk.load = chunk.mass;
        chunk.distance = chunk.foundation > 0 ? 0 : -1;
        if (chunk.distance == 0) queue.push_back(i);
    }
    for (size_t head = 0; head < queue.size(); ++head) {
        int i = queue[head];
        for (int link : chunks[i].bonds) {
            const Bond &bond = bonds[link];
            int other = bond.other(i);
            if (bond.health <= 0 || chunks[other].distance >= 0) continue;
            chunks[other].distance = chunks[i].distance + 1;
            queue.push_back(other);
        }
    }
    return queue;
}

void City::stress(Building &building, const std::vector<int> &order) {
    for (auto it = order.rbegin(); it != order.rend(); ++it) {
        Chunk &chunk = chunks[*it];
        if (chunk.distance == 0) {
            constexpr float foundation_capacity = 32000;
            if (chunk.load > foundation_capacity * chunk.foundation) {
                chunk.foundation = 0;
                building.dirty = true;
            }
            continue;
        }
        const int below_distance = chunk.distance - 1;
        float capacity = 0;
        for (int link : chunk.bonds) {
            const Bond &bond = bonds[link];
            if (bond.health > 0 && chunks[bond.other(*it)].distance == below_distance)
                capacity += bond.capacity * bond.health;
        }
        for (int link : chunk.bonds) {
            Bond &bond = bonds[link];
            Chunk &below = chunks[bond.other(*it)];
            if (bond.health <= 0 || below.distance != below_distance) continue;
            const float strength = bond.capacity * bond.health;
            const float load = (strength / capacity) * chunk.load;
            below.load += load;
            if (load > strength) {
                bond.health = 0;
                building.dirty = true;
            }
        }
    }
}

void City::release_unsupported() {
    for (Building &building : buildings) {
        if (!building.dirty || tick < building.next_check) continue;
        building.dirty = false;
        building.next_check = tick + 1;
        const auto order = support_order(building);
        stress(building, order);
        for (int i = building.first; i < building.end; ++i) {
            Chunk &chunk = chunks[i];
            if (chunk.distance >= 0 || chunk.loose) continue;
            chunk.loose = true;
            loose.push_back(i);
            rigid_body::set_object_layer(world, chunk.body, moving);
            rigid_body::set_motion_type(world, chunk.body, MotionType::DYNAMIC, true);
        }
    }
}
