#include "circuit.h"

#include <algorithm>
#include <map>

using namespace tumble;

struct Terrain {
    std::map<std::array<int, 3>, uint32_t> shared;
    std::vector<float> vertices;
    std::vector<uint32_t> indices;

    uint32_t vertex(Float3 p) {
        std::array<int, 3> key{int(roundf(p.x * 8)), int(roundf(p.y * 8)), int(roundf(p.z * 8))};
        auto [it, added] = shared.emplace(key, vertices.size() / 3);
        if (added)
            for (int value : key)
                vertices.push_back(value / 8.f);
        return it->second;
    }

    void piece(Tile t, Float3 at) {
        constexpr int slices = 8;
        constexpr float stride = tile / slices;
        auto height = [&](int row) {
            float rise = parts[t.piece].rise;
            if (t.piece == RAMP) return rise * row / slices;
            if (t.piece == BUMP && row >= 3 && row <= 5) return rise;
            return 0.f;
        };
        auto point = [&](int x, int row, float y) {
            Float3 local{x * stride - half_tile, y, half_tile - row * stride};
            return vertex(vec::add(at, vec::rotate(t.turn(), local)));
        };
        auto strip = [&](int a, float y, int b, float h) {
            for (int x = 0; x < slices; ++x) {
                auto p = point(x, a, y), q = point(x + 1, a, y);
                auto r = point(x, b, h), s = point(x + 1, b, h);
                indices.insert(indices.end(), {p, q, r, q, s, r});
            }
        };
        for (int row = 0; row < slices; ++row) {
            strip(row, height(row), row + 1, height(row + 1));
            if (!height(row) && !height(row + 1)) continue;
            for (int x : {0, slices}) {
                auto p = point(x, row, height(row)), q = point(x, row + 1, height(row + 1));
                auto r = point(x, row, 0), s = point(x, row + 1, 0);
                if (x) {
                    std::swap(p, q);
                    std::swap(r, s);
                }
                if (p != r) indices.insert(indices.end(), {p, q, r});
                if (q != s) indices.insert(indices.end(), {q, s, r});
            }
        }
        if (t.piece == RAMP) strip(slices, height(slices), slices, 0);
    }

    Ref<Shape> build(const Track &track) {
        for (int i = 0; i < cells; ++i)
            piece(track.grid[i], center(i));
        return triangle_mesh::create({.positions = vertices.data(),
                                      .num_positions = uint32_t(vertices.size() / 3),
                                      .indices = indices.data(),
                                      .num_indices = uint32_t(indices.size()),
                                      .active_edge_cos_threshold_angle = .996195f});
    }
};

static Ref<Shape> box_shape(Float3 size) {
    return box::create({.half_extents = vec3f::scale(vec3f::load(size), .5f)});
}

Course::Course(const Track &track) : surface(Terrain{}.build(track)) {
    Circuit circuit(track);
    for (const auto &wall : circuit.walls)
        walls.push_back({box_shape(wall.size), wall, 0});
    for (const Prop &toy : circuit.toys) {
        Float3 size = toy.model.size;
        Ref<Shape> shape;
        if (toy.model.mesh == RUBBER || toy.model.mesh == DRUM)
            shape = cylinder::create({.half_height = size.y / 2, .radius = size.x / 2, .sides = 12});
        else shape = box_shape(size);
        toys.push_back({shape, toy.model, toy.mass});
    }
}

std::vector<BodyId> Course::populate(World &world, RaceLayers layers) const {
    rigid_body::create(world, {.shape = surface, .object_layer = layers.surface, .motion_type = MotionType::STATIC});
    for (const auto &wall : walls)
        rigid_body::create(world, {.shape = wall.shape,
                                   .object_layer = layers.fixed,
                                   .motion_type = MotionType::STATIC,
                                   .position = vec3f::load(wall.model.position),
                                   .quaternion = quatf::load(wall.model.rotation)});
    std::vector<BodyId> bodies;
    for (const auto &toy : toys) {
        BodyId id = rigid_body::create(world, {.shape = toy.shape,
                                               .object_layer = layers.moving,
                                               .motion_type = MotionType::DYNAMIC,
                                               .position = vec3f::load(toy.model.position),
                                               .quaternion = quatf::load(toy.model.rotation),
                                               .motion_quality = MotionQuality::LINEAR_CAST,
                                               .angular_damping = .65f,
                                               .friction = .56f,
                                               .restitution = .32f,
                                               .mass = toy.mass});
        rigid_body::sleep(world, id);
        bodies.push_back(id);
    }
    return bodies;
}
