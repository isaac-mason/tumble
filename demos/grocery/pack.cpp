#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>

#define CGLTF_IMPLEMENTATION
#include "cgltf.h"

using Point = std::array<float, 3>;
using Vertex = std::array<int, 7>;

static std::vector<unsigned> palette{0};
static std::vector<Vertex> vertices;
static std::vector<unsigned> indices;
static std::map<Vertex, unsigned> lookup;
static std::vector<unsigned> offsets;

static int material(unsigned rgb) {
    auto it = std::find(palette.begin(), palette.end(), rgb);
    if (it == palette.end()) {
        palette.push_back(rgb);
        return int(palette.size()) - 1;
    }
    return int(it - palette.begin());
}

static int paint(const cgltf_material &mat) {
    const char *name = mat.name;
    if (!strcmp(name, "red") || !strcmp(name, "purple")) return 0;
    unsigned color = 0;
    for (int i = 0; i < 3; i++)
        color = color * 256 + std::lround(std::pow(mat.pbr_metallic_roughness.base_color_factor[i], 1.f / 2.2f) * 255);
    return material(color);
}

static void vertex(Point p, Point n, int color) {
    Vertex v{};
    float length = std::hypot(n[0], n[1], n[2]);
    if (length > 0)
        for (float &value : n)
            value /= length;
    for (int i = 0; i < 3; i++) {
        v[i] = std::lround(p[i] * 32766);
        v[i + 4] = std::lround(n[i] * 127);
    }
    v[3] = color;
    auto [it, added] = lookup.emplace(v, vertices.size());
    if (added) vertices.push_back(v);
    indices.push_back(it->second);
}

struct Model {
    bool tint = false;
};

static void model(const char *file, Model options = {}) {
    offsets.push_back(indices.size());
    cgltf_options parser{};
    cgltf_data *data = nullptr;
    if (cgltf_parse_file(&parser, file, &data) || cgltf_load_buffers(&parser, data, file) || cgltf_validate(data)) {
        fprintf(stderr, "Invalid GLB %s\n", file);
        exit(1);
    }
    struct Corner {
        Point p, n;
        int color;
    };
    std::vector<Corner> corners;
    Point low{100, 100, 100}, high{-100, -100, -100};
    for (size_t i = 0; i < data->nodes_count; i++) {
        auto &node = data->nodes[i];
        if (!node.mesh) continue;
        float m[16];
        cgltf_node_transform_world(&node, m);
        for (size_t j = 0; j < node.mesh->primitives_count; j++) {
            auto &prim = node.mesh->primitives[j];
            auto positions = cgltf_find_accessor(&prim, cgltf_attribute_type_position, 0);
            auto normals = cgltf_find_accessor(&prim, cgltf_attribute_type_normal, 0);
            int color = options.tint ? 0 : paint(*prim.material);
            for (size_t k = 0; k < prim.indices->count; k++) {
                size_t index = cgltf_accessor_read_index(prim.indices, k);
                Point p, n;
                cgltf_accessor_read_float(positions, index, p.data(), 3);
                cgltf_accessor_read_float(normals, index, n.data(), 3);
                Corner c{{}, {}, color};
                for (int a = 0; a < 3; a++) {
                    c.p[a] = m[12 + a];
                    for (int b = 0; b < 3; b++) {
                        c.p[a] += m[b * 4 + a] * p[b];
                        c.n[a] += m[b * 4 + a] * n[b];
                    }
                    low[a] = std::min(low[a], c.p[a]);
                    high[a] = std::max(high[a], c.p[a]);
                }
                corners.push_back(c);
            }
        }
    }
    for (auto c : corners) {
        for (int i = 0; i < 3; i++)
            c.p[i] = (c.p[i] - low[i]) / (high[i] - low[i]) - 0.5f;
        vertex(c.p, c.n, c.color);
    }
    cgltf_free(data);
}

static void face(Point center, Point size, int axis, int sign, int color = 0) {
    Point n{};
    n[axis] = sign;
    for (int i : {0, 1, 3, 0, 3, 2}) {
        Point p = center;
        int u = (axis + 1) % 3, v = (axis + 2) % 3;
        p[axis] += size[axis] * sign * .5f;
        p[u] += size[u] * ((i & 1) ? .5f : -.5f);
        p[v] += size[v] * sign * ((i & 2) ? .5f : -.5f);
        vertex(p, n, color);
    }
}

enum class Base { Closed, Open };

static void box(Point center, Point size, int color = 0, Base base = Base::Closed) {
    for (int axis = 0; axis < 3; axis++)
        for (int sign : {-1, 1})
            if (base == Base::Closed || axis != 1 || sign > 0) face(center, size, axis, sign, color);
}

static void trolley() {
    offsets.push_back(indices.size());
    box({0, -.455f, 0}, {1, .09f, 1});
    for (int sign : {-1, 1}) {
        face({0, .045f, 0}, {1, .91f, 1}, 0, sign);
        face({0, .045f, 0}, {1, .91f, 1}, 2, sign);
    }
    offsets.push_back(indices.size());
    for (int i = 0; i < 10; ++i) {
        float a = i * .62831853f, b = a + .62831853f;
        Point n{0, std::cos((a + b) * .5f), std::sin((a + b) * .5f)};
        for (float side : {-.5f, .5f}) {
            Point first{side, .5f * std::cos(a), .5f * std::sin(a)};
            Point last{side, .5f * std::cos(b), .5f * std::sin(b)};
            Point cap{side * 2, 0, 0};
            vertex(first, cap, 0);
            vertex(last, cap, 0);
            vertex({side, 0, 0}, cap, 0);
            vertex(first, n, 0);
            vertex(last, n, 0);
            const Point opposite = side < 0 ? first : last;
            vertex({-side, opposite[1], opposite[2]}, n, 0);
        }
    }
    box({}, {1.1f, .37f, .37f}, material(0xb7e5f2));
}

static void cart() {
    offsets.push_back(indices.size());
    box({0, -.45f, 0}, {1, .1f, 1});
    for (int sign : {-1, 1}) {
        face({0, .025f, 0}, {1, .85f, 1}, 0, sign);
        face({0, .025f, 0}, {1, .85f, 1}, 2, sign);
    }
    box({0, .51f, .5f}, {1, .12f, .12f}, material(0xff403d));
    offsets.push_back(indices.size());
    for (float s : {-.42f, .42f}) {
        box({s, .25f, 0}, {.1f, .5f, .94f}, material(0x9daec2));
        for (float z : {-.35f, .35f})
            box({s, -.25f, z}, {.15f, .5f, .2f});
    }
}

static void sphere() {
    offsets.push_back(indices.size());
    for (int i = 0; i < 10; i++)
        for (int j = 0; j < 6; j++) {
            for (int index : {0, 2, 3, 0, 3, 1}) {
                float a = (i + (index & 1)) * .62831853f;
                float b = (j + (index >> 1) - 3) * .52359878f;
                Point n{std::cos(a) * std::cos(b), std::sin(b), std::sin(a) * std::cos(b)};
                vertex({n[0] * .5f, n[1] * .5f, n[2] * .5f}, n, 0);
            }
        }
}

int main(int argc, char **argv) {
    if (argc != 2) return 1;
    offsets.push_back(0);
    box({}, {1, 1, 1});
    trolley();
    model("Food/sodaCan.glb");
    model("Food/carton.glb");
    model("Food/sodaBottle.glb");
    model("Food/apple.glb");
    offsets.push_back(indices.size());
    box({}, {1, 1, 1});
    model("Furniture/kitchenFridge.glb");
    cart();
    offsets.push_back(indices.size());
    face({}, {1, 1, 1}, 1, 1);
    model("Food/orange.glb");
    model("Food/banana.glb");
    model("Food/avocado.glb", {.tint = true});
    model("Food/carrot.glb");
    model("Food/pumpkinBasic.glb");
    model("Food/cabbage.glb");
    model("Food/loaf.glb");
    model("Food/loafBaguette.glb");
    model("Food/cake.glb");
    model("Food/meatRaw.glb");
    model("Food/egg.glb", {.tint = true});
    model("Food/fish.glb");
    model("Food/bag.glb", {.tint = true});
    model("Food/bagFlat.glb", {.tint = true});
    model("Food/candyBarWrapper.glb");
    model("Food/bottleKetchup.glb");
    model("Furniture/pottedPlant.glb");
    model("Furniture/cardboardBoxClosed.glb");
    model("Commercial/detail_awningWide.glb", {.tint = true});
    offsets.push_back(indices.size());
    box({0, -.05f, 0}, {1, .9f, 1});
    for (float x : {-.33f, 0.f, .33f})
        for (float z : {-.24f, .24f})
            box({x, .45f, z}, {.18f, .1f, .23f}, material(0xd0f1ff), Base::Open);
    sphere();
    sphere();
    offsets.push_back(indices.size());
    for (int i : {0, 1, 3, 0, 3, 2})
        vertex({i & 1 ? .5f : -.5f, i & 2 ? .5f : -.5f, 0}, {0, 0, 1}, 0);
    offsets.push_back(indices.size());
    for (int batch = 0; batch < 3; batch++) {
        for (int i : {0, 2, 3, 0, 3, 1})
            vertex({i & 1 ? .5f : -.5f, 0, i & 2 ? .5f : -.5f}, {0, 1, 0}, 0);
        offsets.push_back(indices.size());
    }
    if (vertices.size() > 65535 || palette.size() > 128) return 1;
    FILE *out = fopen(argv[1], "w");
    if (!out) return 1;
    fprintf(out, "static const struct { int16_t p[4]; int8_t n[4]; } vertices[] = {\n");
    for (auto v : vertices)
        fprintf(out, "{{%d,%d,%d,%d},{%d,%d,%d,0}},\n", v[0], v[1], v[2], v[3] * 256, v[4], v[5], v[6]);
    fprintf(out, "};\nstatic const uint16_t indices[] = {");
    for (auto i : indices)
        fprintf(out, "%d,", i);
    fprintf(out, "};\nstatic const int offsets[] = {");
    for (auto i : offsets)
        fprintf(out, "%d,", i);
    fprintf(out, "};\nstatic const uint8_t palette[][4] = {");
    for (auto c : palette)
        fprintf(out, "{%d,%d,%d,255},", c >> 16, (c >> 8) & 255, c & 255);
    fprintf(out, "};\n");
    return fclose(out);
}
