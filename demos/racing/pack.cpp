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
    if (!strcmp(name, "red") || !strcmp(name, "grass")) return 0;
    if (!strcmp(name, "glass")) return material(0x33557c);
    if (!strcmp(name, "carTire")) return material(0x201d36);
    if (!strcmp(name, "road")) return material(0x53556c);
    if (!strcmp(name, "grey")) return material(0xffefdb);
    if (!strcmp(name, "pylon")) return material(0xff6329);
    unsigned color = 0;
    for (int i = 0; i < 3; i++)
        color = color * 256 + std::lround(std::pow(mat.pbr_metallic_roughness.base_color_factor[i], 1.f / 2.2f) * 255);
    return material(color);
}

static void vertex(Point p, Point n, int color = 0) {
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
    int node = -1;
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
        if (!node.mesh || (options.node >= 0 && int(i) != options.node)) continue;
        float m[16];
        cgltf_node_transform_world(&node, m);
        for (size_t j = 0; j < node.mesh->primitives_count; j++) {
            auto &prim = node.mesh->primitives[j];
            auto positions = cgltf_find_accessor(&prim, cgltf_attribute_type_position, 0);
            auto normals = cgltf_find_accessor(&prim, cgltf_attribute_type_normal, 0);
            int color = paint(*prim.material);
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

static void box(Point center, Point size, int color = 0) {
    for (int axis = 0; axis < 3; axis++)
        for (int sign : {-1, 1})
            face(center, size, axis, sign, color);
}

static void drum(float bore) {
    offsets.push_back(indices.size());
    for (int i = 0; i < 14; ++i) {
        auto rim = [](int j, float y, float radius) {
            float a = j * 6.2831853f / 14;
            return Point{radius * cosf(a), y, radius * sinf(a)};
        };
        for (int k : {0, 1, 3, 0, 3, 2}) {
            int j = i + (k & 1);
            float y = k & 2 ? .5f : -.5f;
            vertex(rim(j, y, .5f), rim(i, 0, 1));
            if (bore) vertex(rim(j, y, bore), rim(i, 0, -1));
            for (float side : {-1.f, 1.f})
                vertex(rim(j, side * .5f, k & 2 ? bore : .5f), {0, side, 0});
        }
    }
}

int main(int argc, char **argv) {
    if (argc != 2) return 1;
    offsets.push_back(0);
    box({}, {1, 1, 1});
    model("raceCarRed.glb", {.node = 1});
    model("raceCarRed.glb", {.node = 2});
    model("roadStraight.glb");
    model("roadCornerSmall.glb");
    model("roadSplitSmall.glb");
    model("roadRamp.glb");
    model("roadBump.glb");
    model("roadStraightArrow.glb");
    model("grandStandCovered.glb");
    model("treeLarge.glb");
    model("pylon.glb");
    model("barrierRed.glb");
    model("overheadLights.glb");
    model("flagCheckers.glb");
    drum(.28f);
    drum(0);
    for (int batch = 0; batch < 4; ++batch) {
        offsets.push_back(indices.size());
        face({0, -.5f, 0}, {1, 1, 1}, 1, 1);
    }
    offsets.push_back(indices.size());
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
