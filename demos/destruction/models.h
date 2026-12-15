#pragma once

#include <cmath>
#include "samples/app/vec.h"

namespace {
using tumble::Float3;

struct Vertex {
    Float3 point, normal;
};

constexpr int SIDES = 12;
constexpr int BOX_END = 36;
constexpr int DRUM_END = BOX_END + 12 * SIDES;
constexpr int LATITUDES = 8;
constexpr int BALL_END = DRUM_END + SIDES * LATITUDES * 6;
constexpr int offsets[] = {0, BOX_END, DRUM_END, BALL_END, BALL_END + 6, BALL_END + 12, BALL_END + 18};
Vertex vertices[24 + SIDES * (10 + LATITUDES * 4) + 4];
uint16_t indices[BALL_END + 18];

void make_meshes() {
    int vertex = 0, index = 0;
    auto quad = [&](Float3 a, Float3 b, Float3 c, Float3 d, Float3 normal) {
        for (int i : {0, 1, 2, 0, 2, 3})
            indices[index++] = vertex + i;
        for (auto point : {a, b, c, d})
            vertices[vertex++] = {point, normal};
    };
    for (Float3 normal : {Float3{1, 0, 0}, Float3{0, 1, 0}, Float3{0, 0, 1}}) {
        Float3 u = {normal.z, normal.x, normal.y};
        Float3 v = vec::cross(normal, u);
        for (float side : {-1.f, 1.f}) {
            auto point = [&](float x, float y) {
                return vec::scale(vec::add(vec::scale(normal, side), vec::add(vec::scale(u, x), vec::scale(v, y))), .5f);
            };
            quad(point(-1, -1), point(1, -1), point(1, 1), point(-1, 1), vec::scale(normal, side));
        }
    }
    for (int i = 0; i < SIDES; ++i) {
        auto rim = [](float step) {
            float a = step * 6.2831853f / SIDES;
            return Float3{cosf(a), 0, sinf(a)};
        };
        Float3 a = vec::scale(rim(i), .5f), b = vec::scale(rim(i + 1), .5f);
        a.y = b.y = -.5f;
        const Float3 up = {0, 1, 0};
        quad(a, b, vec::add(b, up), vec::add(a, up), rim(i + .5f));
        for (float sign : {-1.f, 1.f}) {
            a.y = b.y = sign * .5f;
            for (Float3 point : {a, b, Float3{0, a.y, 0}}) {
                indices[index++] = vertex;
                vertices[vertex++] = {point, {0, sign, 0}};
            }
        }
    }
    auto sphere = [](float i, float j) {
        float a = i * 6.2831853f / SIDES;
        float b = (j / LATITUDES - .5f) * 3.14159265f;
        return Float3{cosf(a) * cosf(b), sinf(b), sinf(a) * cosf(b)};
    };
    for (int i = 0; i < SIDES; ++i)
        for (int j = 0; j < LATITUDES; ++j) {
            auto point = [&](int x, int y) { return vec::scale(sphere(x, y), .5f); };
            quad(point(i, j), point(i + 1, j), point(i + 1, j + 1), point(i, j + 1), sphere(i + .5f, j + .5f));
        }
    quad({-.5f, 0, -.5f}, {.5f, 0, -.5f}, {.5f, 0, .5f}, {-.5f, 0, .5f}, {0, 1, 0});
    for (int i = 0; i < 12; ++i)
        indices[index + i] = indices[BALL_END + i % 6];
}
}
