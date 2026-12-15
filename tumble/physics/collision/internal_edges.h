#pragma once

#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/collision/active_edges.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace internal_edges {

inline Vec3f position(const Float3 &vertex) { return vec3f::load(vertex); }
inline Vec3f position(Vec3f vertex) { return vertex; }

struct Alignment {
    float projection;
    float length;
};

inline Alignment face_alignment(const Vec3f *vertices, uint32_t count, Vec3f normal) {
    if (count < 3) return {};
    const Vec3f face = vec3f::cross(vec3f::subtract(vertices[1], vertices[0]), vec3f::subtract(vertices[2], vertices[0]));
    return {vec3f::dot(face, normal), vec3f::length(face)};
}

inline bool is_face(float projection, float threshold = active_edges::COS_1_DEGREE) { return projection > threshold; }

template <typename Vertex>
struct Contact {
    SubShapeId id;
    const Vertex *vertices;
    uint32_t count;
    Vec3f point;
};

template <typename Features>
bool is_voided(const Features &features, SubShapeId id, Vec3f vertex, float tolerance_sq) {
    for (uint32_t i = 0; i < features.length; i++) {
        if (features[i].sub_shape_id == id && vec3f::squared_distance(position(features[i].feature), vertex) <= tolerance_sq) return true;
    }
    return false;
}

template <typename Features, typename Vertex>
void void_vertices(Features &features, SubShapeId id, const Vertex *vertices, uint32_t count, float tolerance_sq) {
    for (uint32_t i = 0; i < count; i++) {
        if (!is_voided(features, id, position(vertices[i]), tolerance_sq)) features.push({vertices[i], id});
    }
}

template <typename Features, typename Vertex>
bool nearest_feature_is_voided(const Features &features, SubShapeId id, const Vertex *vertices, uint32_t count, Vec3f contact, float tolerance_sq) {
    float best_distance_sq = scalar::FLOAT_MAX;
    uint32_t best_first = 0;
    uint32_t best_second = 0;
    uint32_t previous = count - 1;
    Vec3f v1 = vec3f::subtract(position(vertices[previous]), contact);
    for (uint32_t current = 0; current < count; current++) {
        const Vec3f v2 = vec3f::subtract(position(vertices[current]), contact);
        const Vec3f v1_v2 = vec3f::subtract(v2, v1);
        const float denominator = vec3f::squared_length(v1_v2);
        float length_sq = -1.0f;
        bool on_edge = false;
        if (denominator < scalar::FLOAT_EPSILON * scalar::FLOAT_EPSILON) {
            length_sq = vec3f::squared_length(v1);
        } else {
            const float fraction = -vec3f::dot(v1, v1_v2) / denominator;
            if (fraction < 1.0e-6f) {
                length_sq = vec3f::squared_length(v1);
            } else if (fraction < 1.0f - 1.0e-6f) {
                length_sq = vec3f::squared_length(vec3f::add(v1, vec3f::scale(v1_v2, fraction)));
                on_edge = true;
            }
        }
        if (length_sq >= 0.0f && length_sq < best_distance_sq) {
            best_distance_sq = length_sq;
            best_first = previous;
            best_second = on_edge ? current : previous;
        }
        previous = current;
        v1 = v2;
    }
    return is_voided(features, id, position(vertices[best_first]), tolerance_sq) &&
           (best_first == best_second || is_voided(features, id, position(vertices[best_second]), tolerance_sq));
}

template <typename Features, typename Depth, typename GetContact, typename Emit>
void suppress(Features &features, uint32_t *order, uint32_t count, float tolerance_sq, Depth depth, GetContact contact, Emit emit) {
    sort::insertion_sort(order, order + count, [&](uint32_t a, uint32_t b) { return depth(a) > depth(b); });
    for (uint32_t i = 0; i < count; i++) {
        const auto face = contact(order[i]);
        if (!nearest_feature_is_voided(features, face.id, face.vertices, face.count, face.point, tolerance_sq)) emit(order[i]);
        void_vertices(features, face.id, face.vertices, face.count, tolerance_sq);
    }
}

}

TUMBLE_NAMESPACE_END
