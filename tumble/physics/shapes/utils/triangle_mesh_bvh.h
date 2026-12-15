#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/mat4f.h"
#include "tumble/physics/shapes/utils/bvh.h"
#include "tumble/physics/shapes/utils/triangle_mesh_data.h"
#include "tumble/util/assert.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

// a binary bvh over a mesh's triangles; building it reorders them so every leaf holds a contiguous range

namespace triangle_mesh_bvh {

/** cost of traversing a bvh node */
constexpr float TRAVERSAL_COST = 1.0f;

/** cost of intersecting a triangle */
constexpr float TRIANGLE_INTERSECT_COST = 1.25f;

/** number of bins to use for sah */
constexpr uint32_t BIN_COUNT = 32;

constexpr uint32_t MAX_DEPTH = 127;
constexpr uint32_t STACK_SIZE = MAX_DEPTH + 1;

}  // namespace triangle_mesh_bvh

/** settings for bvh construction */
struct TriangleMeshBvhBuildSettings {
    /** split strategy to use */
    TriangleMeshShape::BvhSplitStrategy strategy = TriangleMeshShape::BvhSplitStrategy::CENTER;

    /** maximum triangles per leaf node */
    uint32_t max_leaf_tris = 8;
};

namespace triangle_mesh_bvh {

/** get triangle start index (leaf only) */
inline uint32_t node_tri_start(const BvhNode *nodes, int32_t node) { return (uint32_t)nodes[node].right_or_start; }

/** get triangle count (leaf only). decodes from negative flag. */
inline uint32_t node_tri_count(const BvhNode *nodes, int32_t node) { return (uint32_t)(-(nodes[node].axis_or_count + 1)); }

struct LocalBoundsTest {
    Mat4f linear;
    Mat4f magnitude;

    LocalBoundsTest(const Mat4f &mesh_to_shape, Vec3f scale)
        : linear(mat4f::scale(mesh_to_shape, scale)),
          magnitude{{v4f::abs(linear.c[0]), v4f::abs(linear.c[1]), v4f::abs(linear.c[2]), v4f::zero()}} {}

    bool intersects(const AABox &box, Vec3f offset, Vec3f half_extent) const {
        const Vec3f center = vec3f::add(offset, mat4f::multiply3x3_vec(linear, aabox::center(box)));
        const Vec3f extent = vec3f::add(half_extent, mat4f::multiply3x3_vec(magnitude, aabox::extents(box)));
        return !(v4f::bitmask(v4f::gt(vec3f::abs(center).v, extent.v)) & 7u);
    }
};

struct Entry {
    int32_t node;
    float fraction;
};

template <typename Distance, typename Cutoff, typename Nearer, typename Visit>
static void walk_triangles(const TriangleMeshShape::Data &data, Distance distance, Cutoff cutoff, Nearer nearer, Visit visit) {
    const BvhNode *nodes = data.nodes;
    Entry stack[triangle_mesh_bvh::STACK_SIZE];
    uint32_t size = 0;
    stack[size++] = {0, -scalar::INF};
    while (size > 0) {
        const Entry entry = stack[--size];
        if (entry.fraction >= cutoff()) continue;
        if (bvh::node_is_leaf(nodes, entry.node)) {
            const uint32_t start = triangle_mesh_bvh::node_tri_start(nodes, entry.node);
            const uint32_t count = triangle_mesh_bvh::node_tri_count(nodes, entry.node);
            for (uint32_t i = start; i < start + count; i++) {
                if (!visit(i)) return;
            }
            continue;
        }
        const int32_t left = bvh::node_left(entry.node);
        const int32_t right = bvh::node_right(nodes, entry.node);
        const Entry a{left, distance(left)}, b{right, distance(right)};
        const float limit = cutoff();
        TUMBLE_ASSERT(size + 2 <= triangle_mesh_bvh::STACK_SIZE);
        if (a.fraction < limit && b.fraction < limit) {
            const bool left_first = nearer(a, b);
            stack[size++] = left_first ? b : a;
            stack[size++] = left_first ? a : b;
        } else if (a.fraction < limit) {
            stack[size++] = a;
        } else if (b.fraction < limit) {
            stack[size++] = b;
        }
    }
}

/**
 * builds the bvh over data's triangles into `out` (pre-order, the root at 0; empty when there are
 * no triangles), reordering data.triangles.
 */
void build(collections::Array<BvhNode> &out, TriangleMeshShape::Data &data, const TriangleMeshBvhBuildSettings &settings);

}  // namespace triangle_mesh_bvh

TUMBLE_NAMESPACE_END
