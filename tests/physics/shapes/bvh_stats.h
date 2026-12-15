#pragma once

#include "tumble/physics/shapes/utils/bvh.h"
#include "tumble/util/collections.h"
#include "test.h"

struct BvhStats {
    uint32_t node_count;
    uint32_t leaf_count;
    uint32_t min_depth;
    uint32_t max_depth;
    float avg_depth;
    uint32_t total_children;
};

inline BvhStats bvh_stats(const BvhNode *nodes, uint32_t node_count) {
    BvhStats result = {};
    if (node_count == 0) return result;

    struct StackEntry {
        int32_t node;
        uint32_t depth;
    };

    uint32_t depth_sum = 0;
    uint32_t min_depth = 0xffffffffu;
    collections::Array<StackEntry> stack = {};
    stack.push({0, 0});

    while (stack.length > 0) {
        const StackEntry entry = stack[stack.length - 1];
        stack.length--;
        result.node_count++;

        if (bvh::node_is_leaf(nodes, entry.node)) {
            result.leaf_count++;
            result.total_children += (uint32_t)(-(nodes[entry.node].axis_or_count + 1));
            if (entry.depth < min_depth) min_depth = entry.depth;
            if (entry.depth > result.max_depth) result.max_depth = entry.depth;
            depth_sum += entry.depth;
        } else {
            stack.push({bvh::node_right(nodes, entry.node), entry.depth + 1});
            stack.push({bvh::node_left(entry.node), entry.depth + 1});
        }
    }

    result.min_depth = min_depth;
    result.avg_depth = result.leaf_count > 0 ? (float)depth_sum / (float)result.leaf_count : 0.0f;
    return result;
}
