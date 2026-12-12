#include "tumble/physics/broadphase/quad_tree.h"

#include "tumble/math/aabox.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/util/assert.h"
#include "tumble/util/bits.h"

TUMBLE_NAMESPACE_BEGIN

namespace quad_tree {



static void init_node(QuadTree::Node &node, bool is_changed) {
    for (uint32_t i = 0; i < 4; i++) {
        node.bounds_min_x[i] = LARGE_FLOAT;
        node.bounds_min_y[i] = LARGE_FLOAT;
        node.bounds_min_z[i] = LARGE_FLOAT;
        node.bounds_max_x[i] = -LARGE_FLOAT;
        node.bounds_max_y[i] = -LARGE_FLOAT;
        node.bounds_max_z[i] = -LARGE_FLOAT;
        node.child_node_id[i] = INVALID_NODE_ID;
    }
    node.parent_node_index = INVALID_NODE_INDEX;
    node.is_changed = is_changed ? 1 : 0;
    node.leaf_count = 0;
    node.moved_children = 0;
}

static uint32_t moved_lanes(const QuadTree &tree, const QuadTree::Node &node) { return node.moved_stamp == tree.moved_stamp ? node.moved_children : 0u; }

static void set_moved_lanes(const QuadTree &tree, QuadTree::Node &node, uint32_t lanes) {
    node.moved_children = lanes;
    node.moved_stamp = tree.moved_stamp;
}

static AABox get_child_bounds(const QuadTree::Node &node, uint32_t child_index) {
    return {vec3f::make(node.bounds_min_x[child_index], node.bounds_min_y[child_index], node.bounds_min_z[child_index]),
            vec3f::make(node.bounds_max_x[child_index], node.bounds_max_y[child_index], node.bounds_max_z[child_index])};
}

static void set_child_bounds(QuadTree::Node &node, uint32_t child_index, const AABox &bounds) {
    node.bounds_min_x[child_index] = vec3f::x(bounds.min);
    node.bounds_min_y[child_index] = vec3f::y(bounds.min);
    node.bounds_min_z[child_index] = vec3f::z(bounds.min);
    node.bounds_max_x[child_index] = vec3f::x(bounds.max);
    node.bounds_max_y[child_index] = vec3f::y(bounds.max);
    node.bounds_max_z[child_index] = vec3f::z(bounds.max);
}

static void invalidate_child_bounds(QuadTree::Node &node, uint32_t child_index) {
    node.bounds_min_x[child_index] = LARGE_FLOAT;
    node.bounds_min_y[child_index] = LARGE_FLOAT;
    node.bounds_min_z[child_index] = LARGE_FLOAT;
    node.bounds_max_x[child_index] = -LARGE_FLOAT;
    node.bounds_max_y[child_index] = -LARGE_FLOAT;
    node.bounds_max_z[child_index] = -LARGE_FLOAT;
}

static AABox get_node_bounds(const QuadTree::Node &node) {
    const V128 min_x = v4f::load4(node.bounds_min_x);
    const V128 min_y = v4f::load4(node.bounds_min_y);
    const V128 min_z = v4f::load4(node.bounds_min_z);
    const V128 max_x = v4f::load4(node.bounds_max_x);
    const V128 max_y = v4f::load4(node.bounds_max_y);
    const V128 max_z = v4f::load4(node.bounds_max_z);
    // across the four lanes in two shuffles; bounds hold no nan, so the lane min and max are exact
    const auto hmin = [](V128 v) {
        const V128 pairs = v4f::min(v, v4f::shuffle<2, 3, 0, 1>(v));
        return v4f::lane<0>(v4f::min(pairs, v4f::shuffle<1, 0, 3, 2>(pairs)));
    };
    const auto hmax = [](V128 v) {
        const V128 pairs = v4f::max(v, v4f::shuffle<2, 3, 0, 1>(v));
        return v4f::lane<0>(v4f::max(pairs, v4f::shuffle<1, 0, 3, 2>(pairs)));
    };
    return {vec3f::make(hmin(min_x), hmin(min_y), hmin(min_z)), vec3f::make(hmax(max_x), hmax(max_y), hmax(max_z))};
}

/** grows the child's bounds to hold the box; true when they changed */
static bool encapsulate_child_bounds(QuadTree::Node &node, uint32_t child_index, const AABox &bounds) {
    bool changed = false;
    const auto grow_min = [&](float &v, float b) {
        if (b < v) {
            v = b;
            changed = true;
        }
    };
    const auto grow_max = [&](float &v, float b) {
        if (b > v) {
            v = b;
            changed = true;
        }
    };
    grow_min(node.bounds_min_x[child_index], vec3f::x(bounds.min));
    grow_min(node.bounds_min_y[child_index], vec3f::y(bounds.min));
    grow_min(node.bounds_min_z[child_index], vec3f::z(bounds.min));
    grow_max(node.bounds_max_x[child_index], vec3f::x(bounds.max));
    grow_max(node.bounds_max_y[child_index], vec3f::y(bounds.max));
    grow_max(node.bounds_max_z[child_index], vec3f::z(bounds.max));
    return changed;
}

static uint32_t allocate_node(QuadTree &tree, bool is_changed) {
    uint32_t index;
    if (tree.free_nodes.length > 0) {
        index = tree.free_nodes.data[--tree.free_nodes.length];
    } else {
        index = tree.nodes.length;
        tree.nodes.push({});
    }
    init_node(tree.nodes[index], is_changed);
    tree.nodes[index].moved_stamp = tree.moved_stamp;
    return index;
}

// a body's place in the tree, in its broadphase_node: node index in the low 30 bits, child index in the top 2

static void get_body_location(const RigidBody &body, uint32_t &node_index, uint32_t &child_index) {
    const uint32_t location = (uint32_t)body.broadphase_node;
    node_index = location & 0x3fffffffu;
    child_index = location >> 30;
}

static void set_body_location(RigidBody &body, uint32_t node_index, uint32_t child_index) {
    TUMBLE_ASSERT(node_index <= 0x3fffffffu && child_index < 4);
    body.broadphase_node = (int32_t)(node_index | (child_index << 30));
}


QuadTree create() {
    QuadTree tree = {};
    tree.expansion_margin = 0.05f;
    tree.root_node = allocate_node(tree, false);
    return tree;
}

AABox bounds(const QuadTree &tree) {
    if (tree.num_bodies == 0) return aabox::empty();
    return get_node_bounds(tree.nodes[tree.root_node]);
}

static AABox body_bounds(const QuadTree &tree, const RigidBody &body) {
    uint32_t node_index, child_index;
    get_body_location(body, node_index, child_index);
    return get_child_bounds(tree.nodes[node_index], child_index);
}

AABox read_body_bounds(const QuadTree &tree, const RigidBody &body) { return body_bounds(tree, body); }

static void remove_descendant(QuadTree &tree, uint32_t node_index) {
    uint32_t index = node_index;
    do {
        QuadTree::Node &node = tree.nodes[index];
        node.leaf_count--;
        node.is_changed = 1;
        index = node.parent_node_index;
    } while (index != INVALID_NODE_INDEX);
}

static uint32_t child_slot(const QuadTree::Node &parent, uint32_t index) {
    const QuadTree::NodeId id = from_node_index(index);
    for (uint32_t i = 0; i < 4; i++) {
        if (parent.child_node_id[i] == id) return i;
    }
    TUMBLE_ASSERT(false);
    return 0;
}

void set_cast_bounds(QuadTree &tree, const RigidBody &body, AABox bounds) {
    uint32_t index, child;
    get_body_location(body, index, child);
    for (;;) {
        QuadTree::Node &node = tree.nodes[index];
        set_child_bounds(node, child, bounds);
        if (node.parent_node_index == INVALID_NODE_INDEX) break;
        bounds = get_node_bounds(node);
        child = child_slot(tree.nodes[node.parent_node_index], index);
        index = node.parent_node_index;
    }
}

static void widen_and_mark_moved(QuadTree &tree, uint32_t index, uint32_t child_index, const AABox &new_bounds, bool widening) {
    for (;;) {
        QuadTree::Node &node = tree.nodes[index];
        const bool was_changed = node.is_changed != 0;
        const uint32_t was_moved = moved_lanes(tree, node);
        node.is_changed = 1;
        set_moved_lanes(tree, node, was_moved | (1u << child_index));
        const uint32_t parent_index = node.parent_node_index;
        if (parent_index == INVALID_NODE_INDEX || (!widening && was_changed && was_moved != 0)) return;
        QuadTree::Node &parent = tree.nodes[parent_index];
        child_index = child_slot(parent, index);
        if (widening) widening = encapsulate_child_bounds(parent, child_index, new_bounds);
        index = parent_index;
    }
}

static bool try_insert_leaf(QuadTree &tree, uint32_t node_index, RigidBody *body, const AABox &leaf_bounds) {
    QuadTree::Node &node = tree.nodes[node_index];
    for (uint32_t child_index = 0; child_index < 4; child_index++) {
        if (node.child_node_id[child_index] != INVALID_NODE_ID) continue;
        TUMBLE_ASSERT(node_index == tree.root_node);
        node.leaf_count++;
        node.child_node_id[child_index] = body->index;
        set_body_location(*body, node_index, child_index);
        set_child_bounds(node, child_index, leaf_bounds);
        widen_and_mark_moved(tree, node_index, child_index, leaf_bounds, true);
        tree.num_bodies++;
        return true;
    }
    return false;
}

static void create_new_root(QuadTree &tree, RigidBody *body, const AABox &leaf_bounds) {
    const uint32_t root_index = tree.root_node;

    // marked changed: this is no efficient tree yet
    const uint32_t new_root_index = allocate_node(tree, true);
    QuadTree::Node &root = tree.nodes[root_index];
    QuadTree::Node &new_root = tree.nodes[new_root_index];

    // the old root as the first child, with its own bounds: nothing widens it concurrently
    new_root.leaf_count = root.leaf_count + 1;
    new_root.child_node_id[0] = from_node_index(root_index);
    set_child_bounds(new_root, 0, get_node_bounds(root));

    new_root.child_node_id[1] = body->index;
    set_child_bounds(new_root, 1, leaf_bounds);

    tree.root_node = new_root_index;
    set_body_location(*body, new_root_index, 1);
    root.parent_node_index = new_root_index;
    new_root.moved_children = (moved_lanes(tree, root) != 0 ? 1u : 0u) | 2u;
    tree.num_bodies++;
}

static constexpr float MARGIN_PER_REACH = 0.125f;

/** the expansion margin, at most an eighth of how far a convex shape reaches */
static float leaf_margin(const QuadTree &tree, const BodySim &sim) {
    return sim.convex_reach >= 0.0f ? scalar::min(tree.expansion_margin, MARGIN_PER_REACH * sim.convex_reach) : tree.expansion_margin;
}

void add(QuadTree &tree, RigidBody *body, const BodySim &sim) {
    const AABox leaf_bounds = aabox::expand_by_margin(sim.aabb, leaf_margin(tree, sim));
    tree.dirty = true;
    if (!try_insert_leaf(tree, tree.root_node, body, leaf_bounds)) create_new_root(tree, body, leaf_bounds);
}

void remove(QuadTree &tree, RigidBody *body) {
    if (body->broadphase_node == -1) return;
    tree.dirty = true;

    uint32_t node_index, child_index;
    get_body_location(*body, node_index, child_index);
    body->broadphase_node = -1;

    // no query finds the slot from here; it takes adds again
    QuadTree::Node &node = tree.nodes[node_index];
    invalidate_child_bounds(node, child_index);
    node.child_node_id[child_index] = INVALID_NODE_ID;

    // volumes never shrink before the rebuild, so only the marking bubbles up
    remove_descendant(tree, node_index);
    tree.num_bodies--;
}

static void replace_leaf(QuadTree &tree, const RigidBody *body, const BodySim &sim, bool widening) {
    uint32_t node_index, child_index;
    get_body_location(*body, node_index, child_index);
    QuadTree::Node &node = tree.nodes[node_index];

    // the fat box is replaced, so the persistent pairs see where the body is now, then the ancestors widen to fit
    const AABox new_bounds = aabox::expand_by_margin(sim.aabb, leaf_margin(tree, sim));
    set_child_bounds(node, child_index, new_bounds);
    widen_and_mark_moved(tree, node_index, child_index, new_bounds, widening);
    tree.dirty = true;
}

bool escapes(const QuadTree &tree, const RigidBody *body, const BodySim &sim) {
    if (body->broadphase_node == -1) return false;
    uint32_t node_index, child_index;
    get_body_location(*body, node_index, child_index);
    return !aabox::contains(get_child_bounds(tree.nodes[node_index], child_index), sim.aabb);
}

bool update(QuadTree &tree, const RigidBody *body, const BodySim &sim) {
    if (!escapes(tree, body, sim)) return false;
    replace_leaf(tree, body, sim, true);
    return true;
}

void move_escaped(QuadTree &tree, const RigidBody *body, const BodySim &sim) { replace_leaf(tree, body, sim, false); }

void mark_moved(QuadTree &tree, const RigidBody *body) {
    if (body->broadphase_node == -1) return;
    uint32_t index, child_index;
    get_body_location(*body, index, child_index);
    for (;;) {
        QuadTree::Node &node = tree.nodes[index];
        const uint32_t was_moved = moved_lanes(tree, node);
        set_moved_lanes(tree, node, was_moved | (1u << child_index));
        const uint32_t parent_index = node.parent_node_index;
        if (was_moved != 0 || parent_index == INVALID_NODE_INDEX) return;
        child_index = child_slot(tree.nodes[parent_index], index);
        index = parent_index;
    }
}

void refit(QuadTree &tree) {
    if (moved_lanes(tree, tree.nodes[tree.root_node]) == 0) return;
    collections::Array<uint32_t> &order = tree.refit_order;
    order.length = 0;
    order.push(tree.root_node);
    for (uint32_t i = 0; i < order.length; i++) {
        const QuadTree::Node &node = tree.nodes[order[i]];
        uint32_t mask = moved_lanes(tree, node);
        while (mask != 0) {
            const uint32_t lane = bits::count_trailing_zeros(mask);
            mask &= mask - 1;
            if (is_node(node.child_node_id[lane])) order.push(node_index(node.child_node_id[lane]));
        }
    }
    for (uint32_t i = order.length; i-- > 1;) {
        const QuadTree::Node &node = tree.nodes[order[i]];
        QuadTree::Node &parent = tree.nodes[node.parent_node_index];
        set_child_bounds(parent, child_slot(parent, order[i]), get_node_bounds(node));
    }
}


static float axis(Vec3f v, uint32_t dimension) { return dimension == 0 ? vec3f::x(v) : dimension == 1 ? vec3f::y(v) : vec3f::z(v); }

/** sorts ids spatially into two groups; the second starts at mid_point. ids and centers are shuffled together */
static void partition(QuadTree::NodeId *ids, Vec3f *centers, int32_t number, int32_t &mid_point) {
    if (number <= 4) {
        mid_point = number / 2;
        return;
    }

    // the bounding box of the box centres
    Vec3f center_min = vec3f::splat(LARGE_FLOAT);
    Vec3f center_max = vec3f::splat(-LARGE_FLOAT);
    for (int32_t i = 0; i < number; i++) {
        center_min = vec3f::min(center_min, centers[i]);
        center_max = vec3f::max(center_max, centers[i]);
    }

    // the split plane, on the axis of the largest extent
    const Vec3f extent = vec3f::subtract(center_max, center_min);
    const float ex = vec3f::x(extent);
    const float ey = vec3f::y(extent);
    const float ez = vec3f::z(extent);
    const uint32_t dimension = ex > ey ? (ez > ex ? 2 : 0) : (ez > ey ? 2 : 1);
    const float split = 0.5f * axis(vec3f::add(center_min, center_max), dimension);

    int32_t start = 0;
    int32_t end = number;
    while (start < end) {
        // the first element on the right of the plane
        while (start < end && axis(centers[start], dimension) < split) start++;
        // the last element on the left of the plane
        while (start < end && axis(centers[end - 1], dimension) >= split) end--;
        if (start < end) {
            const QuadTree::NodeId id = ids[start];
            ids[start] = ids[end - 1];
            ids[end - 1] = id;
            const Vec3f center = centers[start];
            centers[start] = centers[end - 1];
            centers[end - 1] = center;
            start++;
            end--;
        }
    }
    TUMBLE_ASSERT(start == end);

    // a failed split halves by count
    mid_point = start > 0 && start < number ? start : number / 2;
}

/** sorts ids[begin, end) spatially into four groups, each from split[i] to split[i + 1] */
static void partition4(QuadTree::NodeId *ids, Vec3f *centers, int32_t begin, int32_t end, int32_t *split) {
    QuadTree::NodeId *node_ids = ids + begin;
    Vec3f *node_centers = centers + begin;
    const int32_t number = end - begin;

    partition(node_ids, node_centers, number, split[2]);
    partition(node_ids, node_centers, split[2], split[1]);
    partition(node_ids + split[2], node_centers + split[2], number - split[2], split[3]);

    split[0] = begin;
    split[1] += begin;
    split[2] += begin;
    split[3] += split[2];
    split[4] = end;
}

/** a tree over ids[0, number): the root's id (a body's own when number is 1), its bounds in out_bounds */
static QuadTree::NodeId build_tree(QuadTree &tree, const Bodies &bodies, int32_t number, uint32_t max_depth_mark_changed, AABox &out_bounds) {
    const QuadTree::NodeId *leaf_ids = tree.build_ids.data;
    const AABox *leaf_bounds = tree.build_bounds.data;
    if (number == 0) {
        out_bounds = {vec3f::splat(LARGE_FLOAT), vec3f::splat(-LARGE_FLOAT)};
        return INVALID_NODE_ID;
    }
    if (number == 1) {
        // a node returned as the root has no parent
        if (is_node(leaf_ids[0])) tree.nodes[node_index(leaf_ids[0])].parent_node_index = INVALID_NODE_INDEX;
        out_bounds = leaf_bounds[0];
        return leaf_ids[0];
    }

    // the centres of everything inserted
    collections::Array<Vec3f> &centers_vec = tree.build_centers;
    centers_vec.length = 0;
    centers_vec.reserve((uint32_t)number);
    centers_vec.length = (uint32_t)number;
    Vec3f *centers = centers_vec.data;
    for (int32_t i = 0; i < number; i++) centers[i] = aabox::center(leaf_bounds[i]);
    collections::Array<uint32_t> &order = tree.build_order;
    order.length = 0;
    order.reserve((uint32_t)number);
    order.length = (uint32_t)number;
    uint32_t *ids = order.data;
    for (int32_t i = 0; i < number; i++) ids[i] = (uint32_t)i;

    // the recursive build, on a stack of its own
    collections::Array<QuadTree::BuildEntry> &stack = tree.build_stack;
    stack.length = 0;
    const Vec3f empty_min = vec3f::splat(LARGE_FLOAT);
    const Vec3f empty_max = vec3f::splat(-LARGE_FLOAT);
    QuadTree::BuildEntry root = {};
    root.node_index = allocate_node(tree, max_depth_mark_changed > 0);
    root.child_index = -1;
    root.depth = 0;
    root.node_bounds_min = empty_min;
    root.node_bounds_max = empty_max;
    partition4(ids, centers, 0, number, root.split);
    stack.push(root);

    for (;;) {
        const uint32_t top = stack.length - 1;
        QuadTree::BuildEntry &cur = stack[top];
        cur.child_index++;

        if (cur.child_index >= 4) {
            if (top == 0) break;

            // our bounds into the parent's, and this node into the parent's slot
            QuadTree::BuildEntry &prev = stack[top - 1];
            prev.node_bounds_min = vec3f::min(prev.node_bounds_min, cur.node_bounds_min);
            prev.node_bounds_max = vec3f::max(prev.node_bounds_max, cur.node_bounds_max);
            tree.nodes[cur.node_index].parent_node_index = prev.node_index;
            QuadTree::Node &parent = tree.nodes[prev.node_index];
            parent.leaf_count += tree.nodes[cur.node_index].leaf_count;
            parent.child_node_id[prev.child_index] = from_node_index(cur.node_index);
            if (moved_lanes(tree, tree.nodes[cur.node_index]) != 0) parent.moved_children |= 1u << prev.child_index;
            set_child_bounds(parent, (uint32_t)prev.child_index, {cur.node_bounds_min, cur.node_bounds_max});
            stack.length--;
            continue;
        }

        const int32_t low = cur.split[cur.child_index];
        const int32_t high = cur.split[cur.child_index + 1];
        const int32_t num_bodies = high - low;

        if (num_bodies == 1) {
            const QuadTree::NodeId child = leaf_ids[ids[low]];
            const AABox &b = leaf_bounds[ids[low]];

            QuadTree::Node &node = tree.nodes[cur.node_index];
            node.leaf_count += is_node(child) ? tree.nodes[node_index(child)].leaf_count : 1u;
            node.child_node_id[cur.child_index] = child;
            set_child_bounds(node, (uint32_t)cur.child_index, b);
            if (is_node(child)) {
                tree.nodes[node_index(child)].parent_node_index = cur.node_index;
                if (moved_lanes(tree, tree.nodes[node_index(child)]) != 0) node.moved_children |= 1u << cur.child_index;
            } else {
                RigidBody &body = *bodies.pool[child];
                set_body_location(body, cur.node_index, (uint32_t)cur.child_index);
                if (body.in_move_set) node.moved_children |= 1u << cur.child_index;
            }

            cur.node_bounds_min = vec3f::min(cur.node_bounds_min, b.min);
            cur.node_bounds_max = vec3f::max(cur.node_bounds_max, b.max);
        } else if (num_bodies > 1) {
            const uint32_t next_depth = cur.depth + 1;
            QuadTree::BuildEntry next = {};
            next.node_index = allocate_node(tree, max_depth_mark_changed > next_depth);
            next.child_index = -1;
            next.depth = next_depth;
            next.node_bounds_min = empty_min;
            next.node_bounds_max = empty_max;
            partition4(ids, centers, low, high, next.split);
            // cur is not used past here: the push may move the stack
            stack.push(next);
        }
    }

    out_bounds = {stack[0].node_bounds_min, stack[0].node_bounds_max};
    return from_node_index(stack[0].node_index);
}

/** the new root, built from the bodies and the unchanged subtrees */
static QuadTree::NodeId update_prepare(QuadTree &tree, const Bodies &bodies, bool full_rebuild) {
    TUMBLE_ASSERT(tree.free_node_batch.length == 0);
    tree.dirty = false;
    tree.num_bodies_at_rebuild = tree.num_bodies;

    // collect the bodies and the unchanged subtrees, freeing the changed nodes into the batch
    collections::Array<QuadTree::NodeId> &ids = tree.build_ids;
    collections::Array<AABox> &leaf_bounds = tree.build_bounds;
    collections::Array<QuadTree::NodeId> &stack = tree.node_stack;
    collections::Array<AABox> &bounds_stack = tree.bounds_stack;
    ids.length = 0;
    leaf_bounds.length = 0;
    stack.length = 0;
    bounds_stack.length = 0;
    stack.push(from_node_index(tree.root_node));
    bounds_stack.push(get_node_bounds(tree.nodes[tree.root_node]));
    do {
        const QuadTree::NodeId id = stack.data[--stack.length];
        const AABox bounds = bounds_stack.data[--bounds_stack.length];
        if (is_body(id)) {
            ids.push(id);
            leaf_bounds.push(bounds);
            continue;
        }
        const uint32_t index = node_index(id);
        const QuadTree::Node &node = tree.nodes[index];
        if (!node.is_changed && !full_rebuild) {
            ids.push(id);
            leaf_bounds.push(bounds);
        } else {
            for (uint32_t i = 0; i < 4; i++) {
                if (!is_valid(node.child_node_id[i])) continue;
                stack.push(node.child_node_id[i]);
                bounds_stack.push(get_child_bounds(node, i));
            }
            tree.free_node_batch.push(index);
        }
    } while (stack.length > 0);

    TUMBLE_ASSERT(full_rebuild ? ids.length == tree.num_bodies : ids.length <= tree.num_bodies);

    if (ids.length == 0) return from_node_index(allocate_node(tree, false));

    AABox root_bounds;
    QuadTree::NodeId root_id = build_tree(tree, bodies, (int32_t)ids.length, MAX_DEPTH_MARK_CHANGED, root_bounds);
    if (is_body(root_id)) {
        // a single body needs a root node over it
        const uint32_t root_index = allocate_node(tree, false);
        QuadTree::Node &root = tree.nodes[root_index];
        set_child_bounds(root, 0, root_bounds);
        root.leaf_count = 1;
        root.child_node_id[0] = root_id;
        set_body_location(*bodies.pool[root_id], root_index, 0);
        if (bodies.pool[root_id]->in_move_set) root.moved_children = 1u;
        root_id = from_node_index(root_index);
    }
    return root_id;
}

/** the new tree becomes the current one, and the nodes it replaced are free */
static void update_finalize(QuadTree &tree, QuadTree::NodeId root_id) {
    tree.root_node = node_index(root_id);
    TUMBLE_ASSERT(tree.nodes[tree.root_node].leaf_count == tree.num_bodies);
    for (uint32_t i = 0; i < tree.free_node_batch.length; i++) tree.free_nodes.push(tree.free_node_batch[i]);
    tree.free_node_batch.length = 0;
}

void rebuild(QuadTree &tree, const Bodies &bodies) { update_finalize(tree, update_prepare(tree, bodies, false)); }


template <typename T>
using WalkStack = collections::LocalArray<T, 128>;

static QuadTree::NodeId *reserve_stack(WalkStack<QuadTree::NodeId> &stack, uint32_t top) {
    stack.grow_preserving(top + 5);
    return stack.data();
}

/** the closed overlap of the query box with the four children: a lane mask in the low four bits */
static inline uint32_t overlap4(const QuadTree::Node &node, V128 query_min_x, V128 query_min_y, V128 query_min_z, V128 query_max_x, V128 query_max_y,
                                V128 query_max_z) {
    const V128 x = v4f::bit_and(v4f::le(v4f::load4(node.bounds_min_x), query_max_x), v4f::ge(v4f::load4(node.bounds_max_x), query_min_x));
    const V128 y = v4f::bit_and(v4f::le(v4f::load4(node.bounds_min_y), query_max_y), v4f::ge(v4f::load4(node.bounds_max_y), query_min_y));
    const V128 z = v4f::bit_and(v4f::le(v4f::load4(node.bounds_min_z), query_max_z), v4f::ge(v4f::load4(node.bounds_max_z), query_min_z));
    return v4f::bitmask(v4f::bit_and(v4f::bit_and(x, y), z));
}

/** whether the point lies in each of the four children, faces included */
static inline uint32_t contains4(const QuadTree::Node &node, V128 px, V128 py, V128 pz) {
    const V128 x = v4f::bit_and(v4f::ge(px, v4f::load4(node.bounds_min_x)), v4f::le(px, v4f::load4(node.bounds_max_x)));
    const V128 y = v4f::bit_and(v4f::ge(py, v4f::load4(node.bounds_min_y)), v4f::le(py, v4f::load4(node.bounds_max_y)));
    const V128 z = v4f::bit_and(v4f::ge(pz, v4f::load4(node.bounds_min_z)), v4f::le(pz, v4f::load4(node.bounds_max_z)));
    return v4f::bitmask(v4f::bit_and(v4f::bit_and(x, y), z));
}

/** within radius_sq of the centre, for four boxes given as six lanes of bounds: jolt's AABox4VsSphere */
static inline uint32_t sphere4(V128 min_x, V128 min_y, V128 min_z, V128 max_x, V128 max_y, V128 max_z, V128 cx, V128 cy, V128 cz,
                               V128 radius_sq) {
    const V128 dx = v4f::sub(v4f::min(v4f::max(cx, min_x), max_x), cx);
    const V128 dy = v4f::sub(v4f::min(v4f::max(cy, min_y), max_y), cy);
    const V128 dz = v4f::sub(v4f::min(v4f::max(cz, min_z), max_z), cz);
    const V128 distance_sq = v4f::add(v4f::add(v4f::mul(dx, dx), v4f::mul(dy, dy)), v4f::mul(dz, dz));
    return v4f::bitmask(v4f::le(distance_sq, radius_sq));
}

/** an oriented box's terms for the separating axis test, worked out once a query */
struct BoxAxes {
    /** orientation(row, column): the rotation's rows of each column */
    float rotation[3][3];
    /** |rotation(i, k)| + epsilon at [k][i], so parallel edges' near null cross products don't separate */
    float abs_rotation[3][3];
    V128 translation[3];
    float half_extents[3];
};

static BoxAxes box_axes(const OrientedBox &box) {
    // jolt's epsilon for AABox4VsBox
    constexpr float EPSILON = 1.0e-6f;
    BoxAxes axes;
    for (int k = 0; k < 3; k++) {
        float column[4];
        v4f::store4(column, box.orientation.c[k]);
        for (int i = 0; i < 3; i++) {
            axes.rotation[i][k] = column[i];
            axes.abs_rotation[k][i] = scalar::abs(column[i]) + EPSILON;
        }
    }
    float translation[4];
    v4f::store4(translation, box.orientation.c[3]);
    float half_extents[4];
    v4f::store4(half_extents, box.half_extents.v);
    for (int i = 0; i < 3; i++) {
        axes.translation[i] = v4f::splat(translation[i]);
        axes.half_extents[i] = half_extents[i];
    }
    return axes;
}

/**
 * the oriented box overlaps each of four boxes given as six lanes of bounds: jolt's AABox4VsBox, from real time collision
 * detection 4.4.1, with a the aligned boxes and b the oriented one so its orientation needs no inverse
 */
static inline uint32_t oriented_box4(const BoxAxes &b, V128 min_x, V128 min_y, V128 min_z, V128 max_x, V128 max_y, V128 max_z) {
    const V128 half = v4f::splat(0.5f);
    // b's centre in the space of each a
    const V128 t[3] = {v4f::sub(b.translation[0], v4f::mul(half, v4f::add(min_x, max_x))),
                       v4f::sub(b.translation[1], v4f::mul(half, v4f::add(min_y, max_y))),
                       v4f::sub(b.translation[2], v4f::mul(half, v4f::add(min_z, max_z)))};
    const V128 a[3] = {v4f::mul(half, v4f::sub(max_x, min_x)), v4f::mul(half, v4f::sub(max_y, min_y)), v4f::mul(half, v4f::sub(max_z, min_z))};
    const float(&r)[3][3] = b.rotation;
    const float(&abs_r)[3][3] = b.abs_rotation;
    const float(&e)[3] = b.half_extents;
    const auto s = [](float value) { return v4f::splat(value); };

    V128 overlaps = v4f::eq(v4f::zero(), v4f::zero());
    const auto test = [&](V128 distance, V128 ra, V128 rb) { overlaps = v4f::bit_and(overlaps, v4f::le(v4f::abs(distance), v4f::add(ra, rb))); };

    // axes a0, a1, a2
    for (int i = 0; i < 3; i++) test(t[i], a[i], s(e[0] * abs_r[0][i] + e[1] * abs_r[1][i] + e[2] * abs_r[2][i]));

    // axes b0, b1, b2
    for (int i = 0; i < 3; i++) {
        const V128 ra = v4f::add(v4f::add(v4f::mul(a[0], s(abs_r[i][0])), v4f::mul(a[1], s(abs_r[i][1]))), v4f::mul(a[2], s(abs_r[i][2])));
        const V128 distance = v4f::add(v4f::add(v4f::mul(t[0], s(r[0][i])), v4f::mul(t[1], s(r[1][i]))), v4f::mul(t[2], s(r[2][i])));
        test(distance, ra, s(e[i]));
    }

    // a0 x b0, a0 x b1, a0 x b2
    test(v4f::sub(v4f::mul(t[2], s(r[1][0])), v4f::mul(t[1], s(r[2][0]))), v4f::add(v4f::mul(a[1], s(abs_r[0][2])), v4f::mul(a[2], s(abs_r[0][1]))),
         s(e[1] * abs_r[2][0] + e[2] * abs_r[1][0]));
    test(v4f::sub(v4f::mul(t[2], s(r[1][1])), v4f::mul(t[1], s(r[2][1]))), v4f::add(v4f::mul(a[1], s(abs_r[1][2])), v4f::mul(a[2], s(abs_r[1][1]))),
         s(e[0] * abs_r[2][0] + e[2] * abs_r[0][0]));
    test(v4f::sub(v4f::mul(t[2], s(r[1][2])), v4f::mul(t[1], s(r[2][2]))), v4f::add(v4f::mul(a[1], s(abs_r[2][2])), v4f::mul(a[2], s(abs_r[2][1]))),
         s(e[0] * abs_r[1][0] + e[1] * abs_r[0][0]));

    // a1 x b0, a1 x b1, a1 x b2
    test(v4f::sub(v4f::mul(t[0], s(r[2][0])), v4f::mul(t[2], s(r[0][0]))), v4f::add(v4f::mul(a[0], s(abs_r[0][2])), v4f::mul(a[2], s(abs_r[0][0]))),
         s(e[1] * abs_r[2][1] + e[2] * abs_r[1][1]));
    test(v4f::sub(v4f::mul(t[0], s(r[2][1])), v4f::mul(t[2], s(r[0][1]))), v4f::add(v4f::mul(a[0], s(abs_r[1][2])), v4f::mul(a[2], s(abs_r[1][0]))),
         s(e[0] * abs_r[2][1] + e[2] * abs_r[0][1]));
    test(v4f::sub(v4f::mul(t[0], s(r[2][2])), v4f::mul(t[2], s(r[0][2]))), v4f::add(v4f::mul(a[0], s(abs_r[2][2])), v4f::mul(a[2], s(abs_r[2][0]))),
         s(e[0] * abs_r[1][1] + e[1] * abs_r[0][1]));

    // a2 x b0, a2 x b1, a2 x b2
    test(v4f::sub(v4f::mul(t[1], s(r[0][0])), v4f::mul(t[0], s(r[1][0]))), v4f::add(v4f::mul(a[0], s(abs_r[0][1])), v4f::mul(a[1], s(abs_r[0][0]))),
         s(e[1] * abs_r[2][2] + e[2] * abs_r[1][2]));
    test(v4f::sub(v4f::mul(t[1], s(r[0][1])), v4f::mul(t[0], s(r[1][1]))), v4f::add(v4f::mul(a[0], s(abs_r[1][1])), v4f::mul(a[1], s(abs_r[1][0]))),
         s(e[0] * abs_r[2][2] + e[2] * abs_r[0][2]));
    test(v4f::sub(v4f::mul(t[1], s(r[0][2])), v4f::mul(t[0], s(r[1][2]))), v4f::add(v4f::mul(a[0], s(abs_r[2][1])), v4f::mul(a[1], s(abs_r[2][0]))),
         s(e[0] * abs_r[1][2] + e[1] * abs_r[0][2]));

    return v4f::bitmask(overlaps);
}

/**
 * the overlap walks: from the root, a node's children whose lanes the test sets are pushed in lane order, and the walk
 * pops from the top. leaf(body) returns false to stop the walk.
 */
template <typename Test, typename Leaf>
static void walk_tree(const QuadTree &tree, const Bodies &bodies, Test test, Leaf leaf) {
    WalkStack<QuadTree::NodeId> walk_stack;
    QuadTree::NodeId *stack = reserve_stack(walk_stack, 0);
    int32_t top = 0;
    stack[0] = from_node_index(tree.root_node);
    do {
        const QuadTree::NodeId id = stack[top];
        if (is_body(id)) {
            if (!leaf(bodies.pool[id])) return;
        } else if (is_valid(id)) {
            stack = reserve_stack(walk_stack, (uint32_t)top);
            const QuadTree::Node &node = tree.nodes[node_index(id)];
            uint32_t mask = test(node) & 0xfu;
            while (mask != 0) {
                const uint32_t lane = bits::count_trailing_zeros(mask);
                mask &= mask - 1;
                stack[top++] = node.child_node_id[lane];
            }
        }
        --top;
    } while (top >= 0);
}

/**
 * a ray segment for the slab tests: origin, per-axis reciprocal of the direction (0 on an axis the
 * ray runs parallel to) and the segment's end in t.
 */
struct SlabRay {
    V128 origin;
    V128 inv;
    V128 parallel;
    float t_max;
};

static inline SlabRay slab_ray(V128 origin, V128 inv, float t_max) { return {origin, inv, v4f::eq(inv, v4f::zero()), t_max}; }

/**
 * entry t of the segment into a box, in [0, t_max], or infinity when the segment misses the box or
 * the box lies entirely behind the origin. the three slabs side by side in the lanes.
 */
static inline float slab_entry(const SlabRay &ray, V128 min, V128 max) {
    // parallel to a slab: the segment stays at the origin there, which must lie inside it
    const uint32_t outside = v4f::bitmask(v4f::lt(ray.origin, min)) | v4f::bitmask(v4f::gt(ray.origin, max));
    if (outside & v4f::bitmask(ray.parallel) & 7u) return scalar::INF;
    const V128 t0 = v4f::mul(v4f::sub(min, ray.origin), ray.inv);
    const V128 t1 = v4f::mul(v4f::sub(max, ray.origin), ray.inv);
    const V128 ordered = v4f::lt(t0, t1);
    const V128 near = v4f::select(v4f::zero(), v4f::select(t0, t1, ordered), ray.parallel);
    const V128 far = v4f::select(v4f::splat(ray.t_max), v4f::select(t1, t0, ordered), ray.parallel);
    const float t_min = scalar::max(scalar::max(0.0f, v4f::lane<0>(near)), scalar::max(v4f::lane<1>(near), v4f::lane<2>(near)));
    const float t_max = scalar::min(scalar::min(ray.t_max, v4f::lane<0>(far)), scalar::min(v4f::lane<1>(far), v4f::lane<2>(far)));
    return t_max < t_min ? scalar::INF : t_min;
}

/** reciprocal of a ray displacement component, computed once per query; (nearly) zero marks the axis parallel. */
static inline float safe_reciprocal(float d) { return d > 1e-30f || d < -1e-30f ? 1.0f / d : 0.0f; }

/** the query filter's group/mask, object layer and body filter tests on a body */
static bool filter_body(const Filter &query_filter, const RigidBody *body) {
    if (!filter::should_pair_collide(query_filter.collision_groups, query_filter.collision_mask, body->collision_groups, body->collision_mask)) {
        return false;
    }
    if (!filter::filter_object_layer(query_filter, body->object_layer)) return false;
    if (query_filter.body_filter && !query_filter.body_filter(body->id, query_filter.body_filter_context)) return false;
    return true;
}

/** a box's six bounds, each across all four lanes, for the node tests */
struct SplatBox {
    V128 min_x, min_y, min_z, max_x, max_y, max_z;
};

static SplatBox splat_box(const AABox &box) {
    return {v4f::splat(vec3f::x(box.min)), v4f::splat(vec3f::y(box.min)), v4f::splat(vec3f::z(box.min)),
            v4f::splat(vec3f::x(box.max)), v4f::splat(vec3f::y(box.max)), v4f::splat(vec3f::z(box.max))};
}

void intersect_aabb_fat_leaves(const Bodies &bodies, const QuadTree &tree, const AABox &aabb, BodyVisitor &visitor) {
    if (tree.num_bodies == 0) return;
    const SplatBox s = splat_box(aabb);
    const V128 min_x = s.min_x, min_y = s.min_y, min_z = s.min_z, max_x = s.max_x, max_y = s.max_y, max_z = s.max_z;
    walk_tree(
        tree, bodies, [&](const QuadTree::Node &node) { return overlap4(node, min_x, min_y, min_z, max_x, max_y, max_z); },
        [&](const RigidBody *body) {
            visitor.visit(&visitor, body);
            return !visitor.should_exit;
        });
}

void clear_moved(QuadTree &tree) {
    if (++tree.moved_stamp != 0) return;
    for (uint32_t i = 0; i < tree.nodes.length; i++) set_moved_lanes(tree, tree.nodes[i], 0);
}

static SplatBox splat_child(const QuadTree::Node &node, uint32_t child_index, float margin) {
    return {v4f::splat(node.bounds_min_x[child_index] - margin), v4f::splat(node.bounds_min_y[child_index] - margin),
            v4f::splat(node.bounds_min_z[child_index] - margin), v4f::splat(node.bounds_max_x[child_index] + margin),
            v4f::splat(node.bounds_max_y[child_index] + margin), v4f::splat(node.bounds_max_z[child_index] + margin)};
}

static inline uint32_t overlap4(const QuadTree::Node &node, const SplatBox &box) {
    return overlap4(node, box.min_x, box.min_y, box.min_z, box.max_x, box.max_y, box.max_z) & 0xfu;
}

static void push_pair(collections::Array<uint32_t> &out, QuadTree::NodeId body_a, QuadTree::NodeId body_b) {
    out.push(body_a);
    out.push(body_b);
}

static void collide_body_and_subtree(const QuadTree &tree, uint32_t subtree, const SplatBox &box, bool body_moved,
                                     QuadTree::NodeId body, collections::Array<uint32_t> &out) {
    WalkStack<QuadTree::NodeId> walk_stack;
    QuadTree::NodeId *stack = reserve_stack(walk_stack, 0);
    int32_t top = 0;
    stack[0] = subtree;
    do {
        const QuadTree::Node &node = tree.nodes[stack[top--]];
        uint32_t mask = overlap4(node, box) & (body_moved ? 0xfu : moved_lanes(tree, node));
        stack = reserve_stack(walk_stack, (uint32_t)(top + 1));
        while (mask != 0) {
            const uint32_t lane = bits::count_trailing_zeros(mask);
            mask &= mask - 1;
            const QuadTree::NodeId child = node.child_node_id[lane];
            if (is_body(child)) {
                push_pair(out, body, child);
            } else {
                stack[++top] = node_index(child);
            }
        }
    } while (top >= 0);
}

static AABox child_box(const QuadTree::Node &node, uint32_t lane, float margin) {
    return aabox::expand_by_margin(get_child_bounds(node, lane), margin);
}

static PairWalk moved_against_still(const QuadTree &moved_tree, uint32_t moved_node, const QuadTree &still_tree, uint32_t still_node, const AABox &still_box) {
    return {PairWalk::MOVED_AGAINST_STILL, &moved_tree, &still_tree, moved_node, still_node, still_box};
}

static void collide_moved_and_still(const QuadTree &moved_tree, uint32_t moved_subtree, const QuadTree &still_tree, uint32_t still_subtree,
                                    const SplatBox &still_box, float margin, collections::Array<uint32_t> &out) {
    WalkStack<QuadTree::NodeId> walk_stack;
    QuadTree::NodeId *stack = reserve_stack(walk_stack, 0);
    int32_t top = 0;
    stack[0] = moved_subtree;
    do {
        const QuadTree::Node &node = moved_tree.nodes[stack[top--]];
        uint32_t mask = overlap4(node, still_box) & moved_lanes(moved_tree, node);
        stack = reserve_stack(walk_stack, (uint32_t)(top + 1));
        while (mask != 0) {
            const uint32_t lane = bits::count_trailing_zeros(mask);
            mask &= mask - 1;
            const QuadTree::NodeId child = node.child_node_id[lane];
            if (is_body(child)) {
                collide_body_and_subtree(still_tree, still_subtree, splat_child(node, lane, margin), true, child, out);
            } else {
                stack[++top] = node_index(child);
            }
        }
    } while (top >= 0);
}

static PairWalk body_against_subtree(const QuadTree &tree, uint32_t node, const QuadTree &body_tree, uint32_t body, const AABox &box, bool moved) {
    return {moved ? PairWalk::MOVED_BODY : PairWalk::STILL_BODY, &tree, &body_tree, node, body, box};
}

static void split_body_and_subtree(collections::Array<PairWalk> &parts, collections::Array<uint32_t> &out, const PairWalk &walk) {
    const QuadTree &tree = *walk.tree_a;
    const QuadTree::Node &node = tree.nodes[walk.node_a];
    uint32_t mask = overlap4(node, splat_box(walk.box));
    if (walk.kind == PairWalk::STILL_BODY) mask &= moved_lanes(tree, node);
    while (mask != 0) {
        const uint32_t lane = bits::count_trailing_zeros(mask);
        mask &= mask - 1;
        const QuadTree::NodeId child = node.child_node_id[lane];
        if (is_body(child)) {
            push_pair(out, walk.node_b, child);
        } else {
            PairWalk part = walk;
            part.node_a = node_index(child);
            parts.push(part);
        }
    }
}

static void split_moved_and_still(collections::Array<PairWalk> &parts, const PairWalk &walk, float margin) {
    const QuadTree &moved_tree = *walk.tree_a;
    const QuadTree::Node &node = moved_tree.nodes[walk.node_a];
    uint32_t mask = overlap4(node, splat_box(walk.box)) & moved_lanes(moved_tree, node);
    while (mask != 0) {
        const uint32_t lane = bits::count_trailing_zeros(mask);
        mask &= mask - 1;
        const QuadTree::NodeId child = node.child_node_id[lane];
        if (is_body(child)) {
            parts.push(body_against_subtree(*walk.tree_b, walk.node_b, moved_tree, child, child_box(node, lane, margin), true));
        } else {
            PairWalk part = walk;
            part.node_a = node_index(child);
            parts.push(part);
        }
    }
}

struct NodeLanes {
    V128 min_x, min_y, min_z, max_x, max_y, max_z;
};

static inline NodeLanes node_lanes(const QuadTree::Node &node, float margin) {
    const V128 m = v4f::splat(margin);
    return {v4f::sub(v4f::load4(node.bounds_min_x), m), v4f::sub(v4f::load4(node.bounds_min_y), m), v4f::sub(v4f::load4(node.bounds_min_z), m),
            v4f::add(v4f::load4(node.bounds_max_x), m), v4f::add(v4f::load4(node.bounds_max_y), m), v4f::add(v4f::load4(node.bounds_max_z), m)};
}

template <int X, int Y, int Z, int W>
static inline uint32_t overlap_rotated(const NodeLanes &a, const NodeLanes &b) {
    const V128 x = v4f::bit_and(v4f::le(a.min_x, v4f::shuffle<X, Y, Z, W>(b.max_x)), v4f::ge(a.max_x, v4f::shuffle<X, Y, Z, W>(b.min_x)));
    const V128 y = v4f::bit_and(v4f::le(a.min_y, v4f::shuffle<X, Y, Z, W>(b.max_y)), v4f::ge(a.max_y, v4f::shuffle<X, Y, Z, W>(b.min_y)));
    const V128 z = v4f::bit_and(v4f::le(a.min_z, v4f::shuffle<X, Y, Z, W>(b.max_z)), v4f::ge(a.max_z, v4f::shuffle<X, Y, Z, W>(b.min_z)));
    return v4f::bitmask(v4f::bit_and(v4f::bit_and(x, y), z)) & 0xfu;
}

static inline uint32_t rotate_bits(uint32_t mask, uint32_t rotation) { return ((mask >> rotation) | (mask << (4 - rotation))) & 0xfu; }

struct NodePair {
    uint32_t a;
    uint32_t b;
};

using PairStack = WalkStack<NodePair>;

/** a pair of children: the pairs under them found where the walk is cheap, the rest left as node pairs on the stack, or as the parts of a split */
template <bool SPLIT>
static inline void collide_children(const QuadTree &tree_a, const QuadTree::Node &node_a, uint32_t i, const QuadTree &tree_b,
                                    const QuadTree::Node &node_b, uint32_t j, float margin, PairStack &stack,
                                    collections::Array<PairWalk> *parts, collections::Array<uint32_t> &out) {
    const QuadTree::NodeId child_a = node_a.child_node_id[i];
    const QuadTree::NodeId child_b = node_b.child_node_id[j];
    const bool moved_a = ((moved_lanes(tree_a, node_a) >> i) & 1u) != 0;
    const bool moved_b = ((moved_lanes(tree_b, node_b) >> j) & 1u) != 0;
    if (is_body(child_a)) {
        if (is_body(child_b)) {
            push_pair(out, child_a, child_b);
        } else {
            if constexpr (SPLIT) parts->push(body_against_subtree(tree_b, node_index(child_b), tree_a, child_a, child_box(node_a, i, margin), moved_a));
            else collide_body_and_subtree(tree_b, node_index(child_b), splat_child(node_a, i, margin), moved_a, child_a, out);
        }
    } else if (is_body(child_b)) {
        if constexpr (SPLIT) parts->push(body_against_subtree(tree_a, node_index(child_a), tree_b, child_b, child_box(node_b, j, margin), moved_b));
        else collide_body_and_subtree(tree_a, node_index(child_a), splat_child(node_b, j, margin), moved_b, child_b, out);
    } else if (!moved_b) {
        if constexpr (SPLIT) {
            parts->push(moved_against_still(tree_a, node_index(child_a), tree_b, node_index(child_b), child_box(node_b, j, margin)));
        } else {
            collide_moved_and_still(tree_a, node_index(child_a), tree_b, node_index(child_b), splat_child(node_b, j, margin), margin, out);
        }
    } else if (!moved_a) {
        if constexpr (SPLIT) {
            parts->push(moved_against_still(tree_b, node_index(child_b), tree_a, node_index(child_a), child_box(node_a, i, margin)));
        } else {
            collide_moved_and_still(tree_b, node_index(child_b), tree_a, node_index(child_a), splat_child(node_a, i, margin), margin, out);
        }
    } else {
        stack.push({node_index(child_a), node_index(child_b)});
    }
}

template <bool SPLIT>
static inline void collide_node_pair(const QuadTree &tree_a, const QuadTree &tree_b, float margin, const NodePair &pair, PairStack &stack,
                                     collections::Array<PairWalk> *parts, collections::Array<uint32_t> &out) {
    const QuadTree::Node &node_a = tree_a.nodes[pair.a];
    const QuadTree::Node &node_b = tree_b.nodes[pair.b];
    const NodeLanes lanes_a = node_lanes(node_a, margin);
    const NodeLanes lanes_b = node_lanes(node_b, 0.0f);
    const uint32_t moved_a = moved_lanes(tree_a, node_a);
    const uint32_t moved_b = moved_lanes(tree_b, node_b);
    const uint32_t overlaps[4] = {
        overlap_rotated<0, 1, 2, 3>(lanes_a, lanes_b) & (moved_a | moved_b),
        overlap_rotated<1, 2, 3, 0>(lanes_a, lanes_b) & (moved_a | rotate_bits(moved_b, 1)),
        overlap_rotated<2, 3, 0, 1>(lanes_a, lanes_b) & (moved_a | rotate_bits(moved_b, 2)),
        overlap_rotated<3, 0, 1, 2>(lanes_a, lanes_b) & (moved_a | rotate_bits(moved_b, 3)),
    };
    for (uint32_t rotation = 0; rotation < 4; rotation++) {
        uint32_t mask = overlaps[rotation];
        while (mask != 0) {
            const uint32_t i = bits::count_trailing_zeros(mask);
            mask &= mask - 1;
            collide_children<SPLIT>(tree_a, node_a, i, tree_b, node_b, (i + rotation) & 3u, margin, stack, parts, out);
        }
    }
}

static void collide_subtrees(const QuadTree &tree_a, const QuadTree &tree_b, float margin, PairStack &stack, collections::Array<uint32_t> &out) {
    while (stack.length > 0) {
        const NodePair pair = stack.data()[--stack.length];
        collide_node_pair<false>(tree_a, tree_b, margin, pair, stack, nullptr, out);
    }
}

static void drain_node_pairs(collections::Array<PairWalk> &parts, const QuadTree &tree_a, const QuadTree &tree_b, PairStack &stack) {
    while (stack.length > 0) {
        const NodePair pair = stack.data()[--stack.length];
        parts.push({PairWalk::SUBTREES, &tree_a, &tree_b, pair.a, pair.b, {}});
    }
}

template <bool SPLIT>
static inline void collide_siblings(const QuadTree &tree, const QuadTree::Node &node, float margin, PairStack &stack,
                                    collections::Array<PairWalk> *parts, collections::Array<uint32_t> &out) {
    const uint32_t moved = moved_lanes(tree, node);
    for (uint32_t i = 0; i < 3; i++) {
        if (!is_valid(node.child_node_id[i])) continue;
        const bool moved_a = ((moved >> i) & 1u) != 0;
        uint32_t mask = overlap4(node, splat_child(node, i, margin)) & (moved_a ? 0xfu : moved) & (0xeu << i) & 0xfu;
        while (mask != 0) {
            const uint32_t j = bits::count_trailing_zeros(mask);
            mask &= mask - 1;
            collide_children<SPLIT>(tree, node, i, tree, node, j, margin, stack, parts, out);
            if constexpr (!SPLIT) collide_subtrees(tree, tree, margin, stack, out);
        }
    }
}

static void collide_moved_subtree(const QuadTree &tree, uint32_t root, float margin, collections::Array<uint32_t> &out) {
    PairStack pair_stack;
    WalkStack<QuadTree::NodeId> walk_stack;
    QuadTree::NodeId *stack = reserve_stack(walk_stack, 0);
    int32_t top = 0;
    stack[0] = root;
    do {
        const QuadTree::Node &node = tree.nodes[stack[top--]];
        collide_siblings<false>(tree, node, margin, pair_stack, nullptr, out);
        stack = reserve_stack(walk_stack, (uint32_t)(top + 1));
        uint32_t mask = moved_lanes(tree, node);
        while (mask != 0) {
            const uint32_t lane = bits::count_trailing_zeros(mask);
            mask &= mask - 1;
            const QuadTree::NodeId child = node.child_node_id[lane];
            if (is_node(child)) stack[++top] = node_index(child);
        }
    } while (top >= 0);
}

void plan_moved_pairs(collections::Array<PairWalk> &walks, const QuadTree &tree) {
    if (moved_lanes(tree, tree.nodes[tree.root_node]) == 0) return;
    walks.push({PairWalk::SELF, &tree, &tree, tree.root_node, 0, {}});
}

void plan_moved_pairs(collections::Array<PairWalk> &walks, const QuadTree &tree_a, const QuadTree &tree_b, float margin) {
    if (tree_a.num_bodies == 0 || tree_b.num_bodies == 0) return;
    const QuadTree::Node &root_a = tree_a.nodes[tree_a.root_node];
    const QuadTree::Node &root_b = tree_b.nodes[tree_b.root_node];
    const uint32_t moved_a = moved_lanes(tree_a, root_a);
    const uint32_t moved_b = moved_lanes(tree_b, root_b);
    if ((moved_a | moved_b) == 0) return;
    const AABox bounds_a = aabox::expand_by_margin(get_node_bounds(root_a), margin);
    const AABox bounds_b = get_node_bounds(root_b);
    if (!aabox::intersects(bounds_a, bounds_b)) return;
    if (moved_b == 0) {
        walks.push(moved_against_still(tree_a, tree_a.root_node, tree_b, tree_b.root_node, aabox::expand_by_margin(bounds_b, margin)));
    } else if (moved_a == 0) {
        walks.push(moved_against_still(tree_b, tree_b.root_node, tree_a, tree_a.root_node, bounds_a));
    } else {
        walks.push({PairWalk::SUBTREES, &tree_a, &tree_b, tree_a.root_node, tree_b.root_node, {}});
    }
}

uint32_t pair_walk_leaf_count(const PairWalk &walk) {
    const uint32_t count = walk.tree_a->nodes[walk.node_a].leaf_count;
    if (walk.kind == PairWalk::SUBTREES || walk.kind == PairWalk::MOVED_AGAINST_STILL) return count + walk.tree_b->nodes[walk.node_b].leaf_count;
    return count;
}

void split_pair_walk(collections::Array<PairWalk> &parts, collections::Array<uint32_t> &out, const PairWalk &walk, float margin) {
    PairStack pair_stack;
    switch (walk.kind) {
        case PairWalk::SELF: {
            const QuadTree &tree = *walk.tree_a;
            const QuadTree::Node &node = tree.nodes[walk.node_a];
            collide_siblings<true>(tree, node, margin, pair_stack, &parts, out);
            drain_node_pairs(parts, tree, tree, pair_stack);
            uint32_t mask = moved_lanes(tree, node);
            while (mask != 0) {
                const uint32_t lane = bits::count_trailing_zeros(mask);
                mask &= mask - 1;
                const QuadTree::NodeId child = node.child_node_id[lane];
                if (is_node(child)) parts.push({PairWalk::SELF, &tree, &tree, node_index(child), 0, {}});
            }
            return;
        }
        case PairWalk::SUBTREES:
            collide_node_pair<true>(*walk.tree_a, *walk.tree_b, margin, {walk.node_a, walk.node_b}, pair_stack, &parts, out);
            drain_node_pairs(parts, *walk.tree_a, *walk.tree_b, pair_stack);
            return;
        case PairWalk::MOVED_AGAINST_STILL:
            split_moved_and_still(parts, walk, margin);
            return;
        case PairWalk::MOVED_BODY:
        case PairWalk::STILL_BODY:
            split_body_and_subtree(parts, out, walk);
            return;
    }
}

void run_pair_walk(collections::Array<uint32_t> &out, const PairWalk &walk, float margin) {
    switch (walk.kind) {
        case PairWalk::SELF:
            collide_moved_subtree(*walk.tree_a, walk.node_a, margin, out);
            return;
        case PairWalk::SUBTREES: {
            PairStack pair_stack;
            pair_stack.push({walk.node_a, walk.node_b});
            collide_subtrees(*walk.tree_a, *walk.tree_b, margin, pair_stack, out);
            return;
        }
        case PairWalk::MOVED_AGAINST_STILL:
            collide_moved_and_still(*walk.tree_a, walk.node_a, *walk.tree_b, walk.node_b, splat_box(walk.box), margin, out);
            return;
        case PairWalk::MOVED_BODY:
        case PairWalk::STILL_BODY:
            collide_body_and_subtree(*walk.tree_a, walk.node_a, splat_box(walk.box), walk.kind == PairWalk::MOVED_BODY, walk.node_b, out);
            return;
    }
}

void intersect_aabb(const Bodies &bodies, const QuadTree &tree, const AABox &aabb, const Filter &query_filter, BodyVisitor &visitor) {
    if (tree.num_bodies == 0) return;
    const SplatBox s = splat_box(aabb);
    const V128 min_x = s.min_x, min_y = s.min_y, min_z = s.min_z, max_x = s.max_x, max_y = s.max_y, max_z = s.max_z;
    const AABox &query = aabb;
    walk_tree(
        tree, bodies, [&](const QuadTree::Node &node) { return overlap4(node, min_x, min_y, min_z, max_x, max_y, max_z); },
        [&](const RigidBody *body) {
            if (!filter_body(query_filter, body)) return true;
            // the fat box overlapped: the body's own box must too
            if (!aabox::intersects(bodies::sim(bodies, *body).aabb, query)) return true;
            visitor.visit(&visitor, body);
            return !visitor.should_exit;
        });
}

void intersect_point(const Bodies &bodies, const QuadTree &tree, Vec3f point, const Filter &query_filter, BodyVisitor &visitor) {
    if (tree.num_bodies == 0) return;
    const V128 px = v4f::splat(vec3f::x(point)), py = v4f::splat(vec3f::y(point)), pz = v4f::splat(vec3f::z(point));
    walk_tree(
        tree, bodies, [&](const QuadTree::Node &node) { return contains4(node, px, py, pz); },
        [&](const RigidBody *body) {
            if (!filter_body(query_filter, body)) return true;
            if (!aabox::contains_point(bodies::sim(bodies, *body).aabb, point)) return true;
            visitor.visit(&visitor, body);
            return !visitor.should_exit;
        });
}

void intersect_sphere(const Bodies &bodies, const QuadTree &tree, Vec3f center, float radius, const Filter &query_filter,
                      BodyVisitor &visitor) {
    if (tree.num_bodies == 0) return;
    const V128 cx = v4f::splat(vec3f::x(center)), cy = v4f::splat(vec3f::y(center)), cz = v4f::splat(vec3f::z(center));
    const V128 radius_sq = v4f::splat(radius * radius);
    walk_tree(
        tree, bodies,
        [&](const QuadTree::Node &node) {
            return sphere4(v4f::load4(node.bounds_min_x), v4f::load4(node.bounds_min_y), v4f::load4(node.bounds_min_z), v4f::load4(node.bounds_max_x),
                           v4f::load4(node.bounds_max_y), v4f::load4(node.bounds_max_z), cx, cy, cz, radius_sq);
        },
        [&](const RigidBody *body) {
            if (!filter_body(query_filter, body)) return true;
            // the fat box was near enough: the body's own box must be too
            const SplatBox box = splat_box(bodies::sim(bodies, *body).aabb);
            if ((sphere4(box.min_x, box.min_y, box.min_z, box.max_x, box.max_y, box.max_z, cx, cy, cz, radius_sq) &
                 1u) == 0u) {
                return true;
            }
            visitor.visit(&visitor, body);
            return !visitor.should_exit;
        });
}

void intersect_oriented_box(const Bodies &bodies, const QuadTree &tree, const OrientedBox &box, const Filter &query_filter,
                            BodyVisitor &visitor) {
    if (tree.num_bodies == 0) return;
    const BoxAxes axes = box_axes(box);
    walk_tree(
        tree, bodies,
        [&](const QuadTree::Node &node) {
            return oriented_box4(axes, v4f::load4(node.bounds_min_x), v4f::load4(node.bounds_min_y), v4f::load4(node.bounds_min_z),
                                 v4f::load4(node.bounds_max_x), v4f::load4(node.bounds_max_y), v4f::load4(node.bounds_max_z));
        },
        [&](const RigidBody *body) {
            if (!filter_body(query_filter, body)) return true;
            const SplatBox own = splat_box(bodies::sim(bodies, *body).aabb);
            if ((oriented_box4(axes, own.min_x, own.min_y, own.min_z, own.max_x, own.max_y, own.max_z) &
                 1u) == 0u) {
                return true;
            }
            visitor.visit(&visitor, body);
            return !visitor.should_exit;
        });
}

void walk(const Bodies &bodies, const QuadTree &tree, BodyVisitor &visitor) {
    if (tree.num_bodies == 0) return;
    walk_tree(
        tree, bodies,
        [](const QuadTree::Node &node) {
            uint32_t mask = 0;
            for (uint32_t i = 0; i < 4; i++) mask |= is_valid(node.child_node_id[i]) ? 1u << i : 0u;
            return mask;
        },
        [&](const RigidBody *body) {
            visitor.visit(&visitor, body);
            return !visitor.should_exit;
        });
}

/**
 * slab_entry for the four children at once: each lane's entry t of the segment into the child grown by
 * expand, in [0, t_max], or infinity when it misses, lies behind the origin, or the child is empty
 */
static inline V128 slab_entry4(const SlabRay &ray, V128 expand, const QuadTree::Node &node) {
    const V128 ex = v4f::shuffle<0, 0, 0, 0>(expand), ey = v4f::shuffle<1, 1, 1, 1>(expand), ez = v4f::shuffle<2, 2, 2, 2>(expand);
    const V128 min_x = v4f::sub(v4f::load4(node.bounds_min_x), ex), max_x = v4f::add(v4f::load4(node.bounds_max_x), ex);
    const V128 min_y = v4f::sub(v4f::load4(node.bounds_min_y), ey), max_y = v4f::add(v4f::load4(node.bounds_max_y), ey);
    const V128 min_z = v4f::sub(v4f::load4(node.bounds_min_z), ez), max_z = v4f::add(v4f::load4(node.bounds_max_z), ez);
    const V128 seg_max = v4f::splat(ray.t_max);
    const V128 zero = v4f::zero();

    V128 miss = v4f::bit_or(v4f::bit_or(v4f::gt(min_x, max_x), v4f::gt(min_y, max_y)), v4f::gt(min_z, max_z));
    V128 near = zero;
    V128 far = seg_max;
    const auto slab = [&](V128 origin, V128 inv, V128 parallel, V128 lo, V128 hi) {
        // parallel to the slab: the segment stays at the origin there, which must lie inside it
        miss = v4f::bit_or(miss, v4f::bit_and(parallel, v4f::bit_or(v4f::lt(origin, lo), v4f::gt(origin, hi))));
        const V128 t0 = v4f::mul(v4f::sub(lo, origin), inv);
        const V128 t1 = v4f::mul(v4f::sub(hi, origin), inv);
        const V128 ordered = v4f::lt(t0, t1);
        near = v4f::max(near, v4f::select(zero, v4f::select(t0, t1, ordered), parallel));
        far = v4f::min(far, v4f::select(seg_max, v4f::select(t1, t0, ordered), parallel));
    };
    slab(v4f::shuffle<0, 0, 0, 0>(ray.origin), v4f::shuffle<0, 0, 0, 0>(ray.inv), v4f::shuffle<0, 0, 0, 0>(ray.parallel), min_x, max_x);
    slab(v4f::shuffle<1, 1, 1, 1>(ray.origin), v4f::shuffle<1, 1, 1, 1>(ray.inv), v4f::shuffle<1, 1, 1, 1>(ray.parallel), min_y, max_y);
    slab(v4f::shuffle<2, 2, 2, 2>(ray.origin), v4f::shuffle<2, 2, 2, 2>(ray.inv), v4f::shuffle<2, 2, 2, 2>(ray.parallel), min_z, max_z);
    miss = v4f::bit_or(miss, v4f::lt(far, near));
    return v4f::select(v4f::splat(scalar::INF), near, miss);
}

/**
 * closest first: a node's children pushed furthest first with their entry fractions, and any entry at or past the best
 * hit so far culled. children are grown by expand (a cast shape's half extents, zero for a ray); the body's own box is
 * tested at the leaf
 */
static void cast_walk(const Bodies &bodies, const QuadTree &tree, const SlabRay &ray, V128 expand, const Filter &query_filter,
                      BodyVisitor &visitor) {
    WalkStack<QuadTree::NodeId> walk_stack;
    WalkStack<float> fraction_stack;
    QuadTree::NodeId *stack = reserve_stack(walk_stack, 0);
    float *fractions = fraction_stack.data();

    float best_fraction = visitor.early_out_fraction;
    int32_t top = 0;
    stack[0] = from_node_index(tree.root_node);
    fractions[0] = -1.0f;
    do {
        const QuadTree::NodeId id = stack[top];
        if (is_body(id)) {
            const RigidBody *body = bodies.pool[id];
            float entry = scalar::INF;
            if (filter_body(query_filter, body)) {
                const AABox &box = bodies::sim(bodies, *body).aabb;
                entry = visitor.cast_fat_leaves ? fractions[top] : slab_entry(ray, v4f::sub(box.min.v, expand), v4f::add(box.max.v, expand));
            }
            if (entry != scalar::INF) {
                visitor.fraction = entry;
                visitor.visit(&visitor, body);
                if (visitor.should_exit) return;
                // a hit may have shrunk the collector's early-out fraction
                best_fraction = visitor.early_out_fraction;
            }
        } else if (is_valid(id)) {
            stack = reserve_stack(walk_stack, (uint32_t)top);
            fraction_stack.grow_preserving(walk_stack.capacity);
            fractions = fraction_stack.data();
            const QuadTree::Node &node = tree.nodes[node_index(id)];
            const V128 entry = slab_entry4(ray, expand, node);
            float lane_fraction[4];
            v4f::store4(lane_fraction, entry);

            // furthest first, keeping only those closer than the best hit
            uint32_t count = 0;
            for (uint32_t lane = 0; lane < 4; lane++) {
                const float f = lane_fraction[lane];
                if (!(f < best_fraction)) continue;
                uint32_t at = count++;
                while (at > 0 && fractions[top + at - 1] < f) {
                    fractions[top + at] = fractions[top + at - 1];
                    stack[top + at] = stack[top + at - 1];
                    at--;
                }
                fractions[top + at] = f;
                stack[top + at] = node.child_node_id[lane];
            }
            top += (int32_t)count;
        }

        // the next entry that can still beat the best hit
        do {
            --top;
        } while (top >= 0 && !(fractions[top] < best_fraction));
    } while (top >= 0);
}

void cast_ray(const Bodies &bodies, const QuadTree &tree, const Rayf &ray, const Filter &query_filter, BodyVisitor &visitor) {
    if (tree.num_bodies == 0) return;

    // reciprocals of the displacement, once per query, for the fraction-space slab tests
    const SlabRay slab = slab_ray(
        ray.origin.v,
        v4f::make(safe_reciprocal(vec3f::x(ray.direction) * ray.length), safe_reciprocal(vec3f::y(ray.direction) * ray.length),
                  safe_reciprocal(vec3f::z(ray.direction) * ray.length), 0.0f),
        1.0f);
    cast_walk(bodies, tree, slab, v4f::zero(), query_filter, visitor);
}

void cast_aabb(const Bodies &bodies, const QuadTree &tree, const AABox &cast_bounds, Vec3f displacement, const Filter &query_filter,
               BodyVisitor &visitor) {
    if (tree.num_bodies == 0) return;

    // the box shrunk to its centre and every child grown by its half extents, then cast as a point
    const V128 cast_min = cast_bounds.min.v;
    const V128 cast_max = cast_bounds.max.v;
    const V128 origin = v4f::mul(v4f::add(cast_min, cast_max), v4f::splat(0.5f));
    const V128 half = v4f::mul(v4f::sub(cast_max, cast_min), v4f::splat(0.5f));

    // reciprocals of the displacement, once per query, for the fraction-space slab tests; a still cast is an overlap test,
    // its entries 0 or infinity
    const SlabRay ray = slab_ray(origin,
                                 v4f::make(safe_reciprocal(vec3f::x(displacement)), safe_reciprocal(vec3f::y(displacement)),
                                           safe_reciprocal(vec3f::z(displacement)), 0.0f),
                                 1.0f);
    cast_walk(bodies, tree, ray, half, query_filter, visitor);
}

}  // namespace quad_tree

TUMBLE_NAMESPACE_END
