#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/simd.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/broadphase/body_visitor.h"
#include "tumble/physics/collision/cast_ray_vs_shape.h"
#include "tumble/physics/filter.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

/**
 * leaves are fat boxes, a body's box grown by the expansion margin and replaced only when the body escapes it, which the
 * persistent pairs key on. a changed body widens its ancestors and marks the path; a rebuild re-partitions the marked
 * part and keeps the unmarked subtrees whole
 */
struct QuadTree {
    /** a body's index, or a node's index with quad_tree::IS_NODE set */
    using NodeId = uint32_t;

      // namespace quad_tree

    /**
     * four children, their bounds per axis so a test against all four is one 4-wide compare per bound. 124 bytes of
     * fields, aligned to 16 so every node's bounds load as whole lanes
     */
    struct alignas(16) Node {
        /** bounds of the four children, per axis; an empty child is inverted at quad_tree::LARGE_FLOAT */
        float bounds_min_x[4];
        float bounds_min_y[4];
        float bounds_min_z[4];
        float bounds_max_x[4];
        float bounds_max_y[4];
        float bounds_max_z[4];
        /** a child node or body per slot, quad_tree::INVALID_NODE_ID when empty */
        NodeId child_node_id[4];
        uint32_t parent_node_index;
        /** this part of the tree changed since the last rebuild; if not, a rebuild grafts it as one unit */
        uint32_t is_changed;
        uint32_t moved_children;
        /** moved_children holds only while this is the tree's moved_stamp */
        uint32_t moved_stamp;
    };

    struct BuildEntry {
        uint32_t node_index;
        int32_t child_index;
        int32_t split[5];
        uint32_t depth;
        Vec3f node_bounds_min;
        Vec3f node_bounds_max;
    };

    /** the node pool; free slots are on free_nodes */
    collections::Array<Node> nodes;
    collections::Array<uint32_t> free_nodes;
    /** the nodes a rebuild replaces, freed once the new tree is in */
    collections::Array<uint32_t> free_node_batch;
    uint32_t root_node;
    uint32_t num_bodies;
    uint32_t num_bodies_at_rebuild;
    /** any add, remove or escape since the last rebuild */
    bool dirty;
    /** clear_moved advances it, which empties every node's moved_children at once */
    uint32_t moved_stamp;
    /** the most fat-leaf margin, world units */
    float expansion_margin;

    collections::Array<NodeId> node_stack;
    collections::Array<NodeId> build_ids;
    collections::Array<AABox> build_bounds;
    collections::Array<AABox> bounds_stack;
    collections::Array<uint32_t> build_order;
    collections::Array<Vec3f> build_centers;
    collections::Array<BuildEntry> build_stack;
    collections::Array<uint32_t> refit_order;
};

/**
 * a part of a pair discovery that is independent of the others: a walk over the moved nodes of one tree, over a pair of subtrees
 * of two trees, or over a moved subtree against the box of a still one. what the parts of a split find, and what the split
 * finds itself, is what the walk finds
 */
struct PairWalk {
    enum Kind : uint32_t { SELF, SUBTREES, MOVED_AGAINST_STILL };
    Kind kind;
    /** the tree of the walk, or of the moved subtree */
    const QuadTree *tree_a;
    /** the other tree, or the still one */
    const QuadTree *tree_b;
    uint32_t node_a;
    uint32_t node_b;
    /** the still subtree's box grown by the margin, for a moved subtree against a still one */
    AABox box;
};

namespace quad_tree {

constexpr QuadTree::NodeId IS_NODE = 0x80000000u;
constexpr uint32_t INVALID_NODE_INDEX = 0xffffffffu;
constexpr QuadTree::NodeId INVALID_NODE_ID = 0xffffffffu;

inline bool is_valid(QuadTree::NodeId id) { return id != INVALID_NODE_ID; }
inline bool is_body(QuadTree::NodeId id) { return (id & IS_NODE) == 0; }
inline bool is_node(QuadTree::NodeId id) { return (id & IS_NODE) != 0 && id != INVALID_NODE_ID; }
inline uint32_t node_index(QuadTree::NodeId id) { return id & ~IS_NODE; }
inline QuadTree::NodeId from_node_index(uint32_t index) { return index | IS_NODE; }

/** the bounds of an empty child: no test ever reaches it */
constexpr float LARGE_FLOAT = 1.0e30f;

/** the levels of a freshly built tree born changed, so they are rebuilt every time */
constexpr uint32_t MAX_DEPTH_MARK_CHANGED = 5;

}
static_assert(sizeof(QuadTree::Node) == 128);

namespace quad_tree {

/** an empty tree */
QuadTree create();

/** the body's fat box as a leaf at the root, or in a new root over the old one; the body's broadphase_node is set */
void add(QuadTree &tree, RigidBody *body, const BodySim &sim);

/** empties the body's slot and clears its broadphase_node; ancestors keep their bounds until the rebuild */
void remove(QuadTree &tree, RigidBody *body);

/**
 * true iff the body escaped its fat box: the box is then replaced by the body's, grown by the margin (it may shrink),
 * and the ancestors widened to fit and marked changed. false when the fat box still holds the body.
 */
bool update(QuadTree &tree, const RigidBody *body, const BodySim &sim);
/** whether the body has left its fat box; reads the tree only */
bool escapes(const QuadTree &tree, const RigidBody *body, const BodySim &sim);
/** the fat box of a body that escapes it replaced by the body's, the ancestors only marked: refit fits them before the tree is next read */
void move_escaped(QuadTree &tree, const RigidBody *body, const BodySim &sim);
/** the body's leaf and its ancestors marked moved, its fat box kept, so the next pair finding queries it again */
void mark_moved(QuadTree &tree, const RigidBody *body);
/** each node on a moved path fitted to its children, deepest first */
void refit(QuadTree &tree);

/** the changed part rebuilt, then the nodes it replaced freed */
void rebuild(QuadTree &tree, const Bodies &bodies);

/** the bounds of every body's fat box; empty when there are none */
AABox bounds(const QuadTree &tree);

/** the body's fat box, from its slot */
AABox read_body_bounds(const QuadTree &tree, const RigidBody &body);
void set_cast_bounds(QuadTree &tree, const RigidBody &body, AABox bounds);

/** overlap walk against the fat boxes, no tight re-test and no filtering: the persistent pairs' discovery */
void intersect_aabb_fat_leaves(const Bodies &bodies, const QuadTree &tree, const AABox &aabb, BodyVisitor &visitor);

void intersect_aabb(const Bodies &bodies, const QuadTree &tree, const AABox &aabb, const Filter &query_filter, BodyVisitor &visitor);

void intersect_point(const Bodies &bodies, const QuadTree &tree, Vec3f point, const Filter &query_filter, BodyVisitor &visitor);

/** the bodies whose box is within radius of the centre, faces included */
void intersect_sphere(const Bodies &bodies, const QuadTree &tree, Vec3f center, float radius, const Filter &query_filter,
                      BodyVisitor &visitor);

/** the bodies whose box overlaps the oriented box */
void intersect_oriented_box(const Bodies &bodies, const QuadTree &tree, const OrientedBox &box, const Filter &query_filter,
                            BodyVisitor &visitor);

void clear_moved(QuadTree &tree);

/** appends the walks that find the pairs among the tree's moved bodies and between them and the rest */
void plan_moved_pairs(collections::Array<PairWalk> &walks, const QuadTree &tree);

/** appends the walks that find the pairs between the two trees' bodies where either moved, the bodies' boxes within margin of each other */
void plan_moved_pairs(collections::Array<PairWalk> &walks, const QuadTree &tree_a, const QuadTree &tree_b, float margin);

/** appends to parts the walks one step down a walk, and pairs to out that the step finds itself: the same as the walk finds, in more parts */
void split_pair_walk(collections::Array<PairWalk> &parts, collections::Array<uint32_t> &out, const PairWalk &walk, float margin);

/** appends to out the body pairs a walk finds, as two indices each, a pair possibly more than once */
void run_pair_walk(collections::Array<uint32_t> &out, const PairWalk &walk, float margin);

/** visit every body in the tree: no filtering, no aabb tests */
void walk(const Bodies &bodies, const QuadTree &tree, BodyVisitor &visitor);

void cast_ray(const Bodies &bodies, const QuadTree &tree, const Rayf &ray, const Filter &query_filter, BodyVisitor &visitor);

void cast_aabb(const Bodies &bodies, const QuadTree &tree, const AABox &cast_bounds, Vec3f displacement, const Filter &query_filter,
               BodyVisitor &visitor);

}  // namespace quad_tree

TUMBLE_NAMESPACE_END
