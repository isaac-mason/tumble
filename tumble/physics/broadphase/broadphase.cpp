#include "tumble/physics/broadphase/broadphase.h"

#include "tumble/math/aabox.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace broadphase {

void init(Broadphase &out, const Layers &layers) {
    out = {};
    out.layer_count = layers.broadphase_layers;
    out.trees.reserve(2 * layers.broadphase_layers);
    for (uint32_t i = 0; i < 2 * layers.broadphase_layers; i++) out.trees.push(quad_tree::create());
}

static QuadTree &tree_of(Broadphase &broadphase, const RigidBody &body) {
    const uint32_t layer = (uint32_t)body.broadphase_layer;
    return broadphase.trees[body.motion_type == MotionType::STATIC ? static_tree_index(broadphase, layer) : layer];
}

static const QuadTree &tree_of(const Broadphase &broadphase, const RigidBody &body) {
    const uint32_t layer = (uint32_t)body.broadphase_layer;
    return broadphase.trees[body.motion_type == MotionType::STATIC ? static_tree_index(broadphase, layer) : layer];
}

void add_body(Broadphase &broadphase, const Bodies &bodies, RigidBody *body, const Layers &layers) {
    const uint32_t object_layer = body->object_layer;

    if (object_layer >= layers.object_layers) {
        TUMBLE_ASSERT(false);
        return;
    }
    const uint32_t broadphase_layer = layers.object_layer_to_broadphase_layer[object_layer];

    // sets the body's broadphase_node
    body->broadphase_layer = (int32_t)broadphase_layer;
    QuadTree &tree = tree_of(broadphase, *body);
    quad_tree::add(tree, body, bodies::sim(bodies, *body));
    if (tree.num_bodies > 2 * tree.num_bodies_at_rebuild) quad_tree::rebuild(tree, bodies);
}

void remove_body(Broadphase &broadphase, RigidBody *body) {
    if (body->broadphase_layer == -1) return;

    if (body->broadphase_node != -1) quad_tree::remove(tree_of(broadphase, *body), body);

    body->broadphase_layer = -1;
    body->broadphase_node = -1;
}

QuadTree *take_tree_to_optimize(Broadphase &broadphase) {
    const uint32_t n = broadphase.trees.length;
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t idx = (broadphase.next_tree_to_optimize + i) % n;
        QuadTree &layer_tree = broadphase.trees[idx];
        if (layer_tree.dirty) {
            broadphase.next_tree_to_optimize = (idx + 1) % n;
            return &layer_tree;
        }
    }
    return nullptr;
}

void optimize(Broadphase &broadphase, const Bodies &bodies) {
    if (QuadTree *tree = take_tree_to_optimize(broadphase)) quad_tree::rebuild(*tree, bodies);
}

bool update_body(Broadphase &broadphase, const RigidBody *body, const BodySim &sim) {
    if (body->broadphase_node == -1 || body->broadphase_layer == -1) return false;
    // an escape is a move event: the caller marks the body moved (pairs::mark_moved) so it
    // rediscovers its overlaps in the next find_colliding_pairs.
    return quad_tree::update(tree_of(broadphase, *body), body, sim);
}

bool escapes(const Broadphase &broadphase, const RigidBody *body, const BodySim &sim) {
    if (body->broadphase_node == -1 || body->broadphase_layer == -1) return false;
    return quad_tree::escapes(tree_of(broadphase, *body), body, sim);
}

void move_escaped(Broadphase &broadphase, const RigidBody *body, const BodySim &sim) {
    quad_tree::move_escaped(tree_of(broadphase, *body), body, sim);
}

void mark_body_moved(Broadphase &broadphase, const RigidBody *body) {
    if (body->broadphase_node == -1 || body->broadphase_layer == -1) return;
    quad_tree::mark_moved(tree_of(broadphase, *body), body);
}

void refit(Broadphase &broadphase) {
    for (uint32_t i = 0; i < broadphase.trees.length; i++) quad_tree::refit(broadphase.trees[i]);
}

void reinsert_body(Broadphase &broadphase, const Bodies &bodies, RigidBody *body, const Layers &layers) {
    remove_body(broadphase, body);
    add_body(broadphase, bodies, body, layers);
}

void set_cast_bounds(Broadphase &broadphase, const RigidBody &body, AABox bounds) {
    quad_tree::set_cast_bounds(tree_of(broadphase, body), body, bounds);
}

AABox read_fat_bounds(const Broadphase &broadphase, const RigidBody &body) {
    return quad_tree::read_body_bounds(tree_of(broadphase, body), body);
}

void cast_ray(const Broadphase &broadphase, const Bodies &bodies, const Rayf &ray, const Filter &query_filter,
              BodyVisitor &visitor) {
    for (uint32_t tree_index = 0; tree_index < broadphase.trees.length; tree_index++) {
        if (!filter::filter_broadphase_layer(query_filter, tree_layer(broadphase, tree_index))) continue;

        quad_tree::cast_ray(bodies, broadphase.trees[tree_index], ray, query_filter, visitor);

        if (visitor.should_exit) break;
    }
}

void intersect_aabb(const Broadphase &broadphase, const Bodies &bodies, const AABox &aabb, const Filter &query_filter,
                    BodyVisitor &visitor) {
    for (uint32_t tree_index = 0; tree_index < broadphase.trees.length; tree_index++) {
        if (!filter::filter_broadphase_layer(query_filter, tree_layer(broadphase, tree_index))) continue;

        quad_tree::intersect_aabb(bodies, broadphase.trees[tree_index], aabb, query_filter, visitor);

        if (visitor.should_exit) break;
    }
}

void intersect_sphere(const Broadphase &broadphase, const Bodies &bodies, Vec3f center, float radius, const Filter &query_filter,
                      BodyVisitor &visitor) {
    for (uint32_t tree_index = 0; tree_index < broadphase.trees.length; tree_index++) {
        if (!filter::filter_broadphase_layer(query_filter, tree_layer(broadphase, tree_index))) continue;

        quad_tree::intersect_sphere(bodies, broadphase.trees[tree_index], center, radius, query_filter, visitor);

        if (visitor.should_exit) break;
    }
}

void intersect_oriented_box(const Broadphase &broadphase, const Bodies &bodies, const OrientedBox &box, const Filter &query_filter,
                            BodyVisitor &visitor) {
    for (uint32_t tree_index = 0; tree_index < broadphase.trees.length; tree_index++) {
        if (!filter::filter_broadphase_layer(query_filter, tree_layer(broadphase, tree_index))) continue;

        quad_tree::intersect_oriented_box(bodies, broadphase.trees[tree_index], box, query_filter, visitor);

        if (visitor.should_exit) break;
    }
}

void intersect_point(const Broadphase &broadphase, const Bodies &bodies, Vec3f point, const Filter &query_filter,
                     BodyVisitor &visitor) {
    for (uint32_t tree_index = 0; tree_index < broadphase.trees.length; tree_index++) {
        if (!filter::filter_broadphase_layer(query_filter, tree_layer(broadphase, tree_index))) continue;

        quad_tree::intersect_point(bodies, broadphase.trees[tree_index], point, query_filter, visitor);

        if (visitor.should_exit) break;
    }
}

void cast_aabb(const Broadphase &broadphase, const Bodies &bodies, const AABox &bounds, Vec3f displacement,
               const Filter &query_filter, BodyVisitor &visitor) {
    for (uint32_t tree_index = 0; tree_index < broadphase.trees.length; tree_index++) {
        if (!filter::filter_broadphase_layer(query_filter, tree_layer(broadphase, tree_index))) continue;

        quad_tree::cast_aabb(bodies, broadphase.trees[tree_index], bounds, displacement, query_filter, visitor);

        if (visitor.should_exit) break;
    }
}

AABox bounds(const Broadphase &broadphase) {
    AABox all = aabox::empty();
    for (uint32_t i = 0; i < broadphase.trees.length; i++) all = aabox::union_(all, quad_tree::bounds(broadphase.trees[i]));
    return all;
}

}  // namespace broadphase

TUMBLE_NAMESPACE_END
