#include "tumble/physics/broadphase/broadphase.h"

#include "tumble/math/aabox.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace broadphase {

void init(Broadphase &out, const Layers &layers) {
    out = {};
    out.trees.reserve(layers.broadphase_layers);
    for (uint32_t i = 0; i < layers.broadphase_layers; i++) out.trees.push(quad_tree::create());
}

void add_body(Broadphase &broadphase, const Bodies &bodies, RigidBody *body, const Layers &layers) {
    const uint32_t object_layer = body->object_layer;

    if (object_layer >= layers.object_layers) {
        TUMBLE_ASSERT(false);
        return;
    }
    const uint32_t broadphase_layer = layers.object_layer_to_broadphase_layer[object_layer];

    // sets the body's broadphase_node
    QuadTree &tree = broadphase.trees[broadphase_layer];
    quad_tree::add(tree, body);
    body->broadphase_layer = (int32_t)broadphase_layer;
    if (tree.num_bodies > 2 * tree.num_bodies_at_rebuild) quad_tree::rebuild(tree, bodies);
}

void remove_body(Broadphase &broadphase, RigidBody *body) {
    if (body->broadphase_layer == -1) return;

    if (body->broadphase_node != -1) quad_tree::remove(broadphase.trees[body->broadphase_layer], body);

    body->broadphase_layer = -1;
    body->broadphase_node = -1;
}

void optimize(Broadphase &broadphase, const Bodies &bodies) {
    const uint32_t n = broadphase.trees.length;
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t idx = (broadphase.next_tree_to_optimize + i) % n;
        QuadTree &layer_tree = broadphase.trees[idx];
        if (layer_tree.dirty) {
            quad_tree::rebuild(layer_tree, bodies);
            broadphase.next_tree_to_optimize = (idx + 1) % n;
            return;
        }
    }
}

bool update_body(Broadphase &broadphase, const RigidBody *body) {
    if (body->broadphase_node == -1 || body->broadphase_layer == -1) return false;
    // an escape is a move event: the caller marks the body moved (pairs::mark_moved) so it
    // rediscovers its overlaps in the next find_colliding_pairs.
    return quad_tree::update(broadphase.trees[body->broadphase_layer], body);
}

bool escape_body(Broadphase &broadphase, const RigidBody *body) {
    if (body->broadphase_node == -1 || body->broadphase_layer == -1) return false;
    return quad_tree::escape(broadphase.trees[body->broadphase_layer], body);
}

void mark_body_moved(Broadphase &broadphase, const RigidBody *body) {
    if (body->broadphase_node == -1 || body->broadphase_layer == -1) return;
    quad_tree::mark_moved(broadphase.trees[body->broadphase_layer], body);
}

void refit(Broadphase &broadphase) {
    for (uint32_t i = 0; i < broadphase.trees.length; i++) quad_tree::refit(broadphase.trees[i]);
}

void reinsert_body(Broadphase &broadphase, const Bodies &bodies, RigidBody *body, const Layers &layers) {
    remove_body(broadphase, body);
    add_body(broadphase, bodies, body, layers);
}

AABox read_fat_bounds(const Broadphase &broadphase, const RigidBody &body) {
    return quad_tree::read_body_bounds(broadphase.trees[(uint32_t)body.broadphase_layer], body);
}

void intersect_fat_leaves(Broadphase &broadphase, const Bodies &bodies, uint32_t broadphase_layer, const AABox &aabb, BodyVisitor &visitor) {
    quad_tree::intersect_aabb_fat_leaves(bodies, broadphase.trees[broadphase_layer], aabb, visitor);
}

void cast_ray(Broadphase &broadphase, const Bodies &bodies, const Rayf &ray, const Filter &query_filter,
              BodyVisitor &visitor) {
    for (uint32_t broadphase_layer = 0; broadphase_layer < broadphase.trees.length; broadphase_layer++) {
        if (!filter::filter_broadphase_layer(query_filter, broadphase_layer)) continue;

        quad_tree::cast_ray(bodies, broadphase.trees[broadphase_layer], ray, query_filter, visitor);

        if (visitor.should_exit) break;
    }
}

void intersect_aabb(Broadphase &broadphase, const Bodies &bodies, const AABox &aabb, const Filter &query_filter,
                    BodyVisitor &visitor) {
    for (uint32_t broadphase_layer = 0; broadphase_layer < broadphase.trees.length; broadphase_layer++) {
        if (!filter::filter_broadphase_layer(query_filter, broadphase_layer)) continue;

        quad_tree::intersect_aabb(bodies, broadphase.trees[broadphase_layer], aabb, query_filter, visitor);

        if (visitor.should_exit) break;
    }
}

void intersect_sphere(Broadphase &broadphase, const Bodies &bodies, Vec3f center, float radius, const Filter &query_filter,
                      BodyVisitor &visitor) {
    for (uint32_t broadphase_layer = 0; broadphase_layer < broadphase.trees.length; broadphase_layer++) {
        if (!filter::filter_broadphase_layer(query_filter, broadphase_layer)) continue;

        quad_tree::intersect_sphere(bodies, broadphase.trees[broadphase_layer], center, radius, query_filter, visitor);

        if (visitor.should_exit) break;
    }
}

void intersect_oriented_box(Broadphase &broadphase, const Bodies &bodies, const OrientedBox &box, const Filter &query_filter,
                            BodyVisitor &visitor) {
    for (uint32_t broadphase_layer = 0; broadphase_layer < broadphase.trees.length; broadphase_layer++) {
        if (!filter::filter_broadphase_layer(query_filter, broadphase_layer)) continue;

        quad_tree::intersect_oriented_box(bodies, broadphase.trees[broadphase_layer], box, query_filter, visitor);

        if (visitor.should_exit) break;
    }
}

void intersect_point(Broadphase &broadphase, const Bodies &bodies, Vec3f point, const Filter &query_filter,
                     BodyVisitor &visitor) {
    for (uint32_t broadphase_layer = 0; broadphase_layer < broadphase.trees.length; broadphase_layer++) {
        if (!filter::filter_broadphase_layer(query_filter, broadphase_layer)) continue;

        quad_tree::intersect_point(bodies, broadphase.trees[broadphase_layer], point, query_filter, visitor);

        if (visitor.should_exit) break;
    }
}

void cast_aabb(Broadphase &broadphase, const Bodies &bodies, const AABox &bounds, Vec3f displacement,
               const Filter &query_filter, BodyVisitor &visitor) {
    for (uint32_t broadphase_layer = 0; broadphase_layer < broadphase.trees.length; broadphase_layer++) {
        if (!filter::filter_broadphase_layer(query_filter, broadphase_layer)) continue;

        quad_tree::cast_aabb(bodies, broadphase.trees[broadphase_layer], bounds, displacement, query_filter, visitor);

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
