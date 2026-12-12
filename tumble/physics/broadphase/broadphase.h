#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/broadphase/body_visitor.h"
#include "tumble/physics/broadphase/quad_tree.h"
#include "tumble/physics/collision/cast_ray_vs_shape.h"
#include "tumble/physics/filter.h"
#include "tumble/physics/layers.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct RigidBody;

struct Broadphase {
    /** one per broadphase layer for the bodies that move, then one per broadphase layer for the static bodies */
    collections::Array<QuadTree> trees;
    uint32_t layer_count;
    /** the round-robin cursor of optimize */
    uint32_t next_tree_to_optimize;
};

namespace broadphase {

/** a tree per broadphase layer for static bodies and one for the others */
void init(Broadphase &out, const Layers &layers);

void add_body(Broadphase &broadphase, const Bodies &bodies, RigidBody *body, const Layers &layers);
void remove_body(Broadphase &broadphase, RigidBody *body);

QuadTree *take_tree_to_optimize(Broadphase &broadphase);

/** rebuilds the first dirty tree from the cursor on, at most one a step; a clean tree costs one check */
void optimize(Broadphase &broadphase, const Bodies &bodies);

/** updates a body's aabb in the broadphase; returns true iff the body escaped its fat leaf aabb */
bool update_body(Broadphase &broadphase, const RigidBody *body, const BodySim &sim);
/** whether the body has left its fat leaf aabb; reads the tree only, so workers may ask for their own bodies at once */
bool escapes(const Broadphase &broadphase, const RigidBody *body, const BodySim &sim);
/** the fat leaf aabb of a body that escapes replaced, the tree's ancestors left for refit */
void move_escaped(Broadphase &broadphase, const RigidBody *body, const BodySim &sim);
/** the body's leaf marked moved without changing its fat box: the next pair finding looks for its overlaps again */
void mark_body_moved(Broadphase &broadphase, const RigidBody *body);
/** fits every tree's ancestors to the escapes since the last discovery */
void refit(Broadphase &broadphase);

/** removes and re-adds a body in the broadphase when its layer changes */
void reinsert_body(Broadphase &broadphase, const Bodies &bodies, RigidBody *body, const Layers &layers);

/** the body's fat box: the box its leaf holds, which the persistent pairs key on */
AABox read_fat_bounds(const Broadphase &broadphase, const RigidBody &body);
void set_cast_bounds(Broadphase &broadphase, const RigidBody &body, AABox bounds);

/** finds bodies with aabbs that intersect the given ray */
void cast_ray(const Broadphase &broadphase, const Bodies &bodies, const Rayf &ray, const Filter &query_filter,
              BodyVisitor &visitor);

/** finds bodies with aabbs that intersect the given aabb */
void intersect_aabb(const Broadphase &broadphase, const Bodies &bodies, const AABox &aabb, const Filter &query_filter,
                    BodyVisitor &visitor);

/** finds bodies with aabbs that contain the given point */
void intersect_point(const Broadphase &broadphase, const Bodies &bodies, Vec3f point, const Filter &query_filter,
                     BodyVisitor &visitor);

/** finds bodies with aabbs within radius of the centre */
void intersect_sphere(const Broadphase &broadphase, const Bodies &bodies, Vec3f center, float radius, const Filter &query_filter,
                      BodyVisitor &visitor);

/** finds bodies with aabbs that overlap the oriented box */
void intersect_oriented_box(const Broadphase &broadphase, const Bodies &bodies, const OrientedBox &box, const Filter &query_filter,
                            BodyVisitor &visitor);

/** finds bodies with aabbs that intersect the given swept aabb */
void cast_aabb(const Broadphase &broadphase, const Bodies &bodies, const AABox &bounds, Vec3f displacement,
               const Filter &query_filter, BodyVisitor &visitor);

/** the broadphase layer a tree holds */
inline uint32_t tree_layer(const Broadphase &broadphase, uint32_t tree_index) { return tree_index % broadphase.layer_count; }
inline uint32_t static_tree_index(const Broadphase &broadphase, uint32_t layer) { return broadphase.layer_count + layer; }

/** the bounds of all the trees in the broadphase */
AABox bounds(const Broadphase &broadphase);

}  // namespace broadphase

TUMBLE_NAMESPACE_END
