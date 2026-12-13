#include "tumble/physics/shapes/container.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/broadphase/quad_tree.h"
#include "tumble/physics/collision/active_edges.h"
#include "tumble/physics/collision/cast_utils.h"
#include "tumble/physics/shapes/child_walk.h"
#include "tumble/physics/shapes/utils/triangle_mesh_data.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/collision/gjk.h"
#include "tumble/physics/shapes/cast_overlap.h"
#include "tumble/physics/collision/pair_manifold.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/util/assert.h"
#include "tumble/util/bits.h"

TUMBLE_NAMESPACE_BEGIN

namespace container {

AABox divide_box_by_scale(const AABox &box, Vec3f scale) {
    if (vec3f::x(scale) == 1.0f && vec3f::y(scale) == 1.0f && vec3f::z(scale) == 1.0f) return box;

    const V128 lo = v4f::div(box.min.v, scale.v);
    const V128 hi = v4f::div(box.max.v, scale.v);
    const V128 lo_first = v4f::lt(lo, hi);
    return {{v4f::select(lo, hi, lo_first)}, {v4f::select(hi, lo, lo_first)}};
}

void make_frame(LeafFrame &frame, const CollideShapeSettings &settings, const Shape *shape, const Transform &shape_transform,
                const Transform &container_transform) {
    const Vec3f shape_scale = shape_transform.scale;
    const Vec3f container_scale = container_transform.scale;

    const Quatf inverse_quat_shape = quatf::conjugate(shape_transform.quaternion);
    const Quatf container_to_shape_quat = quatf::multiply(inverse_quat_shape, container_transform.quaternion);
    const Vec3f container_to_shape_pos =
        vec3f::transform_quat(vec3f::subtract(container_transform.position, shape_transform.position), inverse_quat_shape);

    const Vec3f max_separation_extents = vec3f::splat(settings.max_separation_distance);

    frame.shape_bounds = aabox::expand_by_extents(aabox::scale(shape->aabb, shape_scale), max_separation_extents);

    frame.container_bounds = child_bounds(shape, shape_transform, container_transform, settings.max_separation_distance);

    frame.shape_to_world = mat4f::from_rotation_translation(shape_transform.quaternion, shape_transform.position);
    frame.container_to_shape = mat4f::from_rotation_translation_scale(container_to_shape_quat, container_to_shape_pos, container_scale);
    frame.scale_sign = vec3f::is_scale_inside_out(container_scale) ? -1.0f : 1.0f;
    frame.shape_scale = shape_scale;
}

bool orient_triangle(OrientedTriangle &out, const LeafFrame &frame, const ConvexGeometry &geometry, Vec3f center, const CollideShapeSettings &settings,
                     Vec3f a, Vec3f b, Vec3f c, uint32_t active_edges) {
    if (!corners_in_reach(frame, a, b, c)) return false;
    return orient_reached_triangle(out, frame, geometry, center, settings, a, b, c, active_edges);
}

bool orient_reached_triangle(OrientedTriangle &out, const LeafFrame &frame, const ConvexGeometry &geometry, Vec3f center,
                             const CollideShapeSettings &settings, Vec3f a, Vec3f b, Vec3f c, uint32_t active_edges) {

    // the front is the side the shape is on, a back face's taken as the front when back faces collide
    const Vec3f normal = vec3f::scale(vec3f::cross(vec3f::subtract(b, a), vec3f::subtract(c, a)), frame.scale_sign);
    bool back_facing = vec3f::dot(normal, vec3f::subtract(a, center)) > 0.0f;
    if (back_facing && !settings.collide_with_backfaces) {
        Float3 corners[3], front_normal;
        vec3f::store(corners[0], a);
        vec3f::store(corners[1], b);
        vec3f::store(corners[2], c);
        vec3f::store(front_normal, vec3f::normalize(normal));
        if (geometry.kind != ConvexGeometry::Kind::POLYTOPE || !convex_manifold::polytope_reaches_front_from_beside(*geometry.polytope, corners, front_normal)) {
            return false;
        }
        back_facing = false;
    }
    const bool reversed = (frame.scale_sign < 0.0f) != back_facing;

    out.active_edges = settings.collide_only_with_active_edges ? active_edges : 0b111;
    vec3f::store(out.corners[0], a);
    if (reversed) {
        vec3f::store(out.corners[1], c);
        vec3f::store(out.corners[2], b);
        out.active_edges = (out.active_edges & 0b010) | ((out.active_edges & 0b001) << 2) | ((out.active_edges & 0b100) >> 2);
    } else {
        vec3f::store(out.corners[1], b);
        vec3f::store(out.corners[2], c);
    }
    return true;
}

void leaf_transform(Transform &out, const Transform &container_transform, const Float3 &position, const Float4 &quaternion) {
    const Vec3f translation = vec3f::transform_quat(vec3f::multiply(vec3f::load(position), container_transform.scale), container_transform.quaternion);
    out.position = vec3f::add(container_transform.position, translation);
    out.quaternion = quatf::multiply(container_transform.quaternion, quatf::load(quaternion));
    out.scale = shapes::transform_scale(quatf::load(quaternion), container_transform.scale);
}

namespace {

/** a quad's triangles, as (0, 1, 2) and (0, 2, 3): which corners, and which of the quad's edges are theirs */
constexpr uint32_t QUAD_CORNERS[2][3] = {{0, 1, 2}, {0, 2, 3}};

uint32_t quad_active_edges(uint32_t active_edges, uint32_t half) { return half == 0 ? active_edges & 0b011 : (active_edges >> 1) & 0b110; }

struct LeafCollector {
    LeafStates &found;
    const LeafStates &old;
    uint32_t next;

    static bool collect(void *context, uint32_t index) {
        auto &self = *static_cast<LeafCollector *>(context);
        const auto &old = self.old;
        auto &found = self.found;
        uint32_t &next = self.next;
        TUMBLE_ASSERT(found.leaves.length == 0 || found.leaves[found.leaves.length - 1].index < index);
        while (next < old.leaves.length && old.leaves[next].index < index) next++;
        const bool match = next < old.leaves.length && old.leaves[next].index == index;
        found.leaves.push({index, match ? old.leaves[next].sat : convex_manifold::create_sat_cache()});
        if (old.second_axes.length) found.second_axes.push(match ? old.second_axes[next] : convex_manifold::create_sat_cache());
        if (old.simplices.length) found.simplices.push(match ? old.simplices[next] : gjk::create_cache());
        if (match) next++;
        return true;
    }
};

void refresh_leaf_cache(LeafCache &cache, LeafStates &found, const ShapeDef &def, const Shape *container, const Shape *other,
                        const LeafFrame &frame, const Transform &transform, float speculation) {
    const AABox bounds = aabox::expand_by_margin(aabox::transform_mat4(aabox::scale(other->aabb, frame.shape_scale), frame.shape_to_world), speculation);
    if (cache.container != container || cache.other != other) {
        cache.invalidate();
        cache.container = container;
        cache.other = other;
    } else if (aabox::contains(cache.query_bounds, bounds) && aabox::contains(cache.local_bounds, frame.container_bounds)) {
        return;
    }

    const Mat4f world = mat4f::from_rotation_translation(transform.quaternion, transform.position);
    cache.query_bounds = aabox::expand_by_margin(bounds, quad_tree::MAX_AABB_MARGIN + speculation);
    const AABox local = aabox::transform_mat4(cache.query_bounds, mat4f::invert_rotation_translation(world));
    cache.local_bounds = aabox::union_(frame.container_bounds, divide_box_by_scale(local, transform.scale));
    found.clear();
    LeafCollector collector{found, cache.states, 0};
    def.for_each_leaf_index(container, cache.local_bounds, LeafCollector::collect, &collector);
    cache.states = found;
}

/** what the leaves of a container share in one pair's walk */
struct PairWalk {
    PairContext *context;
    const CollideShapeSettings *settings;
    const LeafFrame *frame;
    const Shape *other;
    const SubShapeIdBuilder *container_id;
    const SubShapeIdBuilder *other_id;
    const Transform *container_transform;
    const Transform *other_transform;
    bool container_is_a;
    Vec3f other_center;
    ConvexGeometry geometry;
    bool geometry_ready;
    bool geometry_ok;
};

/** the other shape's geometry, made the first time a triangle needs it and again after a leaf's own pair may have used the room */
bool ensure_geometry(PairWalk &walk) {
    if (!walk.geometry_ready) {
        walk.geometry_ok = convex::get_convex_geometry(walk.geometry, walk.other, walk.frame->shape_scale, walk.context->polytopes[0]);
        walk.geometry_ready = true;
    }
    return walk.geometry_ok;
}

/** the triangle of leaf `leaf_index`, its corners already in the shape's frame by `corners_in_reach` */
void collide_reached_triangle(PairWalk &walk, uint32_t index, uint32_t count, Vec3f a, Vec3f b, Vec3f c, uint32_t active_edges, uint32_t primitive, SatCache *sat) {
    if (!ensure_geometry(walk)) return;
    PairContext &context = *walk.context;
    PairScratch &scratch = *context.scratch;
    const LeafFrame &frame = *walk.frame;

    OrientedTriangle oriented;
    if (!orient_reached_triangle(oriented, frame, walk.geometry, walk.other_center, *walk.settings, a, b, c, active_edges)) return;

    LocalManifold manifold;
    convex::collide_geometry_and_triangle(manifold, walk.geometry, oriented.corners, oriented.active_edges, walk.settings->max_separation_distance, sat);
    if (manifold.count == 0) return;

    PairFace info;
    const Vec3f shift = vec3f::subtract(mat4f::get_translation(frame.shape_to_world), context.base);
    info.first_vertex = scratch.face_vertices.length;
    info.vertex_count = 3;
    for (uint32_t k = 0; k < 3; k++) {
        Float3 vertex;
        vec3f::store(vertex, vec3f::add(mat4f::multiply3x3_vec(frame.shape_to_world, vec3f::load(oriented.corners[k])), shift));
        scratch.face_vertices.push(vertex);
    }
    info.convex_sub_shape_id = walk.other_id->value;
    info.separation = manifold.points[0].separation;
    uint32_t deepest = 0;
    for (uint32_t i = 1; i < manifold.count; i++) {
        info.separation = scalar::min(info.separation, manifold.points[i].separation);
        if (manifold.points[i].separation < manifold.points[deepest].separation) deepest = i;
    }
    const Vec3f triangle_normal = vec3f::normalize(vec3f::cross(vec3f::subtract(vec3f::load(oriented.corners[1]), vec3f::load(oriented.corners[0])),
                                                                vec3f::subtract(vec3f::load(oriented.corners[2]), vec3f::load(oriented.corners[0]))));
    info.normal_cos = vec3f::dot(vec3f::load(manifold.normal), triangle_normal);

    SubShapeIdBuilder leaf_id;
    sub_shape::push_index(leaf_id, *walk.container_id, index, count);
    const SubShapeId triangle_id = leaf_id.value;
    PairPart part = pair::add_surface_part(context, manifold, frame.shape_to_world, !walk.container_is_a, primitive);
    part.mesh = true;
    part.sub_shape_id_a = walk.container_is_a ? triangle_id : walk.other_id->value;
    part.sub_shape_id_b = walk.container_is_a ? walk.other_id->value : triangle_id;
    const Vec3f from_container = mat4f::multiply3x3_vec(frame.shape_to_world, triangle_normal);
    vec3f::store(part.reference_normal, walk.container_is_a ? from_container : vec3f::negate(from_container));
    info.contact = walk.container_is_a ? scratch.points[part.first_point + deepest].on_a : scratch.points[part.first_point + deepest].on_b;
    scratch.parts.push(part);
    scratch.faces.push(info);
}

struct CornerLanes {
    V128 x, y, z;

    Vec3f lane(uint32_t i) const {
        float xs[4], ys[4], zs[4];
        v4f::store4(xs, x);
        v4f::store4(ys, y);
        v4f::store4(zs, z);
        return vec3f::make(xs[i], ys[i], zs[i]);
    }
};

CornerLanes load_padded_corners(const Float3 &a, const Float3 &b, const Float3 &c, const Float3 &d) {
    CornerLanes corners;
    v4f::transpose3x4(v4f::load4(&a.x), v4f::load4(&b.x), v4f::load4(&c.x), v4f::load4(&d.x), corners.x, corners.y, corners.z);
    return corners;
}

template <int axis>
V128 transform_axis(const Mat4f &m, CornerLanes p) {
    V128 r = v4f::mul(v4f::splat(v4f::lane<axis>(m.c[0])), p.x);
    r = v4f::mul_add(v4f::splat(v4f::lane<axis>(m.c[1])), p.y, r);
    r = v4f::mul_add(v4f::splat(v4f::lane<axis>(m.c[2])), p.z, r);
    return v4f::add(r, v4f::splat(v4f::lane<axis>(m.c[3])));
}

template <int axis>
V128 corners_in_reach_on_axis(V128 &a, V128 &b, V128 &c, const LeafFrame &frame, CornerLanes u, CornerLanes v, CornerLanes w) {
    a = transform_axis<axis>(frame.container_to_shape, u);
    b = transform_axis<axis>(frame.container_to_shape, v);
    c = transform_axis<axis>(frame.container_to_shape, w);
    const AABox &bounds = frame.shape_bounds;
    const V128 lo = v4f::min(a, v4f::min(b, c));
    const V128 hi = v4f::max(a, v4f::max(b, c));
    return v4f::bit_and(v4f::le(lo, v4f::splat(v4f::lane<axis>(bounds.max.v))), v4f::ge(hi, v4f::splat(v4f::lane<axis>(bounds.min.v))));
}

void replay_mesh(PairWalk &walk, LeafStates &states, const TriangleMeshShape::Data &data) {
    const LeafFrame &frame = *walk.frame;
    const Float3 *p = data.positions;
    const uint32_t count = states.leaves.length;
    for (uint32_t base = 0; base < count; base += 4) {
        const uint32_t lanes = count - base < 4 ? count - base : 4;
        CachedLeaf *batch = states.leaves.data + base;
        const auto triangle = [&](uint32_t lane) -> const TriangleMeshShape::Triangle & {
            const uint32_t index = batch[lane < lanes ? lane : 0].index;
            TUMBLE_ASSERT(index < data.triangle_count);
            return data.triangles[index];
        };
        const auto &t0 = triangle(0), &t1 = triangle(1), &t2 = triangle(2), &t3 = triangle(3);
        const CornerLanes u = load_padded_corners(p[t0.index_a], p[t1.index_a], p[t2.index_a], p[t3.index_a]);
        const CornerLanes v = load_padded_corners(p[t0.index_b], p[t1.index_b], p[t2.index_b], p[t3.index_b]);
        const CornerLanes w = load_padded_corners(p[t0.index_c], p[t1.index_c], p[t2.index_c], p[t3.index_c]);
        CornerLanes a, b, c;
        const V128 x = corners_in_reach_on_axis<0>(a.x, b.x, c.x, frame, u, v, w);
        if (!v4f::any_true(x)) continue;
        const V128 xy = v4f::bit_and(x, corners_in_reach_on_axis<1>(a.y, b.y, c.y, frame, u, v, w));
        if (!v4f::any_true(xy)) continue;
        const V128 z = corners_in_reach_on_axis<2>(a.z, b.z, c.z, frame, u, v, w);
        uint32_t mask = v4f::bitmask(v4f::bit_and(xy, z)) & ((1u << lanes) - 1);
        while (mask) {
            const uint32_t lane = bits::count_trailing_zeros(mask);
            mask &= mask - 1;
            CachedLeaf &leaf = batch[lane];
            const uint32_t edges = data.triangles[leaf.index].active_edges;
            collide_reached_triangle(walk, leaf.index, data.triangle_count, a.lane(lane), b.lane(lane), c.lane(lane), edges, leaf.index, &leaf.sat);
        }
    }
}

void collide_child(PairWalk &walk, const ShapeLeaf &leaf, LeafStates *states, uint32_t slot) {
    PairContext &context = *walk.context;
    const ChildWalk children{walk.other, *walk.other_id, *walk.other_transform, *walk.container_id, *walk.container_transform, walk.container_is_a};
    ConvexPairCache pair_cache = convex_manifold::create_pair_cache();
    if (states) {
        pair_cache.sat = states->leaves[slot].sat;
        if (states->simplices.length) pair_cache.gjk = states->simplices[slot];
    }
    ConvexPairCache *outer = context.convex_cache;
    const PairSurface outer_surface = context.surface;
    context.convex_cache = &pair_cache;
    context.surface = walk.container_is_a ? PairSurface::A : PairSurface::B;
    children.collide(context, *walk.settings, leaf.shape, leaf.index, leaf.count, leaf.position, leaf.quaternion);
    context.convex_cache = outer;
    context.surface = outer_surface;
    if (states) {
        states->leaves[slot].sat = pair_cache.sat;
        if (pair_cache.gjk.size || states->simplices.length) {
            if (!states->simplices.length) states->simplices.resize(states->leaves.length);
            states->simplices[slot] = pair_cache.gjk;
        }
    }
    walk.geometry_ready = false;
}

[[gnu::always_inline]] inline void collide_leaf(PairWalk &walk, const ShapeLeaf &leaf, LeafStates *states, uint32_t slot) {
    if (leaf.kind == ShapeLeaf::Kind::SHAPE) {
        collide_child(walk, leaf, states, slot);
        return;
    }
    const bool quad = leaf.kind == ShapeLeaf::Kind::QUAD;
    for (uint32_t half = 0; half < (quad ? 2u : 1u); half++) {
        const uint32_t *corners = QUAD_CORNERS[half];
        Vec3f a = vec3f::load(leaf.corners[corners[0]]), b = vec3f::load(leaf.corners[corners[1]]), c = vec3f::load(leaf.corners[corners[2]]);
        if (!corners_in_reach(*walk.frame, a, b, c)) continue;
        SatCache *sat = nullptr;
        if (states) {
            if (half && !states->second_axes.length) states->second_axes.resize(states->leaves.length);
            sat = half ? &states->second_axes[slot] : &states->leaves[slot].sat;
        }
        const uint32_t edges = quad ? quad_active_edges(leaf.active_edges, half) : leaf.active_edges;
        collide_reached_triangle(walk, leaf.index, leaf.count, a, b, c, edges, quad ? leaf.index * 2 + half : leaf.index, sat);
    }
}

}  // namespace

template <bool container_is_a>
void collide_pair_container(PairContext &context, const CollideShapeSettings &settings, const Shape *shape_a,
                            const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, const Shape *shape_b,
                            const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const Shape *container = container_is_a ? shape_a : shape_b;
    const Shape *other = container_is_a ? shape_b : shape_a;
    const ShapeDef &def = shapes::def_of(container);
    if (def.for_each_leaf_index == nullptr) return;

    LeafCache *cache = context.leaf_cache;
    context.leaf_cache = nullptr;

    const Transform &container_transform = container_is_a ? transform_a : transform_b;
    const Transform &other_transform = container_is_a ? transform_b : transform_a;
    LeafFrame frame;
    make_frame(frame, settings, other, other_transform, container_transform);

    PairWalk walk = {&context,
                     &settings,
                     &frame,
                     other,
                     container_is_a ? &sub_shape_id_a : &sub_shape_id_b,
                     container_is_a ? &sub_shape_id_b : &sub_shape_id_a,
                     &container_transform,
                     &other_transform,
                     container_is_a,
                     vec3f::multiply(other->center_of_mass, frame.shape_scale),
                     {},
                     false,
                     false};

    PairScratch &scratch = *context.scratch;
    const uint32_t first_part = scratch.parts.length;
    if (cache && !def.skips_pair_cache) {
        refresh_leaf_cache(*cache, scratch.leaf_walk, def, container, other, frame, container_transform, settings.max_separation_distance);
        auto &states = cache->states;
        const auto replay = [&](GetLeafFn get_leaf) {
            for (uint32_t i = 0; i < states.leaves.length; i++) {
                ShapeLeaf leaf;
                get_leaf(leaf, container, states.leaves[i].index);
                TUMBLE_ASSERT(leaf.index == states.leaves[i].index && leaf.index < leaf.count);
                collide_leaf(walk, leaf, &states, i);
            }
        };
        switch (container->type) {
            case ShapeType::TRIANGLE_MESH: replay_mesh(walk, states, *shapes::as<TriangleMeshShape>(container).data); break;
            case ShapeType::COMPOUND:
            case ShapeType::STATIC_COMPOUND: replay(compound::get_leaf); break;
            default: replay(def.get_leaf); break;
        }
    } else {
        if (cache) cache->invalidate();
        shapes::for_each_leaf(container, frame.container_bounds, [&](const ShapeLeaf &leaf) {
            collide_leaf(walk, leaf, nullptr, 0);
            return true;
        });
    }
    if (scratch.parts.length > first_part) scratch.group_ends.push(scratch.parts.length);
    context.leaf_cache = cache;
}

template void collide_pair_container<false>(PairContext &, const CollideShapeSettings &, const Shape *, const SubShapeIdBuilder &, const Transform &,
                                            const Shape *, const SubShapeIdBuilder &, const Transform &);
template void collide_pair_container<true>(PairContext &, const CollideShapeSettings &, const Shape *, const SubShapeIdBuilder &, const Transform &,
                                           const Shape *, const SubShapeIdBuilder &, const Transform &);

/* queries */

namespace {

template <typename Visit>
void visit_surface(const ShapeLeaf &leaf, const SubShapeIdBuilder &parent, Visit visit) {
    SubShapeIdBuilder id;
    sub_shape::push_index(id, parent, leaf.index, leaf.count);
    const bool quad = leaf.kind == ShapeLeaf::Kind::QUAD;
    for (uint32_t half = 0; half < (quad ? 2u : 1u); half++) {
        const uint32_t *corners = QUAD_CORNERS[half];
        visit(vec3f::load(leaf.corners[corners[0]]), vec3f::load(leaf.corners[corners[1]]), vec3f::load(leaf.corners[corners[2]]),
              quad ? quad_active_edges(leaf.active_edges, half) : leaf.active_edges, half, id.value);
    }
}

struct HitWalk {
    CollideShapeCollector *collector;
    const CollideShapeSettings *settings;
    const LeafFrame *frame;
    const Shape *shape;
    const SubShapeIdBuilder *shape_id;
    const Transform *shape_transform;
    const SubShapeIdBuilder *container_id;
    const Transform *container_transform;
    Vec3f center;
    ConvexGeometry geometry;
    bool geometry_ok;
};

void hit_triangle(HitWalk &walk, Vec3f a, Vec3f b, Vec3f c, uint32_t active_edges, uint32_t primitive, SubShapeId triangle_id) {
    OrientedTriangle oriented;
    if (!orient_triangle(oriented, *walk.frame, walk.geometry, walk.center, *walk.settings, a, b, c, active_edges)) return;
    LocalManifold manifold;
    convex::collide_geometry_and_triangle(manifold, walk.geometry, oriented.corners, oriented.active_edges, walk.settings->max_separation_distance, nullptr);
    if (manifold.count == 0) return;
    convex::add_triangle_hit(*walk.collector, *walk.settings, manifold, walk.shape, walk.shape_id->value, oriented.corners, triangle_id,
                             walk.frame->shape_to_world, walk.frame->shape_scale, primitive);
}

bool visit_hit_leaf(HitWalk &walk, const ShapeLeaf &leaf) {
    if (collide_shape::should_early_out(*walk.collector)) return false;
    if (leaf.kind == ShapeLeaf::Kind::SHAPE) {
        const ChildWalk children{walk.shape, *walk.shape_id, *walk.shape_transform, *walk.container_id, *walk.container_transform, false};
        children.collide(*walk.collector, *walk.settings, leaf.shape, leaf.index, leaf.count, leaf.position, leaf.quaternion);
        return !collide_shape::should_early_out(*walk.collector);
    }
    if (walk.geometry_ok) {
        visit_surface(leaf, *walk.container_id, [&](Vec3f a, Vec3f b, Vec3f c, uint32_t edges, uint32_t half, SubShapeId id) {
            hit_triangle(walk, a, b, c, edges, half, id);
        });
    }
    return !collide_shape::should_early_out(*walk.collector);
}

}  // namespace

void collide_convex_vs_container(CollideShapeCollector &collector, const CollideShapeSettings &settings, const Shape *shape_a,
                                 const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, const Shape *shape_b,
                                 const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const ShapeDef &def = shapes::def_of(shape_b);
    if (def.for_each_leaf_index == nullptr) return;

    LeafFrame frame;
    make_frame(frame, settings, shape_a, transform_a, transform_b);
    static thread_local PolytopeScratch scratch;
    HitWalk walk = {&collector, &settings, &frame, shape_a, &sub_shape_id_a, &transform_a, &sub_shape_id_b, &transform_b,
                    vec3f::multiply(shape_a->center_of_mass, frame.shape_scale), {}, false};
    walk.geometry_ok = convex::get_convex_geometry(walk.geometry, shape_a, frame.shape_scale, scratch);
    shapes::for_each_leaf(shape_b, frame.container_bounds, [&](const ShapeLeaf &leaf) { return visit_hit_leaf(walk, leaf); });
}

/* casts */

namespace {

void resolve_starting_overlap(GjkCastShapeResult &result, const CastFrame &frame, Vec3f a, Vec3f b, Vec3f c, float radius) {
    const CastShapeSettings &settings = *frame.settings;
    convex::resolve_overlap(result, settings, frame.displacement, radius, &frame.shape_in_container, [&](LocalManifold &manifold) {
        static thread_local PolytopeScratch scratch;
        ConvexGeometry geometry;
        if (!convex::get_convex_geometry(geometry, frame.shape, frame.scale, scratch)) return false;
        Vec3f vertices[3] = {vec3f::transform_mat4(a, frame.container_in_shape), vec3f::transform_mat4(b, frame.container_in_shape),
                             vec3f::transform_mat4(c, frame.container_in_shape)};
        const Vec3f normal = vec3f::cross(vec3f::subtract(vertices[1], vertices[0]), vec3f::subtract(vertices[2], vertices[0]));
        Float3 triangle[3];
        const bool behind = vec3f::dot(normal, vertices[0]) > 0.0f;
        vec3f::store(triangle[0], vertices[0]);
        vec3f::store(triangle[1], vertices[behind ? 2 : 1]);
        vec3f::store(triangle[2], vertices[behind ? 1 : 2]);
        convex::collide_geometry_and_triangle(manifold, geometry, triangle, 0b111, settings.extra_radius, nullptr);
        return true;
    });
}

constexpr float SWEEP_CULL_SLACK = 1e-3f;

bool triangle_sweep_reaches_shape(const CastFrame &frame, float max_fraction, Vec3f a, Vec3f b, Vec3f c) {
    const Vec3f trail = vec3f::scale(frame.displacement_in_shape, -scalar::max(0.0f, max_fraction));
    const Vec3f a_local = vec3f::transform_mat4(a, frame.container_in_shape);
    const Vec3f b_local = vec3f::transform_mat4(b, frame.container_in_shape);
    const Vec3f c_local = vec3f::transform_mat4(c, frame.container_in_shape);
    const Vec3f start_min = vec3f::min(a_local, vec3f::min(b_local, c_local));
    const Vec3f start_max = vec3f::max(a_local, vec3f::max(b_local, c_local));
    const Vec3f swept_min = vec3f::min(start_min, vec3f::add(start_min, trail));
    const Vec3f swept_max = vec3f::max(start_max, vec3f::add(start_max, trail));
    const Vec3f beyond_max = vec3f::subtract(swept_min, frame.shape_bounds.max);
    const Vec3f beyond_min = vec3f::subtract(frame.shape_bounds.min, swept_max);
    const Vec3f worst = vec3f::max(beyond_max, beyond_min);
    return scalar::max(vec3f::x(worst), scalar::max(vec3f::y(worst), vec3f::z(worst))) <= 0.0f;
}

}  // namespace

void make_cast_frame(CastFrame &frame, const CastShapeSettings &settings, const Shape *shape, const SubShapeIdBuilder &sub_shape_id,
                     const Transform &shape_transform, Vec3f displacement, const Transform &container_transform) {
    frame.settings = &settings;
    frame.shape = shape;
    frame.sub_shape_id = sub_shape_id.value;
    frame.scale = shape_transform.scale;
    frame.container_scale = container_transform.scale;

    // the shape in the container's space: rotation and translation only, the shape's scale goes to its support
    const Mat4f shape_in_world = mat4f::from_rotation_translation(shape_transform.quaternion, shape_transform.position);
    frame.container_in_world = mat4f::from_rotation_translation(container_transform.quaternion, container_transform.position);
    Mat4f world_in_container = mat4f::identity();
    mat4f::invert(world_in_container, frame.container_in_world);
    frame.shape_in_container = mat4f::multiply(world_in_container, shape_in_world);
    frame.container_in_shape = mat4f::identity();
    mat4f::invert(frame.container_in_shape, frame.shape_in_container);
    frame.displacement = mat4f::multiply3x3_vec(world_in_container, displacement);

    shapes::set_shape_support(frame.support, shape, frame.scale);
    frame.radius = frame.support.radius + settings.extra_radius;
    frame.scale_sign = vec3f::is_scale_inside_out(frame.container_scale) ? -1.0f : 1.0f;
    frame.active_edge_movement_direction = mat4f::multiply3x3_transposed_vec(frame.container_in_world, settings.active_edge_movement_direction);

    // the bounds and the ray the container's leaves are looked up by are in its unscaled space
    const AABox start_bounds = divide_box_by_scale(aabox::transform_mat4(aabox::scale(shape->aabb, frame.scale), frame.shape_in_container), frame.container_scale);
    const Vec3f walk_displacement = vec3f::divide(frame.displacement, frame.container_scale);
    frame.walk_ray = {aabox::center(start_bounds), walk_displacement, 1.0f};
    frame.half_extents = vec3f::add(aabox::extents(start_bounds), vec3f::divide(vec3f::splat(settings.extra_radius), vec3f::abs(frame.container_scale)));

    const float reach = frame.radius + settings.collision_tolerance + SWEEP_CULL_SLACK;
    frame.shape_bounds = aabox::expand_by_extents(aabox::scale(shape->aabb, frame.scale), vec3f::splat(reach));
    frame.displacement_in_shape = mat4f::multiply3x3_vec(frame.container_in_shape, frame.displacement);

    const AABox end_bounds = {vec3f::add(start_bounds.min, walk_displacement), vec3f::add(start_bounds.max, walk_displacement)};
    frame.swept_bounds = aabox::expand_by_extents(aabox::union_(start_bounds, end_bounds),
                                                  vec3f::divide(vec3f::splat(settings.extra_radius), vec3f::abs(frame.container_scale)));
}

void cast_triangle(CastShapeCollector &collector, CastFrame &frame, Vec3f a, Vec3f b, Vec3f c, uint32_t triangle_active_edges,
                   SubShapeId triangle_sub_shape_id) {
    const CastShapeSettings &settings = *frame.settings;
    a = vec3f::multiply(a, frame.container_scale);
    b = vec3f::multiply(b, frame.container_scale);
    c = vec3f::multiply(c, frame.container_scale);

    if (!triangle_sweep_reaches_shape(frame, collector.early_out_fraction, a, b, c)) return;

    const Vec3f normal = vec3f::scale(vec3f::cross(vec3f::subtract(b, a), vec3f::subtract(c, a)), frame.scale_sign);

    const bool back_facing = vec3f::dot(normal, frame.displacement) > 0.0f;
    if (!settings.collide_with_backfaces_triangles && back_facing) return;

    Support triangle_support;
    support::set_triangle_support(triangle_support, a, b, c);

    GjkCastShapeResult gjk_result = gjk::create_gjk_cast_shape_result();
    gjk::cast_shape(gjk_result, frame.shape_in_container, frame.support, triangle_support, frame.displacement, settings.collision_tolerance, frame.radius,
                    0.0f, collector.early_out_fraction);
    if (gjk_result.hit) resolve_starting_overlap(gjk_result, frame, a, b, c, frame.radius);
    if (!gjk_result.hit) return;

    const float penetration_depth = vec3f::distance(gjk_result.point_a, gjk_result.point_b);

    if (gjk_result.lambda == 0.0f && -penetration_depth >= collector.early_out_fraction) return;

    if (settings.collide_only_with_active_edges && triangle_active_edges != 0b111) {
        // the triangle normal is flipped as the axis points towards the triangle instead of away
        const Vec3f triangle_normal_for_fix = back_facing ? normal : vec3f::negate(normal);
        gjk_result.separating_axis = active_edges::fix_normal(a, b, c, triangle_normal_for_fix, triangle_active_edges, gjk_result.point_b,
                                                              gjk_result.separating_axis, frame.active_edge_movement_direction);
    }

    CastShapeHit hit = cast_shape::create_hit();

    hit.point_a = vec3f::transform_mat4(gjk_result.point_a, frame.container_in_world);
    hit.point_b = vec3f::transform_mat4(gjk_result.point_b, frame.container_in_world);
    hit.penetration_axis = mat4f::multiply3x3_vec(frame.container_in_world, gjk_result.separating_axis);

    hit.status = CastShapeStatus::COLLIDING;
    hit.fraction = gjk_result.lambda;
    hit.normal = vec3f::negate(vec3f::normalize(hit.penetration_axis));
    hit.penetration_depth = penetration_depth;
    hit.sub_shape_id_a = frame.sub_shape_id;
    hit.sub_shape_id_b = triangle_sub_shape_id;
    hit.body_id_b = collector.body_id_b;

    if (settings.collect_faces) {
        const Vec3f normal_in_container = vec3f::negate(gjk_result.separating_axis);
        const Vec3f normal_in_shape = mat4f::multiply3x3_transposed_vec(frame.shape_in_container, normal_in_container);

        // the shape at the contact: its start moved along the displacement by the fraction, into world space
        Mat4f shape_at_contact = frame.shape_in_container;
        shape_at_contact.c[3] = v4f::add(shape_at_contact.c[3], v4f::set_lane<3>(vec3f::scale(frame.displacement, gjk_result.lambda).v, 0.0f));
        const Mat4f shape_to_world_at_contact = mat4f::multiply(frame.container_in_world, shape_at_contact);

        shapes::get_shape_supporting_face(hit.face_a, frame.shape, frame.sub_shape_id, normal_in_shape, shape_to_world_at_contact, frame.scale);

        // the triangle's corners, scaled and in the container's space, wound as the scale leaves it
        const bool inside_out = frame.scale_sign < 0.0f;
        hit.face_b.num_vertices = 3;
        hit.face_b.vertices[0] = a;
        hit.face_b.vertices[1] = inside_out ? c : b;
        hit.face_b.vertices[2] = inside_out ? b : c;
        face::transform_with_mat4_rotation_translation(hit.face_b, frame.container_in_world);
    } else {
        face::clear(hit.face_a);
        face::clear(hit.face_b);
    }

    cast_shape::add_hit(collector, hit);
}

namespace {

struct CastWalk {
    CastShapeCollector *collector;
    CastFrame *frame;
    const Shape *shape;
    const SubShapeIdBuilder *shape_id;
    const Transform *shape_transform;
    Vec3f displacement;
    const SubShapeIdBuilder *container_id;
    const Transform *container_transform;
};

bool sweep_reaches(const CastFrame &frame, float early_out_fraction, const AABox &leaf_bounds) {
    Rayf ray = frame.walk_ray;
    ray.length *= scalar::min(1.0f, scalar::max(scalar::FLOAT_MIN_NORMAL, early_out_fraction));
    return cast_utils::ray_hits_box3(ray, aabox::expand_by_extents(leaf_bounds, frame.half_extents));
}

bool visit_cast_leaf(CastWalk &walk, const ShapeLeaf &leaf) {
    if (walk.collector->early_out_fraction <= -collector::UNBOUNDED) return false;
    if (leaf.kind == ShapeLeaf::Kind::TRIANGLE) {
        const AABox bounds = aabox::from_triangle(vec3f::load(leaf.corners[0]), vec3f::load(leaf.corners[1]), vec3f::load(leaf.corners[2]));
        if (!sweep_reaches(*walk.frame, walk.collector->early_out_fraction, bounds)) return true;
    } else if (leaf.kind == ShapeLeaf::Kind::QUAD) {
        const AABox bounds =
            aabox::union_(aabox::from_triangle(vec3f::load(leaf.corners[0]), vec3f::load(leaf.corners[1]), vec3f::load(leaf.corners[2])),
                          aabox::from_triangle(vec3f::load(leaf.corners[0]), vec3f::load(leaf.corners[2]), vec3f::load(leaf.corners[3])));
        if (!sweep_reaches(*walk.frame, walk.collector->early_out_fraction, bounds)) return true;
    }
    if (leaf.kind == ShapeLeaf::Kind::SHAPE) {
        const ChildWalk children{walk.shape, *walk.shape_id, *walk.shape_transform, *walk.container_id, *walk.container_transform, false};
        children.cast(*walk.collector, *walk.frame->settings, walk.displacement, leaf, leaf.index, leaf.count);
        return walk.collector->early_out_fraction > -collector::UNBOUNDED;
    }
    visit_surface(leaf, *walk.container_id, [&](Vec3f a, Vec3f b, Vec3f c, uint32_t edges, uint32_t, SubShapeId id) {
        cast_triangle(*walk.collector, *walk.frame, a, b, c, edges, id);
    });
    return true;
}

}  // namespace

void cast_convex_vs_container(CastShapeCollector &collector, const CastShapeSettings &settings, const Shape *shape_a,
                              const SubShapeIdBuilder &sub_shape_id_a, const Transform &transform_a, Vec3f displacement_a, const Shape *shape_b,
                              const SubShapeIdBuilder &sub_shape_id_b, const Transform &transform_b) {
    const ShapeDef &def = shapes::def_of(shape_b);
    if (def.for_each_leaf_index == nullptr) return;

    CastFrame frame;
    make_cast_frame(frame, settings, shape_a, sub_shape_id_a, transform_a, displacement_a, transform_b);
    CastWalk walk = {&collector, &frame, shape_a, &sub_shape_id_a, &transform_a, displacement_a, &sub_shape_id_b, &transform_b};
    shapes::for_each_leaf(shape_b, frame.swept_bounds, [&](const ShapeLeaf &leaf) { return visit_cast_leaf(walk, leaf); });
}

}  // namespace container

TUMBLE_NAMESPACE_END
