#include "tumble/physics/collision/swept_cast.h"

#include "tumble/physics/collision/active_edges.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/shapes/capsule.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/shapes/container.h"
#include "tumble/physics/shapes/convex_hull.h"
#include "tumble/physics/shapes/offset_center_of_mass.h"
#include "tumble/physics/shapes/plane.h"
#include "tumble/physics/shapes/scaled.h"
#include "tumble/physics/shapes/transformed.h"
#include "tumble/physics/shapes/utils/triangle_mesh_bvh.h"

TUMBLE_NAMESPACE_BEGIN

namespace swept_cast {

static Vec3f modified_cross(Vec3f rotation, Vec3f extent) {
    const V128 a = vec3f::abs(rotation).v;
    const V128 b = extent.v;
    return {v4f::add(v4f::mul(v4f::shuffle<1, 2, 0, 0>(a), v4f::shuffle<2, 0, 1, 1>(b)),
                     v4f::mul(v4f::shuffle<2, 0, 1, 1>(a), v4f::shuffle<1, 2, 0, 0>(b)))};
}

bool fast_body(const BodySim &sim, const BodyState &state, Vec3f travel, float dt, float inner_radius, float sleep_speed) {
    const Quatf inverse = quatf::conjugate(sim.quaternion);
    const Vec3f omega = vec3f::transform_quat(state.angular_velocity, inverse);
    const Vec3f delta = vec3f::transform_quat(quatf::xyz(state.rotation), inverse);
    const float speed = vec3f::length(state.linear_velocity) + vec3f::length(modified_cross(omega, sim.max_extent));
    const float distance = vec3f::length(travel) + 2.0f * vec3f::length(modified_cross(delta, sim.max_extent));
    if (scalar::max(speed, 0.5f * (1.0f / dt) * distance) <= sleep_speed) return false;
    return scalar::max(distance, dt * speed) > SAFETY_FACTOR * inner_radius;
}

float angular_reach(float radius, Quatf start, Quatf end) {
    const Vec3f turn = quatf::xyz(quatf::multiply(end, quatf::conjugate(start)));
    return 2.0f * radius * scalar::min(1.0f, vec3f::length(turn));
}

AABox translated_bounds(const AABox &start, Vec3f displacement, float padding) {
    const AABox end{vec3f::add(start.min, displacement), vec3f::add(start.max, displacement)};
    const AABox bounds = aabox::expand_by_margin(aabox::union_(start, end), padding);
    const Vec3f magnitude = vec3f::max(vec3f::abs(bounds.min), vec3f::abs(bounds.max));
    return aabox::expand_by_extents(bounds, vec3f::scale(magnitude, scalar::FLOAT_EPSILON));
}

AABox sweep_bounds(const toi::Sweep &sweep, const AABox &start, float radius, float reach) {
    const AABox sphere = translated_bounds({sweep.center, sweep.center}, sweep.displacement, radius + toi::PADDING);
    const AABox arc = translated_bounds(start, sweep.displacement, reach + toi::PADDING);
    return {vec3f::max(sphere.min, arc.min), vec3f::min(sphere.max, arc.max)};
}

static uint32_t vertex_count(const Shape *shape) {
    switch (shape->type) {
        case ShapeType::SPHERE: return 1;
        case ShapeType::CAPSULE: return 2;
        case ShapeType::BOX: return 8;
        case ShapeType::CONVEX_HULL: return shapes::as<ConvexHullShape>(shape).data->polytope.vertex_count;
        default: return 0;
    }
}

static bool fast_leaf(const Shape *shape, const toi::Sweep &sweep, const Transform &local) {
    if (!vertex_count(shape)) return shape->type != ShapeType::EMPTY;
    const Vec3f scale = vec3f::abs(local.scale);
    const float min_scale = scalar::min(vec3f::x(scale), scalar::min(vec3f::y(scale), vec3f::z(scale)));
    const float inner = min_scale * shapes::get_shape_inner_radius(shape);
    float radius;
    if (shape->type == ShapeType::SPHERE) radius = inner;
    else if (shape->type == ShapeType::CAPSULE) radius = inner + min_scale * shapes::as<CapsuleShape>(shape).half_height_of_cylinder;
    else {
        const Vec3f far = vec3f::max(vec3f::abs(vec3f::subtract(shape->aabb.max, shape->center_of_mass)),
                                     vec3f::abs(vec3f::subtract(shape->aabb.min, shape->center_of_mass)));
        radius = vec3f::length(vec3f::multiply(far, scale));
    }
    const Vec3f offset = vec3f::add(local.position, vec3f::transform_quat(vec3f::multiply(shape->center_of_mass, local.scale), local.quaternion));
    const Vec3f start = vec3f::transform_quat(offset, sweep.start);
    const Vec3f end = vec3f::add(sweep.displacement, vec3f::transform_quat(offset, sweep.end));
    const float chord = 2.0f * vec3f::length(quatf::xyz(quatf::multiply(quatf::conjugate(sweep.start), sweep.end)));
    return vec3f::distance(start, end) + chord * radius > SAFETY_FACTOR * inner;
}

bool supports_mover(const Shape *shape) {
    switch (shape->type) {
        case ShapeType::EMPTY: return true;
        case ShapeType::SCALED: return supports_mover(shapes::as<ScaledShape>(shape).shape);
        case ShapeType::TRANSFORMED: return supports_mover(shapes::as<TransformedShape>(shape).shape);
        case ShapeType::OFFSET_CENTER_OF_MASS: return supports_mover(shapes::as<OffsetCenterOfMassShape>(shape).shape);
        case ShapeType::COMPOUND:
        case ShapeType::STATIC_COMPOUND: {
            const auto &children = compound::children_of(shape);
            for (uint32_t i = 0; i < children.length; i++) {
                if (!supports_mover(children[i].shape)) return false;
            }
            return true;
        }
        default: return vertex_count(shape) != 0;
    }
}

struct Leaf {
    const Shape *shape;
    const CCD::Path &path;
    Transform local;
    SubShapeIdBuilder id;

    Transform at(float t) const { return toi::pose_at(path.sweep, local, t); }

    void unwrap() {
        for (;;) {
            if (shape->type == ShapeType::TRANSFORMED) {
                const Transform parent = local;
                transformed::inner_transform(local, parent, shape);
                shape = shapes::as<TransformedShape>(shape).shape;
            } else if (shape->type == ShapeType::SCALED) {
                const auto &scaled = shapes::as<ScaledShape>(shape);
                local.scale = vec3f::multiply(local.scale, scaled.scale);
                shape = scaled.shape;
            } else if (shape->type == ShapeType::OFFSET_CENTER_OF_MASS) {
                shape = shapes::as<OffsetCenterOfMassShape>(shape).shape;
            } else return;
        }
    }

    Leaf child(const ShapeLeaf &leaf) const {
        Leaf next{leaf.shape, path, {}, {}};
        sub_shape::push_index(next.id, id, leaf.index, leaf.count);
        container::leaf_transform(next.local, local, leaf.position, leaf.quaternion);
        next.unwrap();
        return next;
    }

    float radius() const {
        const AABox box = aabox::transform_mat4(shape->aabb, mat4f::from_rotation_translation_scale(local.quaternion, local.position, local.scale));
        return vec3f::length(vec3f::max(vec3f::abs(box.min), vec3f::abs(box.max)));
    }

    AABox bounds() const {
        const Transform start = at(0);
        const AABox box = aabox::transform_mat4(shape->aabb, mat4f::from_rotation_translation_scale(start.quaternion, start.position, start.scale));
        const float r = radius();
        return sweep_bounds(path.sweep, box, r, angular_reach(r, path.sweep.start, path.sweep.end));
    }

    AABox query_bounds(const AABox &other) const {
        if (path.swept) return shape->aabb;
        const Transform pose = at(0);
        const Mat4f inverse = mat4f::invert_rotation_translation(mat4f::from_rotation_translation(pose.quaternion, pose.position));
        const AABox relative = translated_bounds(other, vec3f::negate(path.sweep.displacement), 0);
        return container::divide_box_by_scale(aabox::transform_mat4(relative, inverse), local.scale);
    }

    void face_at(SupportingFace &face, float t, Vec3f direction) const {
        const Transform pose = at(t);
        const Mat4f matrix = mat4f::from_rotation_translation(pose.quaternion, pose.position);
        shapes::get_shape_supporting_face(face, shape, sub_shape::EMPTY_SUB_SHAPE_ID,
                                          mat4f::multiply3x3_transposed_vec(matrix, direction), matrix, pose.scale);
    }
};

bool fast_shape(const Shape *shape, const toi::Sweep &sweep) {
    const CCD::Path path{sweep, {}, true};
    Leaf leaf{shape, path, transform::make(vec3f::negate(shape->center_of_mass), quatf::identity()), sub_shape::builder()};
    leaf.unwrap();
    return fast_leaf(leaf.shape, sweep, leaf.local);
}

static bool preflight(const Leaf &leaf, const AABox &other, ShapeType mover) {
    const ShapeType type = leaf.shape->type;
    if (type == ShapeType::EMPTY || vertex_count(leaf.shape)) return true;
    const bool fixed = !leaf.path.swept && vec3f::squared_length(leaf.path.sweep.displacement) == 0;
    if (type == ShapeType::PLANE || type == ShapeType::TRIANGLE_MESH) return fixed;
    const auto &def = shapes::def_of(leaf.shape);
    if (!def.for_each_leaf_index || !def.get_leaf) return false;
    if (shapes::is_user_shape_type(type) && (!fixed || shapes::cast_fn(mover, type) != container::cast_convex_vs_container)) return false;
    bool supported = true;
    shapes::for_each_leaf(leaf.shape, leaf.query_bounds(other), [&](const ShapeLeaf &item) {
        supported = item.kind == ShapeLeaf::Kind::SHAPE ? preflight(leaf.child(item), other, mover) : fixed;
        return supported;
    });
    return supported;
}

struct Surface {
    Vec3f corners[3];
    uint32_t edges;
};

static float arc_margin(const toi::Sweep &sweep, float radius) {
    const Quatf turn = quatf::multiply(sweep.end, quatf::conjugate(sweep.start));
    const float divisor = 1.0f + scalar::abs(quatf::w(turn));
    return toi::PADDING + 2.0f * radius * vec3f::squared_length(quatf::xyz(turn)) / (divisor * divisor);
}

static bool separated_edge(Vec3f edge, Vec3f sum, Vec3f adjacent, Vec3f extent) {
    const Vec3f projection = vec3f::abs(vec3f::cross(edge, sum));
    const Vec3f span = vec3f::abs(vec3f::cross(edge, adjacent));
    const Vec3f radius = vec3f::scale(modified_cross(edge, extent), 2.0f);
    return (v4f::bitmask(v4f::gt(vec3f::subtract(projection, span).v, radius.v)) & 7u) != 0;
}

static bool overlaps_triangle(Vec3f extent, Vec3f a, Vec3f b, Vec3f c) {
    if (!aabox::intersects({vec3f::negate(extent), extent}, aabox::from_triangle(a, b, c))) return false;
    const Vec3f ab = vec3f::subtract(b, a), bc = vec3f::subtract(c, b), ca = vec3f::subtract(a, c);
    const Vec3f n = vec3f::cross(ab, bc);
    if (scalar::abs(vec3f::dot(n, a)) > vec3f::dot(vec3f::abs(n), extent)) return false;
    return !separated_edge(ab, vec3f::add(a, c), ca, extent) && !separated_edge(bc, vec3f::add(a, b), ab, extent) &&
           !separated_edge(ca, vec3f::add(b, c), bc, extent);
}

struct SurfaceBounds {
    Mat4f start;
    Mat4f end;
    AABox box;
    AABox rotated;
    float padding;
    float limit;
    Vec3f extent;
    Vec3f offset;

    void shorten(float fraction) {
        limit = fraction;
        const AABox clipped{vec3f::lerp(box.min, rotated.min, fraction), vec3f::lerp(box.max, rotated.max, fraction)};
        const AABox local = aabox::expand_by_margin(aabox::union_(box, clipped), padding);
        extent = aabox::extents(local);
        offset = vec3f::subtract(mat4f::get_translation(start), aabox::center(local));
    }

    Vec3f relative(Vec3f point) const { return vec3f::add(offset, mat4f::multiply3x3_vec(start, point)); }

    bool above(Support &core, Vec3f n, Vec3f origin) const {
        const Vec3f axis = mat4f::multiply3x3_vec(start, n);
        const float gap = vec3f::dot(axis, vec3f::subtract(support::evaluate(core, vec3f::negate(axis)), mat4f::multiply_vec3(start, origin)));
        const float margin = (padding + core.radius) * vec3f::length(n);
        if (gap <= margin) return false;
        const Vec3f last_axis = mat4f::multiply3x3_vec(end, n);
        const float last_gap = vec3f::dot(last_axis, vec3f::subtract(support::evaluate(core, vec3f::negate(last_axis)), mat4f::multiply_vec3(end, origin)));
        return gap + limit * (last_gap - gap) > margin;
    }
};

struct HullBounds {
    const Polytope *hull = nullptr;
    V128 offsets[(polytope::MAX_FACES + 3) / 4];

    void set(const Leaf &a, Support &core) {
        hull = nullptr;
        if (a.shape->type != ShapeType::CONVEX_HULL) return;
        hull = &shapes::as<ConvexHullShape>(a.shape).data->polytope;
        const auto &s = a.path.sweep;
        const float chord = angular_reach(1.0f, s.start, s.end);
        const float margin = arc_margin(s, a.radius() + toi::PADDING) + 0.25f * chord * vec3f::length(s.displacement);
        for (uint32_t i = 0; i < hull->face_stride; i += 4) {
            float distances[4] = {};
            for (uint32_t k = 0; k < 4 && i + k < hull->face_count; k++) {
                const Vec3f n = vec3f::load(&hull->planes[i + k].x, 0);
                distances[k] = vec3f::dot(n, support::evaluate(core, n)) + margin * vec3f::length(n);
            }
            offsets[i / 4] = v4f::load4(distances);
        }
    }

    bool outside(const SurfaceBounds &bounds, const Vec3f *v) const {
        if (!hull) return false;
        Vec3f p[6];
        for (uint32_t i = 0; i < 3; i++) {
            p[i] = mat4f::multiply_vec3(bounds.start, v[i]);
            p[i + 3] = vec3f::lerp(p[i], mat4f::multiply_vec3(bounds.end, v[i]), bounds.limit);
        }
        const float *n = hull->soa_normals;
        const uint32_t stride = hull->face_stride;
        for (uint32_t i = 0; i < stride; i += 4) {
            const V128 x = v4f::load4(n + i), y = v4f::load4(n + stride + i), z = v4f::load4(n + 2 * stride + i);
            auto project = [&](Vec3f point) {
                const V128 xy = v4f::add(v4f::mul(x, v4f::splat(vec3f::x(point))), v4f::mul(y, v4f::splat(vec3f::y(point))));
                return v4f::add(xy, v4f::mul(z, v4f::splat(vec3f::z(point))));
            };
            const V128 start = v4f::min(project(p[0]), v4f::min(project(p[1]), project(p[2])));
            const V128 end = v4f::min(project(p[3]), v4f::min(project(p[4]), project(p[5])));
            if (v4f::bitmask(v4f::gt(v4f::min(start, end), offsets[i / 4]))) return true;
        }
        return false;
    }
};

template <typename Visit>
static void visit_terrain(const Shape *shape, const AABox &query, const SurfaceBounds &bounds, Vec3f scale, Visit visit) {
    if (shape->type != ShapeType::TRIANGLE_MESH) {
        shapes::for_each_leaf(shape, query, visit);
        return;
    }
    const auto &data = *shapes::as<TriangleMeshShape>(shape).data;
    const Mat4f linear = mat4f::scale(bounds.start, scale);
    const Mat4f magnitude = {{v4f::abs(linear.c[0]), v4f::abs(linear.c[1]), v4f::abs(linear.c[2]), v4f::zero()}};
    auto distance = [&](int32_t node) {
        const AABox box = bvh::node_get_bounds(data.nodes, node);
        if (!aabox::intersects(box, query)) return scalar::INF;
        const Vec3f center = vec3f::add(bounds.offset, mat4f::multiply3x3_vec(linear, aabox::center(box)));
        const Vec3f extent = vec3f::add(bounds.extent, mat4f::multiply3x3_vec(magnitude, aabox::extents(box)));
        return (v4f::bitmask(v4f::gt(vec3f::abs(center).v, extent.v)) & 7u) ? scalar::INF : 0.0f;
    };
    if (!data.node_count || distance(0) == scalar::INF) return;
    triangle_mesh_bvh::walk_triangles(data, distance, [] { return scalar::INF; }, [](auto, auto) { return true; }, [&](uint32_t index) {
        ShapeLeaf leaf;
        triangle_mesh::get_leaf(leaf, shape, index);
        return visit(leaf);
    });
}

struct Query {
    CastShapeCollector &collector;
    CCD::Result &result;
    const CastShapeSettings &settings;
    float tolerance;
    Support core_a;
    Support core_b;
    HullBounds hull;

    bool accept(const toi::ToiResult &hit) {
        result.tests++;
        result.distances += hit.distances;
        result.roots += hit.roots;
        if (hit.state == toi::State::FAILED) result.failed++;
        else if (hit.fraction == 0.0f) result.initial++;
        return (hit.state == toi::State::HIT || hit.state == toi::State::FAILED) && hit.fraction > 0.0f && hit.fraction < 1.0f &&
               vec3f::squared_length(hit.normal) > 0 && __builtin_isfinite(hit.distance);
    }

    void make_hit(const Leaf &a, const Leaf &b, const toi::ToiResult &contact, float radius, uint32_t ordinal,
                  const Surface *surface = nullptr, bool centroid = false) {
        CastShapeHit hit = cast_shape::create_hit();
        hit.body_id_b = collector.body_id_b;
        hit.status = CastShapeStatus::COLLIDING;
        hit.fraction = contact.fraction;
        hit.penetration_axis = contact.normal;
        hit.normal = vec3f::negate(contact.normal);
        hit.point_a = vec3f::scale_and_add(contact.point_a, contact.normal, radius);
        hit.point_b = vec3f::scale_and_add(contact.point_b, contact.normal, -core_b.radius);
        const float gap = contact.distance - (radius + core_b.radius);
        hit.penetration_depth = scalar::max(0.0f, -gap);
        hit.sub_shape_id_a = a.id.value;
        hit.sub_shape_id_b = b.id.value;
        if (!centroid && gap <= tolerance) {
            a.face_at(hit.face_a, hit.fraction, hit.normal);
            if (surface) {
                const Transform pose = b.at(hit.fraction);
                hit.face_b.num_vertices = 3;
                for (uint32_t i = 0; i < 3; i++) {
                    hit.face_b.vertices[i] = vec3f::add(pose.position, vec3f::transform_quat(surface->corners[i], pose.quaternion));
                }
            } else b.face_at(hit.face_b, hit.fraction, hit.penetration_axis);
        }
        ccd::add_toi_hit(collector, hit, ordinal);
    }

    void cast_leaf(const Leaf &a, const Leaf &b) {
        const toi::ToiProxy proxy_a{core_a, vertex_count(a.shape), a.local};
        toi::ToiResult hit;
        if (b.shape->type == ShapeType::PLANE) {
            core_b.radius = 0;
            hit = toi::cast_plane(a.path.sweep, proxy_a, plane::world_plane(b.shape, b.at(0)));
        } else {
            shapes::set_shape_support(core_b, b.shape, b.local.scale);
            hit = toi::time_of_impact(a.path.sweep, proxy_a, b.path.sweep, {core_b, vertex_count(b.shape), b.local});
        }
        if (accept(hit)) make_hit(a, b, hit, core_a.radius, 0);
    }

    void cast_triangle(const Leaf &a, const Leaf &b, Surface &surface, uint32_t ordinal, const SurfaceBounds &bounds) {
        Vec3f *v = surface.corners;
        const Vec3f normal = vec3f::cross(vec3f::subtract(v[1], v[0]), vec3f::subtract(v[2], v[0]));
        if (!(vec3f::squared_length(normal) > 0)) return;
        if (bounds.above(core_a, normal, v[0]) || bounds.above(core_a, vec3f::negate(normal), v[0])) return;
        if (hull.outside(bounds, v)) return;
        support::set_triangle_support(core_b, v[0], v[1], v[2]);
        const toi::ToiProxy triangle{core_b, 3, b.local};
        const float limit = collector.early_out_fraction;
        auto hit = toi::time_of_impact(b.path.sweep, triangle, a.path.sweep, {core_a, vertex_count(a.shape), a.local}, limit);
        float radius = core_a.radius;
        const bool retry = !accept(hit);
        if (retry) {
            if (hit.fraction != 0) return;
            const Vec3f scale = vec3f::abs(a.local.scale);
            const float min_scale = scalar::min(vec3f::x(scale), scalar::min(vec3f::y(scale), vec3f::z(scale)));
            const float slop = convex_manifold::LINEAR_SLOP;
            radius = scalar::max(0.5f * min_scale * shapes::get_shape_inner_radius(a.shape), slop) + slop;
            Support centroid;
            support::set_point_support(centroid, vec3f::multiply(a.shape->center_of_mass, a.local.scale));
            centroid.radius = radius;
            hit = toi::time_of_impact(b.path.sweep, triangle, a.path.sweep, {centroid, 1, a.local}, limit);
            if (!accept(hit)) return;
        }
        const Vec3f on_triangle = hit.point_a;
        hit.point_a = hit.point_b;
        hit.point_b = on_triangle;
        hit.normal = vec3f::negate(hit.normal);
        const Transform pose = b.at(hit.fraction);
        const Quatf inverse = quatf::conjugate(pose.quaternion);
        const Vec3f motion = vec3f::subtract(toi::point_motion(a.path.sweep, hit.point_a, hit.fraction),
                                             toi::point_motion(b.path.sweep, hit.point_b, hit.fraction));
        const Vec3f direction = vec3f::transform_quat(motion, inverse);
        const Vec3f axis = vec3f::transform_quat(hit.normal, inverse);
        if (vec3f::dot(normal, direction) > 0 || vec3f::dot(normal, axis) > 0) return;
        if (settings.collide_only_with_active_edges && surface.edges != 7) {
            const Vec3f point = vec3f::transform_quat(vec3f::subtract(hit.point_b, pose.position), inverse);
            const Vec3f fixed = active_edges::fix_normal(v[0], v[1], v[2], vec3f::negate(normal), surface.edges, point, axis, direction);
            hit.normal = vec3f::normalize(vec3f::transform_quat(fixed, pose.quaternion));
        }
        make_hit(a, b, hit, radius, ordinal, &surface, retry);
    }

    void visit_targets(const Leaf &a, const Leaf &b, const AABox &bounds_a) {
        if (b.shape->type == ShapeType::EMPTY) return;
        if (vertex_count(b.shape) || b.shape->type == ShapeType::PLANE) {
            cast_leaf(a, b);
            return;
        }
        const Transform start = a.at(0), finish = a.at(1), target = b.at(0);
        const Mat4f first = mat4f::from_rotation_translation(start.quaternion, start.position);
        const Mat4f last = mat4f::from_rotation_translation(finish.quaternion, finish.position);
        const Mat4f inverse = mat4f::invert_rotation_translation(first);
        const AABox box = aabox::scale(a.shape->aabb, start.scale);
        const float margin = arc_margin(a.path.sweep, a.radius());
        const AABox world = aabox::union_(aabox::transform_mat4(box, first), aabox::transform_mat4(box, last));
        const AABox query = b.query_bounds(translated_bounds(world, {}, margin));
        const Mat4f mesh = mat4f::from_rotation_translation(target.quaternion, target.position);
        SurfaceBounds bounds{mat4f::multiply(inverse, mesh), mat4f::multiply(mat4f::invert_rotation_translation(last), mesh),
                             box, aabox::transform_mat4(box, mat4f::multiply(inverse, last)), margin, 1, {}, {}};
        bounds.shorten(collector.early_out_fraction);
        visit_terrain(b.shape, query, bounds, target.scale, [&](const ShapeLeaf &item) {
            if (item.kind == ShapeLeaf::Kind::SHAPE) {
                const Leaf next = b.child(item);
                if ((!b.path.swept || a.path.swept || fast_leaf(next.shape, b.path.sweep, next.local)) &&
                    aabox::intersects(bounds_a, next.bounds())) visit_targets(a, next, bounds_a);
            } else {
                Leaf triangle = b;
                sub_shape::push_index(triangle.id, b.id, item.index, item.count);
                const bool quad = item.kind == ShapeLeaf::Kind::QUAD;
                for (uint32_t half = 0; half < (quad ? 2u : 1u); half++) {
                    const uint32_t *indices = container::QUAD_CORNERS[half];
                    Surface surface;
                    surface.edges = quad ? container::quad_active_edges(item.active_edges, half) : item.active_edges;
                    Vec3f *v = surface.corners;
                    for (uint32_t i = 0; i < 3; i++) v[i] = vec3f::multiply(vec3f::load(item.corners[indices[i]]), target.scale);
                    if (!overlaps_triangle(bounds.extent, bounds.relative(v[0]), bounds.relative(v[1]), bounds.relative(v[2]))) continue;
                    if (vec3f::is_scale_inside_out(target.scale)) {
                        const Vec3f tmp = v[1];
                        v[1] = v[2];
                        v[2] = tmp;
                        surface.edges = ((surface.edges & 1) << 2) | (surface.edges & 2) | ((surface.edges & 4) >> 2);
                    }
                    cast_triangle(a, triangle, surface, half, bounds);
                    if (collector.early_out_fraction < bounds.limit) bounds.shorten(collector.early_out_fraction);
                    if (cast_shape::should_early_out(collector)) return false;
                }
            }
            return !cast_shape::should_early_out(collector);
        });
    }

    template <bool CHECK_ONLY>
    bool visit_leaves(const Leaf &a, const Leaf &b, const AABox &bounds_a) {
        if (a.shape->type == ShapeType::EMPTY) return true;
        if (vertex_count(a.shape)) {
            if constexpr (CHECK_ONLY) return preflight(b, bounds_a, a.shape->type);
            shapes::set_shape_support(core_a, a.shape, a.local.scale);
            hull.set(a, core_a);
            visit_targets(a, b, bounds_a);
            return true;
        }
        bool supported = true;
        shapes::for_each_leaf(a.shape, a.query_bounds(b.path.bounds), [&](const ShapeLeaf &item) {
            const Leaf next = a.child(item);
            const AABox bounds = next.bounds();
            if ((!a.path.swept || fast_leaf(next.shape, a.path.sweep, next.local)) && aabox::intersects(bounds, b.path.bounds))
                supported = visit_leaves<CHECK_ONLY>(next, b, bounds);
            return supported && !cast_shape::should_early_out(collector);
        });
        return supported;
    }
};

static Leaf root(const Shape *shape, const CCD::Path &path) {
    Leaf leaf{shape, path, transform::make(vec3f::negate(shape->center_of_mass), quatf::identity()), sub_shape::builder()};
    leaf.unwrap();
    return leaf;
}

bool visit_pair(CastShapeCollector &collector, CCD::Result &result, const CastShapeSettings &settings, float tolerance,
                const Shape *shape_a, const CCD::Path &a, const Shape *shape_b, const CCD::Path &b) {
    const Leaf first = root(shape_a, a), second = root(shape_b, b);
    if (!a.swept && !supports_mover(shape_a)) return false;
    Query query{collector, result, settings, tolerance, {}, {}, {}};
    if (vertex_count(first.shape) && vertex_count(second.shape)) {
        shapes::set_shape_support(query.core_a, first.shape, first.local.scale);
        query.cast_leaf(first, second);
        return true;
    }
    if (!query.visit_leaves<true>(first, second, a.bounds)) return false;
    query.visit_leaves<false>(first, second, a.bounds);
    return true;
}

}

TUMBLE_NAMESPACE_END
