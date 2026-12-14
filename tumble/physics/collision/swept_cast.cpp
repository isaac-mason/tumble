#include "tumble/physics/collision/swept_cast.h"

#include "tumble/physics/shapes/convex_hull.h"
#include "tumble/physics/shapes/plane.h"

TUMBLE_NAMESPACE_BEGIN

namespace swept_cast {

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

bool supports_mover(const Shape *shape) {
    return vertex_count(shape) != 0 || shape->type == ShapeType::EMPTY;
}

struct Leaf {
    const Shape *shape;
    const CCD::Path &path;
    Transform local;
    SubShapeIdBuilder id;

    Transform at(float t) const { return toi::pose_at(path.sweep, local, t); }

    void face_at(SupportingFace &face, float t, Vec3f direction) const {
        const Transform pose = at(t);
        const Mat4f matrix = mat4f::from_rotation_translation(pose.quaternion, pose.position);
        shapes::get_shape_supporting_face(face, shape, sub_shape::EMPTY_SUB_SHAPE_ID,
                                          mat4f::multiply3x3_transposed_vec(matrix, direction), matrix, pose.scale);
    }
};

struct Query {
    CastShapeCollector &collector;
    CCD::Result &result;
    const CastShapeSettings &settings;
    float tolerance;
    Support core_a;
    Support core_b;

    bool accept(const toi::ToiResult &hit) {
        result.tests++;
        result.distances += hit.distances;
        result.roots += hit.roots;
        if (hit.state == toi::State::FAILED) result.failed++;
        else if (hit.fraction == 0.0f) result.initial++;
        return hit.state == toi::State::HIT && hit.fraction > 0.0f && hit.fraction < 1.0f;
    }

    void make_hit(const Leaf &a, const Leaf &b, const toi::ToiResult &contact, uint32_t ordinal) {
        CastShapeHit hit = cast_shape::create_hit();
        hit.body_id_b = collector.body_id_b;
        hit.status = CastShapeStatus::COLLIDING;
        hit.fraction = contact.fraction;
        hit.penetration_axis = contact.normal;
        hit.normal = vec3f::negate(contact.normal);
        hit.point_a = vec3f::scale_and_add(contact.point_a, contact.normal, core_a.radius);
        hit.point_b = vec3f::scale_and_add(contact.point_b, contact.normal, -core_b.radius);
        const float gap = contact.distance - (core_a.radius + core_b.radius);
        hit.penetration_depth = scalar::max(0.0f, -gap);
        hit.sub_shape_id_a = a.id.value;
        hit.sub_shape_id_b = b.id.value;
        if (gap <= tolerance) {
            a.face_at(hit.face_a, hit.fraction, hit.normal);
            b.face_at(hit.face_b, hit.fraction, hit.penetration_axis);
        }
        ccd::add_toi_hit(collector, hit, ordinal);
    }

    bool cast_leaf(const Leaf &a, const Leaf &b) {
        const toi::ToiProxy proxy_a{core_a, vertex_count(a.shape), a.local};
        toi::ToiResult hit;
        if (b.shape->type == ShapeType::PLANE) {
            core_b.radius = 0;
            hit = toi::cast_plane(a.path.sweep, proxy_a, plane::world_plane(b.shape, b.at(0)));
        } else {
            shapes::set_shape_support(core_b, b.shape, b.local.scale);
            hit = toi::time_of_impact(a.path.sweep, proxy_a, b.path.sweep, {core_b, vertex_count(b.shape), b.local});
        }
        if (accept(hit)) make_hit(a, b, hit, 0);
        return hit.state != toi::State::FAILED;
    }
};

static Leaf root(const Shape *shape, const CCD::Path &path) {
    return {shape, path, transform::make(vec3f::negate(shape->center_of_mass), quatf::identity()), sub_shape::builder()};
}

bool visit_pair(CastShapeCollector &collector, CCD::Result &result, const CastShapeSettings &settings, float tolerance,
                const Shape *shape_a, const CCD::Path &a, const Shape *shape_b, const CCD::Path &b) {
    if (shape_a->type == ShapeType::EMPTY || shape_b->type == ShapeType::EMPTY) return true;
    if (!vertex_count(shape_a) || (!vertex_count(shape_b) && shape_b->type != ShapeType::PLANE)) return false;
    Query query{collector, result, settings, tolerance, {}, {}};
    shapes::set_shape_support(query.core_a, shape_a, vec3f::splat(1.0f));
    return query.cast_leaf(root(shape_a, a), root(shape_b, b));
}

}

TUMBLE_NAMESPACE_END
