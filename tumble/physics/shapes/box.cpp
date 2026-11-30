#include "tumble/physics/shapes/box.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec4f.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace box {

Shape *create(const BoxShapeSettings &settings) {
    BoxShape *shape = shapes::allocate<BoxShape>();
    // always at origin
    shape->center_of_mass = vec3f::zero();
    shape->half_extents = settings.half_extents;
    shape->density = settings.density;
    shape->material_id = settings.material_id;
    shape->polytope.block = nullptr;
    shape->polytope.bytes = 0;
    update(shape);
    return shape;
}

static void destroy(Shape *shape) {
    polytope::destroy(shapes::as<BoxShape>(shape).polytope);
    shapes::release<BoxShape>(shape);
}

static float compute_box_volume(Vec3f half_extents) {
    // V = width * height * depth
    // half extents are already half the full dimensions, so multiply by 8
    return 8.0f * vec3f::x(half_extents) * vec3f::y(half_extents) * vec3f::z(half_extents);
}

static AABox compute_box_local_bounds(Vec3f half_extents) { return aabox::make(vec3f::negate(half_extents), half_extents); }

void update(Shape *shape) {
    BoxShape &box = shapes::as<BoxShape>(shape);
    const Vec3f half_extents = box.half_extents;
    const float x = vec3f::x(half_extents), y = vec3f::y(half_extents), z = vec3f::z(half_extents);
    // dimensions must be non-negative
    TUMBLE_ASSERT(x >= 0.0f && y >= 0.0f && z >= 0.0f);
    shape->aabb = compute_box_local_bounds(half_extents);
    shape->volume = compute_box_volume(half_extents);
    polytope::destroy(box.polytope);
    polytope::create_box(box.polytope, {x, y, z});
}

void compute_mass_properties(MassProperties &out, const Shape *shape) {
    const Vec3f full_extents = vec3f::scale(shapes::as<BoxShape>(shape).half_extents, 2.0f);
    mass_properties::set_mass_and_inertia_of_solid_box(out, full_extents, shapes::as<BoxShape>(shape).density);
}

void get_surface_normal(SurfaceNormalResult &io, const Shape *shape, SubShapeId sub_shape_id) {
    TUMBLE_ASSERT(sub_shape::is_empty(sub_shape_id));
    (void)sub_shape_id;
    const Vec3f half_extents = shapes::as<BoxShape>(shape).half_extents;

    // get absolute distance from center to each face
    const Vec3f diff = vec3f::abs(vec3f::subtract(vec3f::abs(io.position), half_extents));
    const float diff_x = vec3f::x(diff);
    const float diff_y = vec3f::y(diff);
    const float diff_z = vec3f::z(diff);

    // find axis closest to box surface
    int dominant_axis = 0;
    float min_dist = diff_x;
    if (diff_y < min_dist) {
        dominant_axis = 1;
        min_dist = diff_y;
    }
    if (diff_z < min_dist) {
        dominant_axis = 2;
    }

    // return axis normal with sign based on position
    float normal[3] = {0.0f, 0.0f, 0.0f};
    const float position[3] = {vec3f::x(io.position), vec3f::y(io.position), vec3f::z(io.position)};
    normal[dominant_axis] = position[dominant_axis] > 0.0f ? 1.0f : -1.0f;
    io.normal = vec3f::make(normal[0], normal[1], normal[2]);
}

static void set_face(SupportingFace &face, float x0, float y0, float z0, float x1, float y1, float z1, float x2, float y2, float z2,
                     float x3, float y3, float z3) {
    face.vertices[0] = vec3f::make(x0, y0, z0);
    face.vertices[1] = vec3f::make(x1, y1, z1);
    face.vertices[2] = vec3f::make(x2, y2, z2);
    face.vertices[3] = vec3f::make(x3, y3, z3);
}

void get_supporting_face(SupportingFaceResult &io, Vec3f direction, const Shape *shape, SubShapeId) {
    // the face of the scaled box: |scale| sizes it, so a mirrored scale changes nothing (the box
    // is symmetric) and the winding stays outward; the transform then carries rotation and translation only
    const Vec3f half_extents = vec3f::multiply(vec3f::abs(io.scale), shapes::as<BoxShape>(shape).half_extents);
    const float hx = vec3f::x(half_extents);
    const float hy = vec3f::y(half_extents);
    const float hz = vec3f::z(half_extents);
    SupportingFace &face = io.face;

    // find dominant axis
    const float abs_x = scalar::abs(vec3f::x(direction));
    const float abs_y = scalar::abs(vec3f::y(direction));
    const float abs_z = scalar::abs(vec3f::z(direction));

    face.num_vertices = 4;

    if (abs_x >= abs_y && abs_x >= abs_z) {
        // face perpendicular to x axis
        if (vec3f::x(direction) < 0.0f) {
            // positive x face (direction points toward -x, so face is on +x side)
            set_face(face, hx, -hy, -hz, hx, hy, -hz, hx, hy, hz, hx, -hy, hz);
        } else {
            set_face(face, -hx, -hy, -hz, -hx, -hy, hz, -hx, hy, hz, -hx, hy, -hz);
        }
    } else if (abs_y >= abs_x && abs_y >= abs_z) {
        // face perpendicular to y axis
        if (vec3f::y(direction) < 0.0f) {
            set_face(face, -hx, hy, -hz, -hx, hy, hz, hx, hy, hz, hx, hy, -hz);
        } else {
            set_face(face, -hx, -hy, -hz, hx, -hy, -hz, hx, -hy, hz, -hx, -hy, hz);
        }
    } else {
        // face perpendicular to z axis
        if (vec3f::z(direction) < 0.0f) {
            set_face(face, -hx, -hy, hz, hx, -hy, hz, hx, hy, hz, -hx, hy, hz);
        } else {
            set_face(face, -hx, -hy, -hz, -hx, hy, -hz, hx, hy, -hz, hx, -hy, -hz);
        }
    }

    face::transform_with_mat4_rotation_translation(face, io.transform);
}

float get_inner_radius(const Shape *shape) {
    const Vec3f half_extents = shapes::as<BoxShape>(shape).half_extents;
    return scalar::min(vec3f::x(half_extents), scalar::min(vec3f::y(half_extents), vec3f::z(half_extents)));
}

void set_support(Support &out, const Shape *shape, Vec3f scale) {
    out.get_support = support::box_support;
    out.has_transform = false;
    out.add_radius = 0.0f;
    out.radius = 0.0f;
    out.box.half_extents = vec3f::multiply(vec3f::abs(scale), shapes::as<BoxShape>(shape).half_extents);
}

ShapeDef def() {
    ShapeDef shape_def = {};
    shape_def.type = ShapeType::BOX;
    shape_def.destroy = destroy;
    shape_def.set_support = set_support;
    shape_def.get_convex_geometry = convex::box_geometry;
    shape_def.compute_mass_properties = compute_mass_properties;
    shape_def.get_surface_normal = get_surface_normal;
    shape_def.get_supporting_face = get_supporting_face;
    shape_def.get_material = convex::get_convex_material;
    shape_def.get_inner_radius = get_inner_radius;
    shape_def.cast_ray = cast_ray_vs_box;
    shape_def.collide_point = collide_point_vs_box;
    return shapes::define_shape(shape_def);
}

/* cast ray */

void cast_ray_vs_box(CastRayCollector &collector, const CastRaySettings &settings, const Rayf &ray,
                     const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    // transform the ray into the box's rotation-local frame (translation + rotation removed). scale is folded into the
    // half extents below rather than inverted out of the ray, matching the gjk path's convention, so the geometry is
    // identical.
    const Quatf inv_quat = quatf::conjugate(transform.quaternion);

    Vec3f origin = vec3f::subtract(ray.origin, transform.position);
    origin = vec3f::transform_quat(origin, inv_quat);
    Vec3f direction = vec3f::transform_quat(ray.direction, inv_quat);

    // scale the direction by ray length so the slab fractions are along [0, 1] of the ray (matching the gjk lambda
    // convention in cast_ray_vs_convex)
    direction = vec3f::scale(direction, ray.length);

    const Vec3f half_extents = vec3f::multiply(vec3f::abs(transform.scale), shapes::as<BoxShape>(shape).half_extents);

    // slab test against the centered box [-h, h]; tmin/tmax bound the ray-fraction hit interval
    float tmin = -scalar::INF;
    float tmax = scalar::INF;

    const float o[3] = {vec3f::x(origin), vec3f::y(origin), vec3f::z(origin)};
    const float d[3] = {vec3f::x(direction), vec3f::y(direction), vec3f::z(direction)};
    const float h[3] = {vec3f::x(half_extents), vec3f::y(half_extents), vec3f::z(half_extents)};
    for (int axis = 0; axis < 3; axis++) {
        if (scalar::abs(d[axis]) < 1e-10f) {
            if (o[axis] < -h[axis] || o[axis] > h[axis]) {
                cast_ray::add_miss(collector);
                return;
            }
        } else {
            const float inv = 1.0f / d[axis];
            float t0 = (-h[axis] - o[axis]) * inv;
            float t1 = (h[axis] - o[axis]) * inv;
            if (t0 > t1) {
                const float t = t0;
                t0 = t1;
                t1 = t;
            }
            if (t0 > tmin) tmin = t0;
            if (t1 < tmax) tmax = t1;
            if (tmin > tmax) {
                cast_ray::add_miss(collector);
                return;
            }
        }
    }

    // the box is hit over ray fractions [tmin, tmax]; reject if it lies entirely behind the origin or starts at or
    // past the early out fraction
    if (tmax < 0.0f || tmin >= collector.early_out_fraction) {
        cast_ray::add_miss(collector);
        return;
    }

    CastRayHit hit = cast_ray::create_hit();
    hit.status = CastRayStatus::COLLIDING;
    hit.sub_shape_id = sub_shape_id.value;
    hit.body_id_b = collector.body_id_b;
    bool hit_added = false;

    // front side: tmin < 0 means the origin is inside the box
    if (settings.treat_convex_as_solid || tmin > 0.0f) {
        hit.fraction = scalar::max(0.0f, tmin);
        cast_ray::add_hit(collector, hit);
        hit_added = true;
    }

    // back side: where the ray leaves the box
    if (settings.collide_with_backfaces_convex && tmax < collector.early_out_fraction) {
        hit.fraction = tmax;
        cast_ray::add_hit(collector, hit);
        hit_added = true;
    }

    if (!hit_added) cast_ray::add_miss(collector);
}

/* collide point */

void collide_point_vs_box(CollidePointCollector &collector, const CollidePointSettings &,
                          Vec3f point, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                          const Transform &transform_b) {
    // transform point to box's local space: rotate by the inverse of the box rotation
    const Quatf inv_quat_b = quatf::conjugate(transform_b.quaternion);
    Vec3f local = vec3f::subtract(point, transform_b.position);
    local = vec3f::transform_quat(local, inv_quat_b);

    // apply accumulated scale to half extents
    const Vec3f scaled_half = vec3f::multiply(shapes::as<BoxShape>(shape_b).half_extents, vec3f::abs(transform_b.scale));
    const float scaled_half_x = vec3f::x(scaled_half);
    const float scaled_half_y = vec3f::y(scaled_half);
    const float scaled_half_z = vec3f::z(scaled_half);

    // test if absolute value of each component is within scaled half extents
    if (scalar::abs(vec3f::x(local)) <= scaled_half_x && scalar::abs(vec3f::y(local)) <= scaled_half_y && scalar::abs(vec3f::z(local)) <= scaled_half_z) {
        CollidePointHit hit = collide_point::create_hit();
        hit.sub_shape_id_b = sub_shape_id_b.value;
        hit.body_id_b = collector.body_id_b;
        collide_point::add_hit(collector, hit);
    }
}

}  // namespace box

TUMBLE_NAMESPACE_END
