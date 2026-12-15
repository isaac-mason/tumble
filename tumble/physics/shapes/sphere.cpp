#include "tumble/physics/shapes/sphere.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/shapes/convex.h"

TUMBLE_NAMESPACE_BEGIN

namespace sphere {

Shape *create(const SphereShapeSettings &settings) {
    SphereShape *shape = shapes::allocate<SphereShape>();
    shape->radius = settings.radius;
    shape->density = settings.density;
    shape->material_id = settings.material_id;
    // always at origin
    shape->center_of_mass = vec3f::zero();
    update(shape);
    return shape;
}

static void destroy(Shape *shape) {
    shapes::release<SphereShape>(shape);
}

float compute_sphere_volume(float radius) {
    // V = (4/3) * pi * r^3
    return (4.0f / 3.0f) * scalar::PI * radius * radius * radius;
}

AABox compute_sphere_local_bounds(float radius) { return aabox::make(vec3f::splat(-radius), vec3f::splat(radius)); }

void update(Shape *shape) {
    shape->aabb = compute_sphere_local_bounds(shapes::as<SphereShape>(shape).radius);
    shape->volume = compute_sphere_volume(shapes::as<SphereShape>(shape).radius);
}

void set_support(Support &out, const Shape *shape, Vec3f scale) {
    const float abs_scale = scalar::abs(vec3f::x(scale));  // uniform scale only
    out.get_support = support::sphere_support;
    out.has_transform = false;
    out.add_radius = 0.0f;
    out.radius = shapes::as<SphereShape>(shape).radius * abs_scale;
}

void compute_mass_properties(MassProperties &out, const Shape *shape) {
    const float radius = shapes::as<SphereShape>(shape).radius;
    const float r2 = radius * radius;
    out.mass = (4.0f / 3.0f) * scalar::PI * radius * r2 * shapes::as<SphereShape>(shape).density;

    // I = (2/5) * m * r^2
    const float inertia = (2.0f / 5.0f) * out.mass * r2;
    out.inertia = mat4f::from_scaling(vec3f::splat(inertia));
}

void get_surface_normal(SurfaceNormalResult &io, const Shape *, SubShapeId) {
    const float len = vec3f::length(io.position);

    if (len != 0.0f) {
        io.normal = vec3f::divide(io.position, vec3f::splat(len));
        return;
    }

    // fallback to y axis if position is at origin
    io.normal = vec3f::make(0.0f, 1.0f, 0.0f);
}

void get_supporting_face(SupportingFaceResult &io, Vec3f, const Shape *, SubShapeId) {
    // sphere has no supporting face (single point)
    io.face.num_vertices = 0;
}

float get_inner_radius(const Shape *shape) { return shapes::as<SphereShape>(shape).radius; }

ShapeDef def() {
    ShapeDef shape_def = {};
    shape_def.type = ShapeType::SPHERE;
    shape_def.destroy = destroy;
    shape_def.set_support = set_support;
    shape_def.get_convex_geometry = convex::sphere_geometry;
    shape_def.compute_mass_properties = compute_mass_properties;
    shape_def.get_surface_normal = get_surface_normal;
    shape_def.get_supporting_face = get_supporting_face;
    shape_def.get_material = convex::get_convex_material;
    shape_def.get_inner_radius = get_inner_radius;
    shape_def.cast_ray = convex::cast_ray_vs_convex;
    shape_def.collide_point = collide_point_vs_sphere;
    return shapes::define_shape(shape_def);
}

/* collide point */

void collide_point_vs_sphere(CollidePointCollector &collector, const CollidePointSettings &,
                             Vec3f point, const Shape *shape_b, const SubShapeIdBuilder &sub_shape_id_b,
                             const Transform &transform_b) {
    // transform point to sphere's local space
    const Vec3f local = vec3f::subtract(point, transform_b.position);

    // apply accumulated scale to radius (uniform scale, using x component)
    const float radius = shapes::as<SphereShape>(shape_b).radius * scalar::abs(vec3f::x(transform_b.scale));

    // sphere is centered at origin in local space, test distance squared
    if (vec3f::squared_length(local) <= radius * radius) {
        CollidePointHit hit = collide_point::create_hit();
        hit.sub_shape_id_b = sub_shape_id_b.value;
        hit.body_id_b = collector.body_id_b;
        collide_point::add_hit(collector, hit);
    }
}

/* collide shape */


}  // namespace sphere

TUMBLE_NAMESPACE_END
