#include <stdio.h>

#include "tumble/tumble.h"

using namespace tumble;

/* SNIPPET_START: data */
// an ellipsoid, a convex shape tumble does not have, in user slot 1. its struct derives from
// Shape, like the built-ins
constexpr ShapeType SHAPE_ELLIPSOID = ShapeType::USER_1;

struct EllipsoidShape : Shape {
    static constexpr ShapeType TYPE = SHAPE_ELLIPSOID;
    Vec3f radii;
    float density;
    // what it collides as: a hull of points on its surface
    Ref<Shape> hull;
};
/* SNIPPET_END: data */

/* SNIPPET_START: support */
// rays and shape casts see a convex shape through its support, which is the farthest point in a
// direction. for radii r and a local direction d, it is r^2 d / |r d|, per component
Vec3f ellipsoid_support(Support &support, Vec3f direction) {
    const Vec3f local = support::to_local_direction(support, direction);
    const EllipsoidShape &ellipsoid = *static_cast<const EllipsoidShape *>(support.user.data);
    const Vec3f scale = vec3f::abs(support.user.scale);
    const Vec3f radii = vec3f::multiply(ellipsoid.radii, scale);

    const Vec3f stretched = vec3f::multiply(radii, local);
    const float length = vec3f::length(stretched);
    Vec3f point = vec3f::zero();
    if (length > 0.0f) point = vec3f::scale(vec3f::multiply(radii, stretched), 1.0f / length);

    const Vec3f rounded = support::add_radius_along(point, local, support.add_radius);
    return support::to_caller_space(support, rounded);
}

// the shape has no core to round, so its radius is 0
void ellipsoid_set_support(Support &out, const Shape *shape, Vec3f scale) {
    out.get_support = ellipsoid_support;
    out.has_transform = false;
    out.add_radius = 0.0f;
    out.radius = 0.0f;
    out.user.data = shape;
    out.user.scale = scale;
}

// contacts are made between spheres, capsules and polytopes. the ellipsoid collides as its hull
bool ellipsoid_geometry(
        ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch) {
    const Shape *hull = shapes::as<EllipsoidShape>(shape).hull;
    return convex::hull_geometry(out, hull, scale, scratch);
}
/* SNIPPET_END: support */

/* SNIPPET_START: functions */
void ellipsoid_mass_properties(MassProperties &out, const Shape *shape) {
    const EllipsoidShape &ellipsoid = shapes::as<EllipsoidShape>(shape);
    const float a = vec3f::x(ellipsoid.radii);
    const float b = vec3f::y(ellipsoid.radii);
    const float c = vec3f::z(ellipsoid.radii);
    out.mass = 4.0f / 3.0f * scalar::PI * a * b * c * ellipsoid.density;
    const float k = out.mass / 5.0f;
    out.inertia = mat4f::from_scaling(vec3f::make(
        k * (b * b + c * c),
        k * (a * a + c * c),
        k * (a * a + b * b)));
}

// the gradient of x^2/a^2 + y^2/b^2 + z^2/c^2 at the point
void ellipsoid_surface_normal(SurfaceNormalResult &io, const Shape *shape, SubShapeId) {
    const Vec3f radii = shapes::as<EllipsoidShape>(shape).radii;
    const Vec3f gradient = vec3f::divide(io.position, vec3f::multiply(radii, radii));
    const bool at_centre = vec3f::squared_length(gradient) <= 0.0f;
    io.normal = at_centre ? vec3f::axis_y() : vec3f::normalize(gradient);
}

// the surface is curved, so there is no face to build a manifold from. contacts are single points
void ellipsoid_supporting_face(SupportingFaceResult &io, Vec3f, const Shape *, SubShapeId) {
    io.face.num_vertices = 0;
}

int32_t ellipsoid_material(const Shape *shape, SubShapeId) { return shape->material_id; }

float ellipsoid_inner_radius(const Shape *shape) {
    const Vec3f r = shapes::as<EllipsoidShape>(shape).radii;
    return scalar::min(vec3f::x(r), scalar::min(vec3f::y(r), vec3f::z(r)));
}

void ellipsoid_collide_point(
        CollidePointCollector &collector, const CollidePointSettings &, Vec3f point,
        const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    // move the point into the shape's space. it is inside when the scaled coordinates fall within
    // the unit sphere
    const Vec3f offset = vec3f::subtract(point, transform.position);
    const Quatf inverse_rotation = quatf::conjugate(transform.quaternion);
    const Vec3f local = vec3f::transform_quat(offset, inverse_rotation);

    const EllipsoidShape &ellipsoid = shapes::as<EllipsoidShape>(shape);
    const Vec3f scale = vec3f::abs(transform.scale);
    const Vec3f radii = vec3f::multiply(ellipsoid.radii, scale);
    if (vec3f::squared_length(vec3f::divide(local, radii)) > 1.0f) return;

    CollidePointHit hit = collide_point::create_hit();
    hit.sub_shape_id_b = sub_shape_id.value;
    hit.body_id_b = collector.body_id_b;
    collide_point::add_hit(collector, hit);
}

// three rings, one in each axis plane
void ellipsoid_draw(DebugDraw &out, const Shape *shape, const Transform &transform, Color color) {
    const EllipsoidShape &ellipsoid = shapes::as<EllipsoidShape>(shape);
    const Vec3f radii = vec3f::multiply(ellipsoid.radii, transform.scale);
    const Quatf rotation = transform.quaternion;
    const Vec3f centre = transform.position;

    for (int plane = 0; plane < 3; plane++) {
        Vec3f previous = vec3f::zero();
        for (int i = 0; i <= 24; i++) {
            const float angle = 2.0f * scalar::PI * (float)i / 24.0f;
            const float u = scalar::cos(angle);
            const float v = scalar::sin(angle);

            Vec3f ring;
            if (plane == 0) ring = vec3f::make(u, v, 0.0f);
            if (plane == 1) ring = vec3f::make(u, 0.0f, v);
            if (plane == 2) ring = vec3f::make(0.0f, u, v);

            const Vec3f offset = vec3f::transform_quat(vec3f::multiply(ring, radii), rotation);
            const Vec3f point = vec3f::add(centre, offset);
            if (i > 0) debug::line(out, previous, point, color);
            previous = point;
        }
    }
}
/* SNIPPET_END: functions */

/* SNIPPET_START: def */
/** frees a shape of the type when the last Ref to it lets go */
void destroy_ellipsoid(Shape *shape) {
    shapes::as<EllipsoidShape>(shape).hull = nullptr;
    shapes::release<EllipsoidShape>(shape);
}

ShapeDef ellipsoid_def() {
    ShapeDef def = {};
    def.type = SHAPE_ELLIPSOID;
    def.destroy = destroy_ellipsoid;
    def.set_support = ellipsoid_set_support;
    def.get_convex_geometry = ellipsoid_geometry;
    def.compute_mass_properties = ellipsoid_mass_properties;
    def.get_surface_normal = ellipsoid_surface_normal;
    def.get_supporting_face = ellipsoid_supporting_face;
    def.get_material = ellipsoid_material;
    def.get_inner_radius = ellipsoid_inner_radius;
    // rays against a convex type use its support
    def.cast_ray = convex::cast_ray_vs_convex;
    def.collide_point = ellipsoid_collide_point;
    def.draw = ellipsoid_draw;
    // define_shape fills in the defaults for anything the def leaves out
    return shapes::define_shape(def);
}

/** a shape of the type: its own fields, and the bounds, centre of mass and volume of every shape */
Shape *create_ellipsoid(Vec3f radii, float density) {
    EllipsoidShape *shape = shapes::allocate<EllipsoidShape>();
    if (shape == nullptr) return nullptr;
    shape->radii = radii;
    shape->density = density;
    // 8 rings of 12 points and the two poles
    Vec3f points[98];
    uint32_t count = 0;
    points[count++] = vec3f::make(0.0f, vec3f::y(radii), 0.0f);
    points[count++] = vec3f::make(0.0f, -vec3f::y(radii), 0.0f);
    for (int ring = 1; ring <= 8; ring++) {
        const float polar = scalar::PI * (float)ring / 9.0f;
        for (int i = 0; i < 12; i++) {
            const float azimuth = 2.0f * scalar::PI * (float)i / 12.0f;
            const float ring_radius = scalar::sin(polar);
            const Vec3f unit = vec3f::make(ring_radius * scalar::cos(azimuth), scalar::cos(polar),
                                           ring_radius * scalar::sin(azimuth));
            points[count++] = vec3f::multiply(unit, radii);
        }
    }
    shape->hull = convex_hull::create({.positions = points, .num_positions = count});
    shape->aabb = aabox::make(vec3f::negate(radii), radii);
    shape->center_of_mass = vec3f::zero();
    shape->volume = 4.0f / 3.0f * scalar::PI * vec3f::x(radii) * vec3f::y(radii) * vec3f::z(radii);
    shape->material_id = -1;
    return shape;
}
/* SNIPPET_END: def */

int main() {
    /* SNIPPET_START: register */
    // register the type next to the built-ins. it then collides with every convex type, mesh and
    // plane, in compounds and inside wrappers. a pair function of your own, set afterwards
    // with shapes::set_pair_fn, replaces the generic one for a pair of types
    const ShapeDef def = ellipsoid_def();
    dispatch::init(&def, 1);
    /* SNIPPET_END: register */

    WorldSettings settings = world_settings::create();
    const uint32_t moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    const uint32_t not_moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, moving, moving);
    world_settings::enable_collision(settings, moving, not_moving);
    World *world = world::create(settings);
    Ref<Shape> ground_shape = box::create({.half_extents = vec3f::make(20.0f, 0.5f, 20.0f)});
    rigid_body::create(*world, {
        .shape = ground_shape,
        .object_layer = not_moving,
        .motion_type = MotionType::STATIC,
        .position = vec3f::make(0.0f, -0.5f, 0.0f),
    });

    /* SNIPPET_START: use */
    // an egg, 0.3 m wide and 0.5 m tall, dropped on its side. it rolls to rest on its long axis
    Ref<Shape> egg_shape = create_ellipsoid(vec3f::make(0.3f, 0.5f, 0.3f), 1000.0f);
    BodyId body = rigid_body::create(*world, {
        .shape = egg_shape,
        .object_layer = moving,
        .motion_type = MotionType::DYNAMIC,
        .position = vec3f::make(0.0f, 2.0f, 0.0f),
        .quaternion = quatf::make(0.0f, 0.0f, 0.38268343f, 0.92387953f),
    });
    for (int i = 0; i < 300; i++) world::step(*world, 1.0f / 60.0f);
    printf("the egg rests at y %.2f\n", vec3f::y(rigid_body::get_position(*world, body)));
    /* SNIPPET_END: use */
    /* HIDE_START */
    // lying on its side, its centre a short radius up (less the penetration slop); its tip no longer up
    const Vec3f egg_position = rigid_body::get_position(*world, body);
    if (vec3f::y(egg_position) < 0.26f || vec3f::y(egg_position) > 0.32f) return 1;
    // a point inside it is found by a query, and it draws its rings
    Filter filter = filter::create(world->settings.layers);
    CollidePointCollector inside = collide_point::create_collector(CollectorKind::ALL);
    query::collide_point(*world, inside, collide_point::default_settings(), egg_position, filter);
    const bool found = inside.hits.length == 1 && inside.hits[0].body_id_b == body;
    DebugDraw buffers;
    debug::body(buffers, *world, body, {});
    const bool drawn = buffers.line_count == 72;
    if (!found || !drawn) return 1;
    /* HIDE_END */

    world::destroy(world);
    egg_shape = nullptr;
    ground_shape = nullptr;
    return 0;
}
