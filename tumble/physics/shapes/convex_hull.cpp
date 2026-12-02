#include "tumble/physics/shapes/convex_hull.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/plane3f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec4f.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/util/alloc.h"
#include "tumble/util/assert.h"
#include "tumble/util/mem.h"
#include "tumble/util/object.h"

TUMBLE_NAMESPACE_BEGIN

namespace convex_hull {


namespace {

/** what create works in, freed with it */
struct CreateScratch {
    collections::Array<int32_t> vertex_map;
    collections::Array<collections::Array<uint32_t>> neighbor_sets;
};

}  // namespace

/** why the hull was not made, told to the caller */
static bool refuse(ConvexHullShape::BuildResult *out_result, ConvexHullShape::BuildResult result) {
    if (out_result != nullptr) *out_result = result;
    return false;
}

static bool contains(const collections::Array<uint32_t> &values, uint32_t value) {
    for (uint32_t i = 0; i < values.length; i++) {
        if (values.data[i] == value) return true;
    }
    return false;
}

/** the hull of the settings' points into `data`; false, with the reason, when they make none */
static bool build(ConvexHullShape::Data &data, const ConvexHullShapeSettings &settings, ConvexHullShape::BuildResult *out_result) {
    const float hull_tolerance = settings.hull_tolerance;

    CreateScratch scratch;

    const uint32_t num_input_points = settings.num_positions;
    const Vec3f *input_points = settings.positions;

    // build convex hull
    ConvexHullBuilder builder = convex_hull_builder::create(input_points, num_input_points);
    const ConvexHullBuilder::Result init_result = convex_hull_builder::initialize(builder, MAX_POINTS_IN_HULL, hull_tolerance);

    if (init_result != ConvexHullBuilder::Result::SUCCESS && init_result != ConvexHullBuilder::Result::MAX_VERTICES_REACHED) {
        return refuse(out_result, (ConvexHullShape::BuildResult)init_result);
    }

    // check the consistency of the resulting hull if we fully built it
    if (init_result == ConvexHullBuilder::Result::SUCCESS) {
        ConvexHullBuilder::MaxError max_error;
        convex_hull_builder::determine_max_error(max_error, builder);
        // coplanar distance could be bigger than the allowed tolerance if the points are far apart
        if (max_error.max_error > 4.0f * scalar::max(max_error.coplanar_distance, hull_tolerance)) {
            return refuse(out_result, ConvexHullShape::BuildResult::HULL_ERROR_TOO_LARGE);
        }
    }

    // get center of mass and volume
    Vec3f center_of_mass;
    float volume;
    convex_hull_builder::get_center_of_mass_and_volume(builder, center_of_mass, volume);

    // calculate covariance matrix for inertia tensor
    // canonical covariance matrix for unit tetrahedron
    // see: http://number-none.com/blow/inertia/deriving_i.html
    // clang-format off
    const Mat4f covariance_canonical = mat4f::make_columns(
        vec4f::make(1.0f / 60.0f , 1.0f / 120.0f, 1.0f / 120.0f, 0.0f),
        vec4f::make(1.0f / 120.0f, 1.0f / 60.0f , 1.0f / 120.0f, 0.0f),
        vec4f::make(1.0f / 120.0f, 1.0f / 120.0f, 1.0f / 60.0f , 0.0f),
        vec4f::make(0.0f,          0.0f,          0.0f,          1.0f));
    // clang-format on
    Mat4f covariance_matrix = mat4f::zero();

    const collections::Array<int32_t> &faces = builder.faces;
    const collections::Array<ConvexHullBuilder::Edge> &edges = builder.edge_pool;
    Mat4f covariance_temp, covariance_transposed, covariance_result;
    for (uint32_t fi = 0; fi < faces.length; fi++) {
        const int32_t first_edge = builder.face_pool[faces[fi]].first_edge;

        // fourth point of tetrahedron is at center of mass
        // subtract center of mass from other points to get tetrahedron with one vertex at origin
        int32_t edge = first_edge;
        const Vec3f tetrahedron_vertex1 = vec3f::subtract(input_points[edges[edge].start_idx], center_of_mass);
        Vec3f tetrahedron_vertex2, tetrahedron_vertex3;

        // get second point
        edge = edges[edge].next_edge;
        tetrahedron_vertex2 = vec3f::subtract(input_points[edges[edge].start_idx], center_of_mass);

        // loop over triangle fan
        for (edge = edges[edge].next_edge; edge != first_edge; edge = edges[edge].next_edge) {
            tetrahedron_vertex3 = vec3f::subtract(input_points[edges[edge].start_idx], center_of_mass);
            const Vec3f v1 = tetrahedron_vertex1;
            const Vec3f v2 = tetrahedron_vertex2;
            const Vec3f v3 = tetrahedron_vertex3;

            // affine transform that transforms unit tetrahedron to this tetrahedron
            const Mat4f a = mat4f::make_columns(vec4f::make(vec3f::x(v1), vec3f::y(v1), vec3f::z(v1), 0.0f), vec4f::make(vec3f::x(v2), vec3f::y(v2), vec3f::z(v2), 0.0f),
                                                vec4f::make(vec3f::x(v3), vec3f::y(v3), vec3f::z(v3), 0.0f), vec4f::make(0.0f, 0.0f, 0.0f, 1.0f));

            // calculate determinant (3x3 part)
            const float det_a = vec3f::x(v1) * (vec3f::y(v2) * vec3f::z(v3) - vec3f::z(v2) * vec3f::y(v3)) - vec3f::y(v1) * (vec3f::x(v2) * vec3f::z(v3) - vec3f::z(v2) * vec3f::x(v3)) + vec3f::z(v1) * (vec3f::x(v2) * vec3f::y(v3) - vec3f::y(v2) * vec3f::x(v3));

            // calculate covariance matrix for this tetrahedron: det_a * (a * covariance_canonical * a^T)
            covariance_temp = mat4f::multiply(a, covariance_canonical);
            covariance_transposed = mat4f::transpose(a);
            covariance_result = mat4f::multiply(covariance_temp, covariance_transposed);
            covariance_result = mat4f::multiply_scalar(covariance_result, det_a);

            // add to total covariance matrix
            covariance_matrix = mat4f::add(covariance_matrix, covariance_result);

            // prepare for next triangle
            tetrahedron_vertex2 = tetrahedron_vertex3;
        }
    }

    // calculate inertia matrix: I = identity * trace(C) - C
    const float trace = v4f::lane<0>(covariance_matrix.c[0]) + v4f::lane<1>(covariance_matrix.c[1]) + v4f::lane<2>(covariance_matrix.c[2]);
    data.inertia = mat4f::subtract(mat4f::multiply_scalar(mat4f::identity(), trace), covariance_matrix);

    // convert polygons from the builder into the shape's flat vertex arrays
    uint32_t total_face_vertices = 0;
    for (uint32_t fi = 0; fi < faces.length; fi++) {
        const int32_t first_edge = builder.face_pool[faces[fi]].first_edge;
        int32_t edge = first_edge;
        do {
            total_face_vertices++;
            edge = edges[edge].next_edge;
        } while (edge != first_edge);
    }
    // a vertex appears on at least one face, so the face vertex count bounds the point count
    const uint32_t max_points = total_face_vertices < num_input_points ? total_face_vertices : num_input_points;
    scratch.vertex_map.reserve(num_input_points);
    data.points.reserve(max_points);
    data.faces.reserve(faces.length);
    data.planes.reserve(faces.length);
    data.vertex_indices.reserve(total_face_vertices);
    for (uint32_t i = 0; i < num_input_points; i++) scratch.vertex_map.push(-1);

    AABox local_bounds = aabox::empty();
    uint32_t num_points = 0;

    for (uint32_t fi = 0; fi < faces.length; fi++) {
        const ConvexHullBuilder::Face &builder_face = builder.face_pool[faces[fi]];
        const uint32_t first_vertex = data.vertex_indices.length;
        uint32_t num_vertices = 0;

        // loop over vertices in face
        int32_t edge = builder_face.first_edge;
        do {
            const int32_t original_idx = edges[edge].start_idx;
            int32_t new_idx = scratch.vertex_map[(uint32_t)original_idx];

            if (new_idx == -1) {
                // store point in original shape space (not relative to center of mass)
                const Vec3f src = input_points[original_idx];

                // update local bounds
                local_bounds = aabox::expand_by_point(local_bounds, src);

                new_idx = (int32_t)num_points++;
                data.points.push(src);
                scratch.vertex_map[(uint32_t)original_idx] = new_idx;
            }

            // append to vertex list
            data.vertex_indices.push((uint32_t)new_idx);
            num_vertices++;

            edge = edges[edge].next_edge;
        } while (edge != builder_face.first_edge);

        // add face
        data.faces.push({first_vertex, num_vertices});

        // add plane
        // plane equation: normal . (x - centroid) = 0  =>  normal . x = normal . centroid
        // standard form: normal . x + constant = 0  =>  constant = -normal . centroid
        const Vec3f normal = vec3f::normalize(builder_face.normal);
        data.planes.push(plane3f::make(normal, -vec3f::dot(normal, builder_face.centroid)));
    }

    // validate number of points
    if (num_points > (uint32_t)MAX_POINTS_IN_HULL) return refuse(out_result, ConvexHullShape::BuildResult::TOO_MANY_POINTS);

    const ConvexHullShape::Face *hull_faces = data.faces.data;
    const uint32_t num_faces = data.faces.length;
    const Plane *planes = data.planes.data;
    const uint32_t *vertex_indices = data.vertex_indices.data;
    const Vec3f *points = data.points.data;
    support::compute_vertex_blocks(data.point_blocks, num_points, points);

    // bake the vertex 1-ring adjacency (csr) for support hill climbing. one table serves every scale
    // path (affine transforms preserve hull vertex adjacency)
    const ConvexHullShape::BakeSupportAdjacency bake = settings.bake_support_adjacency;
    const bool bake_adjacency = bake == ConvexHullShape::BakeSupportAdjacency::AUTO ? num_points > SUPPORT_HILL_CLIMB_MIN_POINTS
                                                                    : bake == ConvexHullShape::BakeSupportAdjacency::ALWAYS;
    if (bake_adjacency) {
        // walk every face's consecutive vertex pairs (each polygon edge, both directions); dedup per vertex
        scratch.neighbor_sets.resize(num_points);
        collections::Array<collections::Array<uint32_t>> &neighbor_sets = scratch.neighbor_sets;

        for (uint32_t f = 0; f < num_faces; f++) {
            const uint32_t first = hull_faces[f].first_vertex;
            const uint32_t count = hull_faces[f].num_vertices;
            for (uint32_t v = 0; v < count; v++) {
                const uint32_t a = vertex_indices[first + v];
                const uint32_t b = vertex_indices[first + (v + 1) % count];
                if (!contains(neighbor_sets[a], b)) neighbor_sets[a].push(b);
                if (!contains(neighbor_sets[b], a)) neighbor_sets[b].push(a);
            }
        }

        uint32_t total_neighbors = 0;
        for (uint32_t p = 0; p < num_points; p++) total_neighbors += neighbor_sets[p].length;
        data.point_neighbors_start.reserve(num_points + 1);
        data.point_neighbors.reserve(total_neighbors);
        data.point_neighbors_start.push(0);
        for (uint32_t p = 0; p < num_points; p++) {
            for (uint32_t i = 0; i < neighbor_sets[p].length; i++) data.point_neighbors.push(neighbor_sets[p].data[i]);
            data.point_neighbors_start.push(data.point_neighbors.length);
        }
    }

    data.aabb = local_bounds;
    data.center_of_mass = center_of_mass;
    data.volume = volume;

    collections::Array<Float3> polytope_points;
    polytope_points.resize(num_points);
    for (uint32_t i = 0; i < num_points; i++) vec3f::store(polytope_points[i], points[i]);
    collections::Array<Float4> polytope_planes;
    collections::Array<uint32_t> face_counts;
    polytope_planes.resize(num_faces);
    face_counts.resize(num_faces);
    for (uint32_t f = 0; f < num_faces; f++) {
        const Vec3f n = plane3f::normal(planes[f]);
        polytope_planes[f] = {vec3f::x(n), vec3f::y(n), vec3f::z(n), -plane3f::constant(planes[f])};
        face_counts[f] = hull_faces[f].num_vertices;
    }
    Float3 polytope_center;
    vec3f::store(polytope_center, center_of_mass);
    if (!polytope::create(data.polytope, polytope_points.data, num_points, face_counts.data, vertex_indices, num_faces, polytope_planes.data,
                          polytope_center)) {
        return refuse(out_result, ConvexHullShape::BuildResult::NOT_A_POLYTOPE);
    }

    if (out_result != nullptr) *out_result = ConvexHullShape::BuildResult::SUCCESS;
    return true;
}

static float calculate_inner_radius(const Shape *shape) {
    const ConvexHullShape::Data &data = *shapes::as<ConvexHullShape>(shape).data;

    // calculate the inner radius by getting the minimum distance from the center of mass to the planes of the hull
    // (the planes are in input space, not relative to the center of mass)
    const Vec3f center_of_mass = shape->center_of_mass;
    float inner_radius = scalar::FLOAT_MAX;
    for (uint32_t i = 0; i < data.planes.length; i++) inner_radius = scalar::min(inner_radius, -plane3f::distance_to_point(data.planes[i], center_of_mass));
    // clamp against zero for numerical stability (flat convex hulls may have round-off issues)
    return scalar::max(0.0f, inner_radius);
}

Shape *create(const ConvexHullShapeSettings &settings, ConvexHullShape::BuildResult *out_result) {
    ConvexHullShape::Data built = {};
    if (!build(built, settings, out_result)) return nullptr;
    ConvexHullShape *shape = shapes::allocate<ConvexHullShape>();
    ConvexHullShape::Data *data = util::create<ConvexHullShape::Data>();
    *data = util::move(built);
    shape->data = data;
    shape->density = settings.density;
    shape->material_id = settings.material_id;
    shape->aabb = data->aabb;
    shape->center_of_mass = data->center_of_mass;
    shape->volume = data->volume;
    shape->inner_radius = data->polytope.inner_radius;
    return shape;
}

static void destroy(Shape *shape) {
    polytope::destroy(shapes::as<ConvexHullShape>(shape).data->polytope);
    util::destroy(shapes::as<ConvexHullShape>(shape).data);
    shapes::release<ConvexHullShape>(shape);
}

void update(Shape *shape) {
    const ConvexHullShape::Data &data = *shapes::as<ConvexHullShape>(shape).data;
    AABox bounds = aabox::empty();
    for (uint32_t p = 0; p < data.points.length; p++) bounds = aabox::expand_by_point(bounds, data.points[p]);
    shape->aabb = bounds;
    shapes::as<ConvexHullShape>(shape).inner_radius = calculate_inner_radius(shape);
}

void compute_mass_properties(MassProperties &out, const Shape *shape) {
    const ConvexHullShape::Data &data = *shapes::as<ConvexHullShape>(shape).data;

    // mass = volume * density
    out.mass = shape->volume * shapes::as<ConvexHullShape>(shape).density;

    // scale inertia tensor by density
    out.inertia = mat4f::multiply_scalar(data.inertia, shapes::as<ConvexHullShape>(shape).density);
}

void get_surface_normal(SurfaceNormalResult &io, const Shape *shape, SubShapeId sub_shape_id) {
    TUMBLE_ASSERT(sub_shape::is_empty(sub_shape_id));
    (void)sub_shape_id;
    const ConvexHullShape::Data &data = *shapes::as<ConvexHullShape>(shape).data;

    // find the plane with the smallest absolute signed distance to the surface point
    io.normal = plane3f::normal(data.planes[0]);
    float best_dist = scalar::abs(plane3f::distance_to_point(data.planes[0], io.position));

    for (uint32_t i = 1; i < data.planes.length; i++) {
        const float dist = scalar::abs(plane3f::distance_to_point(data.planes[i], io.position));
        if (dist < best_dist) {
            best_dist = dist;
            io.normal = plane3f::normal(data.planes[i]);
        }
    }
}

void get_supporting_face(SupportingFaceResult &io, Vec3f direction, const Shape *shape, SubShapeId) {
    const ConvexHullShape::Data &data = *shapes::as<ConvexHullShape>(shape).data;
    SupportingFace &face = io.face;
    const Vec3f scale = io.scale;

    const Plane *planes = data.planes.data;
    const uint32_t num_planes = data.planes.length;
    uint32_t best_face_idx = 0;

    if (vec3f::x(scale) == vec3f::y(scale) && vec3f::y(scale) == vec3f::z(scale)) {
        // uniform scale: |inv_scale . normal| is one constant across all planes (normals are unit at
        // build), so normalization cannot change the argmin; no per-plane sqrt. mirrored (negative)
        // scale flips every dot equally, folded into the sign.
        const float dx = vec3f::x(direction), dy = vec3f::y(direction), dz = vec3f::z(direction);
        const float sign = vec3f::x(scale) < 0.0f ? -1.0f : 1.0f;
        const Vec3f n0 = plane3f::normal(planes[0]);
        float best_dot = sign * (vec3f::x(n0) * dx + vec3f::y(n0) * dy + vec3f::z(n0) * dz);
        for (uint32_t i = 1; i < num_planes; i++) {
            const Vec3f n = plane3f::normal(planes[i]);
            const float dot = sign * (vec3f::x(n) * dx + vec3f::y(n) * dy + vec3f::z(n) * dz);
            if (dot < best_dot) {
                best_dot = dot;
                best_face_idx = i;
            }
        }
    } else {
        // non-uniform scale: normals transform by (M^-1)^T = 1/scale for a diagonal scale matrix
        const Vec3f inv_scale = vec3f::make(1.0f / vec3f::x(scale), 1.0f / vec3f::y(scale), 1.0f / vec3f::z(scale));

        // transform first plane normal and find initial best
        Vec3f plane_normal = vec3f::multiply(inv_scale, plane3f::normal(planes[0]));
        const float plane0_normal_length = vec3f::length(plane_normal);
        float best_dot = vec3f::dot(plane_normal, direction) / plane0_normal_length;

        // find face with smallest (most negative) dot product
        for (uint32_t i = 1; i < num_planes; i++) {
            plane_normal = vec3f::multiply(inv_scale, plane3f::normal(planes[i]));
            const float plane_normal_length = vec3f::length(plane_normal);
            const float dot = vec3f::dot(plane_normal, direction) / plane_normal_length;

            if (dot < best_dot) {
                best_dot = dot;
                best_face_idx = i;
            }
        }
    }

    // get vertices of best face
    const ConvexHullShape::Face &best_face = data.faces[best_face_idx];
    const uint32_t first_vtx_idx = best_face.first_vertex;
    const int32_t num_vertices = (int32_t)best_face.num_vertices;

    // downsampled so contact clipping cannot overflow; every nth vertex, not the ones that matter most
    const int32_t max_vertices_to_return = (int32_t)(MAX_FACE_VERTICES / 2);
    const int32_t delta_vtx = (num_vertices + max_vertices_to_return - 1) / max_vertices_to_return;

    // check if scale inverts winding (negative determinant)
    const bool inside_out = face::is_scale_inside_out(scale);

    face.num_vertices = 0;
    const uint32_t *vertex_indices = data.vertex_indices.data;
    const Vec3f *points = data.points.data;

    if (inside_out) {
        // flip winding of supporting face
        for (int32_t i = num_vertices - 1; i >= 0; i -= delta_vtx) face.vertices[face.num_vertices++] = points[vertex_indices[first_vtx_idx + (uint32_t)i]];
    } else {
        // normal winding of supporting face
        for (int32_t i = 0; i < num_vertices; i += delta_vtx) face.vertices[face.num_vertices++] = points[vertex_indices[first_vtx_idx + (uint32_t)i]];
    }

    face::transform_with_mat4_scale(face, io.transform, scale);
}

float get_inner_radius(const Shape *shape) { return shapes::as<ConvexHullShape>(shape).inner_radius; }

void set_support(Support &out, const Shape *shape, Vec3f scale) {
    const ConvexHullShape::Data &data = *shapes::as<ConvexHullShape>(shape).data;
    out.get_support = support::hull_support;
    out.has_transform = false;
    out.add_radius = 0.0f;
    out.radius = 0.0f;

    auto &hull = out.hull;
    hull.vertex_count = data.points.length;

    // borrow the shape's csr adjacency (empty means not baked: brute scan), valid for every scale path (affine
    // transforms preserve hull vertex adjacency). reset the warm-start hint so this pair-fill starts cold (first
    // evaluation brute-seeds it).
    hull.neighbors_start = data.point_neighbors_start.length > 0 ? data.point_neighbors_start.data : nullptr;
    hull.neighbors = data.point_neighbors.data;
    hull.last_vertex = -1;

    // uniform positive scale (identity is just s = 1): borrow the shape-owned vertex arrays and scale the
    // winning support point in the evaluator; exact, and no per-pair bake. non-uniform / mirrored scale:
    // fall back to baking scaled vertices into scratch per pair (slow path).
    const bool uniform = vec3f::x(scale) == vec3f::y(scale) && vec3f::y(scale) == vec3f::z(scale) && vec3f::x(scale) > 0.0f;

    if (uniform) {
        const float s = vec3f::x(scale);
        hull.output_scale = s;
        hull.vertices = data.points.data;
        hull.vertex_blocks = data.point_blocks.data;
        return;
    }

    // slow path: non-uniform / mirrored scale bakes per-pair vertices into scratch
    hull.output_scale = 1.0f;
    hull.vertex_blocks = nullptr;
    TUMBLE_ASSERT(data.points.length <= support::MAX_HULL_POINTS);

    for (uint32_t i = 0; i < data.points.length; i++) hull.scratch[i] = vec3f::multiply(data.points[i], scale);
    hull.vertices = hull.scratch;
}

ShapeDef def() {
    ShapeDef shape_def = {};
    shape_def.type = ShapeType::CONVEX_HULL;
    shape_def.destroy = destroy;
    shape_def.set_support = set_support;
    shape_def.get_convex_geometry = convex::hull_geometry;
    shape_def.compute_mass_properties = compute_mass_properties;
    shape_def.get_surface_normal = get_surface_normal;
    shape_def.get_supporting_face = get_supporting_face;
    shape_def.get_material = convex::get_convex_material;
    shape_def.get_inner_radius = get_inner_radius;
    shape_def.cast_ray = convex::cast_ray_vs_convex;
    shape_def.collide_point = convex::collide_point_vs_convex;
    return shapes::define_shape(shape_def);
}

}  // namespace convex_hull

TUMBLE_NAMESPACE_END
