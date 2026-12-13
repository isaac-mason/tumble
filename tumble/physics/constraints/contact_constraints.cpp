#include "tumble/physics/constraints/contact_constraints.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/motion_type.h"
#include "tumble/physics/constraints/combine_material.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/physics/manifold/persistent_manifold.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace contact_constraints {


ContactConstraints create() {
    ContactConstraints contact_constraints = {};
    return contact_constraints;
}

/** the side's material, null when the table holds none for the id */
static const WorldMaterial *material_of(const ContactConstraints &contact_constraints, int32_t material_id) {
    if (material_id < 0 || (uint32_t)material_id >= contact_constraints.materials.length) return nullptr;
    return &contact_constraints.materials.data[material_id];
}

void combine_materials(ContactSettings &io_settings, const ContactConstraints &contact_constraints, const RigidBody &body_a,
                       int32_t material_id_a, const RigidBody &body_b, int32_t material_id_b) {
    const WorldMaterial *material_a = material_of(contact_constraints, material_id_a);
    const WorldMaterial *material_b = material_of(contact_constraints, material_id_b);
    io_settings.combined_friction = combine_material::combine(material_a != nullptr ? material_a->friction : body_a.friction,
                                                              material_b != nullptr ? material_b->friction : body_b.friction,
                                                              body_a.friction_combine_mode, body_b.friction_combine_mode);
    io_settings.combined_restitution = combine_material::combine(material_a != nullptr ? material_a->restitution : body_a.restitution,
                                                                 material_b != nullptr ? material_b->restitution : body_b.restitution,
                                                                 body_a.restitution_combine_mode, body_b.restitution_combine_mode);
}

static ContactSettings make_contact_settings(const ContactConstraints &contact_constraints, const RigidBody &body_a, int32_t material_id_a,
                                             const RigidBody &body_b, int32_t material_id_b) {
    ContactSettings settings = {};
    combine_materials(settings, contact_constraints, body_a, material_id_a, body_b, material_id_b);
    settings.is_sensor = body_a.sensor || body_b.sensor;
    return settings;
}

/** one of the bodies must be dynamic and keep its mass under the settings to be able to create a contact constraint */
static bool has_dynamic_mass(const RigidBody &body_a, const RigidBody &body_b, const ContactSettings &settings) {
    return (body_a.motion_type == MotionType::DYNAMIC && settings.inv_mass_scale_1 != 0.0f) ||
           (body_b.motion_type == MotionType::DYNAMIC && settings.inv_mass_scale_2 != 0.0f);
}

/**
 * calculate friction bias with surface velocity support, for conveyor belts, rotating platforms etc: the surface
 * velocity at r_a (relative linear + relative angular x r_a) projected onto the tangent
 */
static float calculate_friction_bias(const ContactSettings &settings, Vec3f r_a, Vec3f tangent) {
    const Vec3f surface_velocity =
        vec3f::add(settings.relative_linear_surface_velocity, vec3f::cross(settings.relative_angular_surface_velocity, r_a));
    return vec3f::dot(tangent, surface_velocity);
}

/** the row's combined materials and the bodies' inverse masses and inertia scales after the contact's scales */
static void set_row_settings(ContactRow &row, const Bodies &bodies, const RigidBody &body_a, const RigidBody &body_b, const ContactSettings &settings) {
    row.static_body = body_a.motion_type == MotionType::STATIC ? StaticBody::A : body_b.motion_type == MotionType::STATIC ? StaticBody::B : StaticBody::NONE;
    row.friction = settings.combined_friction;
    row.restitution = settings.combined_restitution;
    row.inv_mass_a = body_a.motion_type == MotionType::DYNAMIC ? bodies::sim(bodies, body_a).motion.inv_mass * settings.inv_mass_scale_1 : 0.0f;
    row.inv_mass_b = body_b.motion_type == MotionType::DYNAMIC ? bodies::sim(bodies, body_b).motion.inv_mass * settings.inv_mass_scale_2 : 0.0f;
    row.inv_inertia_scale_a = settings.inv_inertia_scale_1;
    row.inv_inertia_scale_b = settings.inv_inertia_scale_2;
}

static Vec3f tangent_1_of(Vec3f normal) { return vec3f::normalized_perpendicular(normal); }

/**
 * the manifold's friction from the given impulses, zero without friction, and the row's surface velocities: the relative
 * surface velocity at a's friction point (the mean of a's points, `r_as` each relative to a's centre of mass) along each
 * tangent, and about the normal with more than one point
 */
static void set_friction(Manifold &manifold, ContactRow &row, const ContactSettings &settings, const Vec3f *r_as) {
    const uint32_t num_points = manifold.point_count;
    row.surface_velocity_1 = row.surface_velocity_2 = row.surface_twist = 0.0f;
    if (settings.combined_friction <= 0.0f || num_points == 0) {
        manifold.friction_impulse_1 = manifold.friction_impulse_2 = manifold.twist_impulse = 0.0f;
        return;
    }
    if (num_points == 1) manifold.twist_impulse = 0.0f;
    const bool still_surface = vec3f::exact_equals(settings.relative_linear_surface_velocity, vec3f::zero()) &&
                               vec3f::exact_equals(settings.relative_angular_surface_velocity, vec3f::zero());
    if (still_surface) return;
    Vec3f friction_point_a = r_as[0];
    for (uint32_t i = 1; i < num_points; i++) friction_point_a = vec3f::add(friction_point_a, r_as[i]);
    friction_point_a = vec3f::divide(friction_point_a, vec3f::splat((float)num_points));
    const Vec3f normal = vec3f::load(manifold.normal);
    const Vec3f tangent_1 = tangent_1_of(normal);
    row.surface_velocity_1 = calculate_friction_bias(settings, friction_point_a, tangent_1);
    row.surface_velocity_2 = calculate_friction_bias(settings, friction_point_a, vec3f::cross(normal, tangent_1));
    row.surface_twist = num_points > 1 ? vec3f::dot(settings.relative_angular_surface_velocity, normal) : 0.0f;
}

static ContactRow &push_row(collections::Array<ContactRow> &rows, int32_t contact_index, uint32_t manifold_index) {
    const ContactRow empty = {};
    rows.push(empty);
    ContactRow &row = rows[rows.length - 1];
    row.contact_index = (uint32_t)contact_index;
    row.manifold_index = manifold_index;
    return row;
}

ContactEvent make_contact_event(int32_t contact_index, const RigidBody &body_a, const RigidBody &body_b,
                                SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b, int32_t material_id_a,
                                int32_t material_id_b, Vec3f normal, float penetration, uint32_t num_points,
                                const Float3 *points_a, const Float3 *points_b) {
    ContactEvent event;
    event.contact_index = contact_index;
    event.body_index_a = body_a.index;
    event.body_index_b = body_b.index;
    event.body_id_a = body_a.id;
    event.body_id_b = body_b.id;
    event.user_data_a = body_a.user_data;
    event.user_data_b = body_b.user_data;
    event.sub_shape_id_a = sub_shape_id_a;
    event.sub_shape_id_b = sub_shape_id_b;
    event.material_id_a = material_id_a;
    event.material_id_b = material_id_b;
    event.normal = normal;
    event.penetration = penetration;
    event.num_points = num_points;
    for (uint32_t i = 0; i < manifold::MAX_CONTACT_POINTS; i++) {
        if (i < num_points) {
            event.points_a[i] = vec3f::load(points_a[i]);
            event.points_b[i] = vec3f::load(points_b[i]);
        } else {
            event.points_a[i] = vec3f::zero();
            event.points_b[i] = vec3f::zero();
        }
    }
    return event;
}

bool report_manifold(collections::Array<ContactBeginEvent> &contact_begins, WorldEvents &events, Manifold &record, ContactSettings &contact_settings,
                     int32_t contact_index, const RigidBody &body_a, const RigidBody &body_b, int32_t material_id_a, int32_t material_id_b,
                     Vec3f normal, float penetration, uint32_t num_points, const Float3 *points_a, const Float3 *points_b, bool validate) {
    if (events::reports_contacts(events)) {
        const ContactEvent event = make_contact_event(contact_index, body_a, body_b, record.sub_shape_id_a, record.sub_shape_id_b,
                                                      material_id_a, material_id_b, normal, penetration, num_points, points_a, points_b);
        if (!events::report_contact(events, record.accepted, event, contact_settings, validate)) return false;
    }
    record.accepted = true;
    if (!record.began && (body_a.observes_contacts || body_b.observes_contacts)) {
        record.began = true;
        contact_begins.push({body_a.id, body_b.id, record.sub_shape_id_a, record.sub_shape_id_b, contact_index});
    }
    return true;
}

struct ContactGeometry {
    Vec3f r_as[manifold::MAX_CONTACT_POINTS];
    Float3 world_a[manifold::MAX_CONTACT_POINTS];
    Float3 world_b[manifold::MAX_CONTACT_POINTS];
    float penetration = -scalar::FLOAT_MAX;
};

static bool finish_row(ContactOutput &out, Manifold &record, const Bodies &bodies, int32_t contact_index, uint32_t manifold_index,
                       const RigidBody &body_a, const RigidBody &body_b, int32_t material_a, int32_t material_b,
                       const ContactGeometry &geometry, ContactSettings settings, WorldEvents &events) {
    const bool body_sensor = settings.is_sensor;
    const bool kept = report_manifold(out.contact_begins, events, record, settings, contact_index, body_a, body_b, material_a, material_b,
                                      vec3f::load(record.normal), geometry.penetration, record.point_count, geometry.world_a, geometry.world_b);
    if (!kept || body_sensor || settings.is_sensor || !has_dynamic_mass(body_a, body_b, settings)) {
        contacts::clear_impulses(record);
        return false;
    }
    ContactRow &row = push_row(out.rows, contact_index, manifold_index);
    row.point_count = (uint8_t)record.point_count;
    set_row_settings(row, bodies, body_a, body_b, settings);
    set_friction(record, row, settings, geometry.r_as);
    return true;
}

static Manifold *match_manifold(Contacts &contacts, Contacts::Contact &contact, const Manifold &fresh) {
    Manifold *manifolds = contacts::manifolds_of(contacts, contact);
    for (uint32_t i = 0; i < contact.manifold_count; i++) {
        Manifold &candidate = manifolds[i];
        if (candidate.last_processed_frame != contacts.frame_stamp && candidate.sub_shape_id_a == fresh.sub_shape_id_a &&
            candidate.sub_shape_id_b == fresh.sub_shape_id_b) return &candidate;
    }
    return nullptr;
}

static void carry_impulses(Manifold &fresh, const Manifold &previous, float min_cos) {
    const Vec3f normal = vec3f::load(fresh.normal);
    const Vec3f previous_normal = vec3f::load(previous.normal);
    if (!previous.accepted || vec3f::dot(previous_normal, normal) < min_cos) return;

    uint32_t claimed = 0;
    for (uint32_t i = 0; i < fresh.point_count; i++) {
        const ContactPoint &point = fresh.points[i];
        for (uint32_t j = 0; j < previous.point_count; j++) {
            if ((claimed & (1u << j)) || previous.points[j].feature_id != point.feature_id || previous.points[j].primitive != point.primitive) continue;
            fresh.points[i].normal_impulse = previous.points[j].normal_impulse;
            claimed |= 1u << j;
            break;
        }
    }
    const Vec3f previous_tangent_1 = tangent_1_of(previous_normal);
    const Vec3f previous_friction = vec3f::scale_and_add(vec3f::scale(previous_tangent_1, previous.friction_impulse_1),
                                                         vec3f::cross(previous_normal, previous_tangent_1), previous.friction_impulse_2);
    const Vec3f tangent_1 = tangent_1_of(normal);
    fresh.friction_impulse_1 = vec3f::dot(previous_friction, tangent_1);
    fresh.friction_impulse_2 = vec3f::dot(previous_friction, vec3f::cross(normal, tangent_1));
    fresh.twist_impulse = previous.twist_impulse;
}

bool add_pair_manifold(ContactOutput &out, const ContactConstraints &contact_constraints, Contacts &contacts, const Bodies &bodies, int32_t contact_index,
                       RigidBody &body_a_in, RigidBody &body_b_in, const PairManifold &pair, const PairPoint *points, Vec3f base,
                       const WorldSettings &settings, WorldEvents &events) {
    TUMBLE_ASSERT(pair.point_count > 0 && pair.point_count <= manifold::MAX_CONTACT_POINTS);
    const bool swapped = body_a_in.id > body_b_in.id;
    RigidBody &body_a = swapped ? body_b_in : body_a_in;
    RigidBody &body_b = swapped ? body_a_in : body_b_in;

    const Vec3f narrowphase_normal = vec3f::load(pair.normal);
    const Vec3f normal = swapped ? vec3f::negate(narrowphase_normal) : narrowphase_normal;
    const Vec3f com_minus_base_a = vec3f::subtract(bodies::sim(bodies, body_a).center_of_mass_position, base);
    const Vec3f com_minus_base_b = vec3f::subtract(bodies::sim(bodies, body_b).center_of_mass_position, base);

    const bool reports = events::reports_contacts(events);
    ContactGeometry geometry;
    Manifold fresh = {};
    vec3f::store(fresh.normal, normal);
    fresh.point_count = pair.point_count;
    fresh.mesh = pair.mesh;
    fresh.sub_shape_id_a = swapped ? pair.sub_shape_id_b : pair.sub_shape_id_a;
    fresh.sub_shape_id_b = swapped ? pair.sub_shape_id_a : pair.sub_shape_id_b;
    fresh.last_processed_frame = contacts.frame_stamp;
    for (uint32_t i = 0; i < pair.point_count; i++) {
        const PairPoint &source = points[i];
        const Vec3f on_a = vec3f::load(swapped ? source.on_b : source.on_a);
        const Vec3f on_b = vec3f::load(swapped ? source.on_a : source.on_b);
        ContactPoint &point = fresh.points[i];
        geometry.r_as[i] = vec3f::subtract(on_a, com_minus_base_a);
        vec3f::store(point.anchor_a, geometry.r_as[i]);
        vec3f::store(point.anchor_b, vec3f::subtract(on_b, com_minus_base_b));
        point.separation = vec3f::dot(vec3f::subtract(on_b, on_a), normal);
        point.feature_id = source.feature;
        point.primitive = source.primitive;
        if (reports) {
            vec3f::store(geometry.world_a[i], vec3f::add(base, on_a));
            vec3f::store(geometry.world_b[i], vec3f::add(base, on_b));
            geometry.penetration = scalar::max(geometry.penetration, -point.separation);
        }
    }

    Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];
    Manifold *record = match_manifold(contacts, contact, fresh);
    if (record == nullptr) {
        record = contacts::add_manifold(contacts, contact, fresh.sub_shape_id_a, fresh.sub_shape_id_b);
    } else {
        fresh.accepted = record->accepted;
        fresh.began = record->began;
        carry_impulses(fresh, *record, settings.narrowphase.normal_cos_max_delta_rotation);
    }
    const uint32_t manifold_index = (uint32_t)(record - contacts::manifolds_of(contacts, contact));
    const int32_t material_a = shapes::get_shape_material(body_a.shape, fresh.sub_shape_id_a);
    const int32_t material_b = shapes::get_shape_material(body_b.shape, fresh.sub_shape_id_b);
    const ContactSettings combined = make_contact_settings(contact_constraints, body_a, material_a, body_b, material_b);
    fresh.friction = combined.combined_friction;
    fresh.restitution = combined.combined_restitution;
    const bool constrained = finish_row(out, fresh, bodies, contact_index, manifold_index, body_a, body_b, material_a, material_b, geometry, combined, events);
    *record = fresh;
    return constrained;
}

struct Witnesses {
    V128 x, y, z;
};

static Witnesses cross(Quatf q, Witnesses a) {
    const V128 x = v4f::splat(v4f::lane<0>(q.v));
    const V128 y = v4f::splat(v4f::lane<1>(q.v));
    const V128 z = v4f::splat(v4f::lane<2>(q.v));
    return {v4f::sub(v4f::mul(y, a.z), v4f::mul(z, a.y)), v4f::sub(v4f::mul(z, a.x), v4f::mul(x, a.z)),
            v4f::sub(v4f::mul(x, a.y), v4f::mul(y, a.x))};
}

template <uint32_t OFFSET>
static V128 load_anchor(const ContactPoint &point) {
    static_assert(OFFSET + sizeof(V128) <= sizeof(ContactPoint));
    V128 anchor;
    __builtin_memcpy(&anchor, reinterpret_cast<const unsigned char *>(&point) + OFFSET, sizeof(anchor));
    return anchor;
}

template <uint32_t OFFSET>
static Witnesses rotate_witnesses(const ContactPoint *points, Quatf turn) {
    static_assert(manifold::MAX_CONTACT_POINTS == 4);
    const Mat4f anchors = mat4f::transpose({{load_anchor<OFFSET>(points[0]), load_anchor<OFFSET>(points[1]),
                                            load_anchor<OFFSET>(points[2]), load_anchor<OFFSET>(points[3])}});
    const Witnesses uv = cross(turn, {anchors.c[0], anchors.c[1], anchors.c[2]});
    const Witnesses uuv = cross(turn, uv);
    const V128 twice_w = v4f::splat(v4f::lane<3>(turn.v) * 2.0f);
    const V128 two = v4f::splat(2.0f);
    return {v4f::mul_add(uuv.x, two, v4f::mul_add(uv.x, twice_w, anchors.c[0])),
            v4f::mul_add(uuv.y, two, v4f::mul_add(uv.y, twice_w, anchors.c[1])),
            v4f::mul_add(uuv.z, two, v4f::mul_add(uv.z, twice_w, anchors.c[2]))};
}

static V128 project(Witnesses points, Vec3f normal) {
    const V128 x = v4f::mul(v4f::splat(vec3f::x(normal)), points.x);
    const V128 y = v4f::mul(v4f::splat(vec3f::y(normal)), points.y);
    const V128 z = v4f::mul(v4f::splat(vec3f::z(normal)), points.z);
    return v4f::add(v4f::add(x, y), z);
}

bool add_contact_constraint_from_cache(ContactOutput &out, Contacts &contacts, const Bodies &bodies, RigidBody &body_a, RigidBody &body_b,
                                       int32_t contact_index, uint32_t manifold_index, Quatf turn_a, Quatf turn_b, Vec3f delta, WorldEvents &events) {
    const bool reports = events::reports_contacts(events);
    Manifold &manifold = contacts::manifolds_of(contacts, contacts.contacts[(uint32_t)contact_index])[manifold_index];
    manifold.last_processed_frame = contacts.frame_stamp;
    const uint32_t num_points = manifold.point_count;

    const Vec3f normal = vec3f::load(manifold.normal);
    const Witnesses a = rotate_witnesses<__builtin_offsetof(ContactPoint, anchor_a)>(manifold.points, turn_a);
    const Witnesses b = rotate_witnesses<__builtin_offsetof(ContactPoint, anchor_b)>(manifold.points, turn_b);
    const V128 centre = v4f::splat(vec3f::dot(delta, normal));
    const V128 separation = v4f::sub(v4f::add(centre, project(b, normal)), project(a, normal));
    float distances[4];
    v4f::store4(distances, separation);
    for (uint32_t i = 0; i < num_points; i++) manifold.points[i].separation = distances[i];

    ContactGeometry geometry;
    if (reports) {
        const Vec3f centre_a = bodies::sim(bodies, body_a).center_of_mass_position;
        const Vec3f centre_b = bodies::sim(bodies, body_b).center_of_mass_position;
        const Mat4f r_as = mat4f::transpose({{a.x, a.y, a.z, v4f::zero()}});
        const Mat4f r_bs = mat4f::transpose({{b.x, b.y, b.z, v4f::zero()}});
        for (uint32_t i = 0; i < num_points; i++) {
            geometry.r_as[i] = {r_as.c[i]};
            vec3f::store(geometry.world_a[i], vec3f::add(centre_a, geometry.r_as[i]));
            vec3f::store(geometry.world_b[i], vec3f::add(centre_b, {r_bs.c[i]}));
            geometry.penetration = scalar::max(geometry.penetration, -distances[i]);
        }
    }
    ContactSettings settings = {};
    settings.combined_friction = manifold.friction;
    settings.combined_restitution = manifold.restitution;
    settings.is_sensor = body_a.sensor || body_b.sensor;
    const int32_t material_a = reports ? shapes::get_shape_material(body_a.shape, manifold.sub_shape_id_a) : -1;
    const int32_t material_b = reports ? shapes::get_shape_material(body_b.shape, manifold.sub_shape_id_b) : -1;
    return finish_row(out, manifold, bodies, contact_index, manifold_index, body_a, body_b, material_a, material_b, geometry, settings, events);
}

void stamp_rows(collections::Array<ContactRow> &rows, Contacts &contacts, uint32_t first, uint32_t end) {
    if (first == end) return;
    const uint32_t index = rows[first].contact_index;
    const Contacts::Contact &contact = contacts.contacts[index];
    static_assert(contacts::MANIFOLD_CLASS_COUNT <= 16);
    TUMBLE_ASSERT(end - first <= UINT16_MAX);
    auto &range = contacts.row_ranges[index];
    range = {first, (uint16_t)(end - first), rows[first].point_count, 0, rows[first].static_body};
    for (uint32_t r = first; r < end; r++) {
        ContactRow &row = rows[r];
        TUMBLE_ASSERT(row.contact_index == index);
        range.has_restitution |= row.restitution > 0.0f;
        row.body_index_a = (uint32_t)contact.body_index[0];
        row.body_index_b = (uint32_t)contact.body_index[1];
        row.manifold_class = contact.manifold_class;
        row.manifold_block = contact.manifold_block;
        if (r == first || rows[r - 1].manifold_index <= row.manifold_index) continue;
        const ContactRow saved = row;
        uint32_t i = r;
        while (i > first && rows[i - 1].manifold_index > saved.manifold_index) {
            rows[i] = rows[i - 1];
            i--;
        }
        rows[i] = saved;
    }
}

Vec3f world_point_a(const Contacts::Contact &contact, const ContactPoint &point, const Bodies &bodies) {
    return vec3f::add(bodies::sim(bodies, *bodies.pool[contact.body_index[0]]).center_of_mass_position, vec3f::load(point.anchor_a));
}

Vec3f world_point_b(const Contacts::Contact &contact, const ContactPoint &point, const Bodies &bodies) {
    return vec3f::add(bodies::sim(bodies, *bodies.pool[contact.body_index[1]]).center_of_mass_position, vec3f::load(point.anchor_b));
}

}  // namespace contact_constraints

TUMBLE_NAMESPACE_END
