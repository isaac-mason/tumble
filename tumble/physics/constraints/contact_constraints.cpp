#include "tumble/physics/constraints/contact_constraints.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/motion_type.h"
#include "tumble/physics/constraints/combine_material.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/physics/manifold/persistent_manifold.h"
#include "tumble/util/assert.h"
#include "tumble/util/sort.h"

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
static void set_friction(Manifold &manifold, ContactRow &row, const ContactSettings &settings, const Vec3f *r_as, float friction_impulse_1,
                         float friction_impulse_2, float twist_impulse) {
    const uint32_t num_points = manifold.point_count;
    row.surface_velocity_1 = row.surface_velocity_2 = row.surface_twist = 0.0f;
    if (settings.combined_friction <= 0.0f || num_points == 0) {
        manifold.friction_impulse_1 = manifold.friction_impulse_2 = manifold.twist_impulse = 0.0f;
        return;
    }
    manifold.friction_impulse_1 = friction_impulse_1;
    manifold.friction_impulse_2 = friction_impulse_2;
    manifold.twist_impulse = num_points > 1 ? twist_impulse : 0.0f;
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

static ContactRow &push_row(ContactConstraints &contact_constraints, int32_t contact_index, uint32_t manifold_index) {
    const ContactRow empty = {};
    contact_constraints.rows.push(empty);
    ContactRow &row = contact_constraints.rows[contact_constraints.rows.length - 1];
    row.contact_index = (uint32_t)contact_index;
    row.manifold_index = manifold_index;
    return row;
}

static ContactEvent make_contact_event(int32_t contact_index, uint32_t manifold_index, const RigidBody &body_a, const RigidBody &body_b,
                                       SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b, int32_t material_id_a,
                                       int32_t material_id_b, Vec3f normal, float penetration, uint32_t num_points,
                                       const Float3 *points_a, const Float3 *points_b) {
    ContactEvent event;
    event.contact_index = contact_index;
    event.manifold_index = manifold_index;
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

bool report_manifold(WorldEvents &events, int32_t contact_index, uint32_t manifold_index, bool persisted, bool &began, const RigidBody &body_a,
                     const RigidBody &body_b, SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b, int32_t material_id_a,
                     int32_t material_id_b, Vec3f normal, float penetration, uint32_t num_points, const Float3 *points_a,
                     const Float3 *points_b, ContactSettings &contact_settings) {
    if (events::reports_contacts(events)) {
        const ContactEvent event = make_contact_event(contact_index, manifold_index, body_a, body_b, sub_shape_id_a, sub_shape_id_b, material_id_a,
                                                      material_id_b, normal, penetration, num_points, points_a, points_b);
        if (!events::report_contact(events, persisted, event, contact_settings)) return false;
    }
    if (!began && (body_a.observes_contacts || body_b.observes_contacts)) {
        began = true;
        events.contact_begins.push({body_a.id, body_b.id, sub_shape_id_a, sub_shape_id_b, contact_index});
    }
    return true;
}

/** a manifold the narrowphase found, before it joins its contact: the world points the events report, and the deepest penetration */
struct Draft {
    Manifold manifold;
    Float3 world_a[manifold::MAX_CONTACT_POINTS];
    Float3 world_b[manifold::MAX_CONTACT_POINTS];
    float penetration;
};

/** a point from the manifold's points relative to `base`, in the contact's order; anchors are from each body's centre of mass */
static void set_point(Draft &draft, uint32_t index, Vec3f base, Vec3f point_a, Vec3f point_b, Vec3f com_minus_base_a, Vec3f com_minus_base_b,
                      Vec3f normal, uint32_t feature_id, uint32_t primitive) {
    ContactPoint &point = draft.manifold.points[index];
    vec3f::store(point.anchor_a, vec3f::subtract(point_a, com_minus_base_a));
    vec3f::store(point.anchor_b, vec3f::subtract(point_b, com_minus_base_b));
    point.separation = vec3f::dot(vec3f::subtract(point_b, point_a), normal);
    point.normal_impulse = 0.0f;
    point.feature_id = feature_id;
    point.primitive = primitive;
    vec3f::store(draft.world_a[index], vec3f::add(base, point_a));
    vec3f::store(draft.world_b[index], vec3f::add(base, point_b));
}

/**
 * the contact's manifold this one continues, not yet processed this step: of the same sub shapes, or for a merged one the
 * merged manifold of the closest normal within `min_cos`
 */
static Manifold *match_manifold(Contacts &contacts, Contacts::Contact &contact, const Manifold &fresh, float min_cos) {
    Manifold *manifolds = contacts::manifolds_of(contacts, contact);
    Manifold *best = nullptr;
    float best_cos = min_cos;
    for (uint32_t i = 0; i < contact.manifold_count; i++) {
        Manifold &candidate = manifolds[i];
        if (candidate.last_processed_frame == contacts.frame_stamp || candidate.merged != fresh.merged ||
            candidate.sub_shape_id_a != fresh.sub_shape_id_a) {
            continue;
        }
        if (!fresh.merged) {
            if (candidate.sub_shape_id_b == fresh.sub_shape_id_b) return &candidate;
            continue;
        }
        const float cos = vec3f::dot(vec3f::load(candidate.normal), vec3f::load(fresh.normal));
        if (cos > best_cos) {
            best_cos = cos;
            best = &candidate;
        }
    }
    return best;
}

/**
 * the draft made the contact's manifold of its sub shapes, which takes the impulses of the one it replaces for the points
 * that name the same feature; tells the listener; and makes a row of it unless it is a sensor's. the bodies are the contact's
 */
static bool commit_draft(ContactConstraints &contact_constraints, Contacts &contacts, const Bodies &bodies, int32_t contact_index,
                         RigidBody &body_a, RigidBody &body_b, Draft &draft, const WorldSettings &settings, WorldEvents &events) {
    Manifold &fresh = draft.manifold;
    const uint32_t num_points = fresh.point_count;
    Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];
    Manifold *existing = match_manifold(contacts, contact, fresh, settings.narrowphase.normal_cos_max_delta_rotation);
    Manifold *record = existing;
    if (record == nullptr) record = contacts::add_manifold(contacts, contact, fresh.sub_shape_id_a, fresh.sub_shape_id_b);
    const bool persisted = existing != nullptr;
    const uint32_t manifold_index = (uint32_t)(record - contacts::manifolds_of(contacts, contact));
    record->last_processed_frame = contacts.frame_stamp;
    fresh.last_processed_frame = contacts.frame_stamp;

    const Manifold previous = *record;
    const Vec3f normal = vec3f::load(fresh.normal);
    const bool reuse_impulses = persisted && vec3f::dot(vec3f::load(previous.normal), normal) >= settings.narrowphase.normal_cos_max_delta_rotation;

    const int32_t material_id_a = shapes::get_shape_material(body_a.shape, fresh.sub_shape_id_a);
    const int32_t material_id_b = shapes::get_shape_material(body_b.shape, fresh.sub_shape_id_b);
    ContactSettings contact_settings = make_contact_settings(contact_constraints, body_a, material_id_a, body_b, material_id_b);
    fresh.friction = contact_settings.combined_friction;
    fresh.restitution = contact_settings.combined_restitution;

    const bool kept = report_manifold(events, contact_index, manifold_index, persisted, record->began, body_a, body_b, fresh.sub_shape_id_a, fresh.sub_shape_id_b,
                                      material_id_a, material_id_b, normal, draft.penetration, num_points, draft.world_a, draft.world_b,
                                      contact_settings);
    fresh.began = record->began;

    const bool constrained = kept && !contact_settings.is_sensor && has_dynamic_mass(body_a, body_b, contact_settings);
    if (!constrained) {
        fresh.friction_impulse_1 = fresh.friction_impulse_2 = fresh.twist_impulse = 0.0f;
        *record = fresh;
        return false;
    }

    float friction_impulse_1 = 0.0f;
    float friction_impulse_2 = 0.0f;
    float twist_impulse = 0.0f;
    if (reuse_impulses) {
        uint32_t claimed = 0;
        for (uint32_t i = 0; i < num_points; i++) {
            ContactPoint &point = fresh.points[i];
            for (uint32_t j = 0; j < previous.point_count; j++) {
                if ((claimed & (1u << j)) || previous.points[j].feature_id != point.feature_id || previous.points[j].primitive != point.primitive) continue;
                point.normal_impulse = previous.points[j].normal_impulse;
                claimed |= 1u << j;
                break;
            }
        }
        const Vec3f previous_normal = vec3f::load(previous.normal);
        const Vec3f previous_tangent_1 = tangent_1_of(previous_normal);
        const Vec3f previous_friction = vec3f::scale_and_add(vec3f::scale(previous_tangent_1, previous.friction_impulse_1),
                                                             vec3f::cross(previous_normal, previous_tangent_1), previous.friction_impulse_2);
        const Vec3f tangent_1 = tangent_1_of(normal);
        friction_impulse_1 = vec3f::dot(previous_friction, tangent_1);
        friction_impulse_2 = vec3f::dot(previous_friction, vec3f::cross(normal, tangent_1));
        twist_impulse = previous.twist_impulse;
    }

    ContactRow &row = push_row(contact_constraints, contact_index, manifold_index);
    set_row_settings(row, bodies, body_a, body_b, contact_settings);
    Vec3f r_as[manifold::MAX_CONTACT_POINTS];
    for (uint32_t i = 0; i < num_points; i++) r_as[i] = vec3f::load(fresh.points[i].anchor_a);
    set_friction(fresh, row, contact_settings, r_as, friction_impulse_1, friction_impulse_2, twist_impulse);
    *record = fresh;
    return true;
}

static Draft begin_draft(Vec3f normal, uint32_t num_points, SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b, float penetration) {
    Draft draft;
    draft.manifold = {};
    vec3f::store(draft.manifold.normal, normal);
    draft.manifold.point_count = num_points;
    draft.manifold.sub_shape_id_a = sub_shape_id_a;
    draft.manifold.sub_shape_id_b = sub_shape_id_b;
    draft.penetration = penetration;
    return draft;
}

bool add_pair_manifold(ContactConstraints &contact_constraints, Contacts &contacts, const Bodies &bodies, int32_t contact_index,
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

    Draft draft = begin_draft(normal, pair.point_count, swapped ? pair.sub_shape_id_b : pair.sub_shape_id_a,
                              swapped ? pair.sub_shape_id_a : pair.sub_shape_id_b, -scalar::FLOAT_MAX);
    draft.manifold.merged = pair.merged;
    for (uint32_t i = 0; i < pair.point_count; i++) {
        const PairPoint &point = points[i];
        const Vec3f on_a = vec3f::load(point.on_a);
        const Vec3f on_b = vec3f::load(point.on_b);
        set_point(draft, i, base, swapped ? on_b : on_a, swapped ? on_a : on_b, com_minus_base_a, com_minus_base_b, normal, point.feature,
                  point.primitive);
        draft.penetration = scalar::max(draft.penetration, -draft.manifold.points[i].separation);
    }
    return commit_draft(contact_constraints, contacts, bodies, contact_index, body_a, body_b, draft, settings, events);
}

bool add_contact_constraint_from_cache(ContactConstraints &contact_constraints, Contacts &contacts, const Bodies &bodies, RigidBody &body_a,
                                       RigidBody &body_b, int32_t contact_index, uint32_t manifold_index, const Float4 &rotation_a,
                                       const Float4 &rotation_b, WorldEvents &events) {
    Manifold &manifold = contacts::manifolds_of(contacts, contacts.contacts[(uint32_t)contact_index])[manifold_index];
    manifold.last_processed_frame = contacts.frame_stamp;
    const uint32_t num_points = manifold.point_count;

    const BodySim &sim_a = bodies::sim(bodies, body_a);
    const BodySim &sim_b = bodies::sim(bodies, body_b);
    const Vec3f normal = vec3f::load(manifold.normal);
    const Quatf turn_a = quatf::multiply(sim_a.quaternion, quatf::conjugate(quatf::load(rotation_a)));
    const Quatf turn_b = quatf::multiply(sim_b.quaternion, quatf::conjugate(quatf::load(rotation_b)));
    const float centre_separation = vec3f::dot(vec3f::subtract(sim_b.center_of_mass_position, sim_a.center_of_mass_position), normal);
    Vec3f r_as[manifold::MAX_CONTACT_POINTS];
    Float3 positions_a[manifold::MAX_CONTACT_POINTS];
    Float3 positions_b[manifold::MAX_CONTACT_POINTS];
    float max_penetration = -scalar::FLOAT_MAX;
    for (uint32_t i = 0; i < num_points; i++) {
        ContactPoint &point = manifold.points[i];
        r_as[i] = vec3f::transform_quat(vec3f::load(point.anchor_a), turn_a);
        const Vec3f r_b = vec3f::transform_quat(vec3f::load(point.anchor_b), turn_b);
        point.separation = centre_separation + vec3f::dot(normal, r_b) - vec3f::dot(normal, r_as[i]);
        vec3f::store(positions_a[i], vec3f::add(sim_a.center_of_mass_position, r_as[i]));
        vec3f::store(positions_b[i], vec3f::add(sim_b.center_of_mass_position, r_b));
        max_penetration = scalar::max(max_penetration, -point.separation);
    }
    const float penetration = num_points == 0 ? 0.0f : max_penetration;

    ContactSettings contact_settings = {};
    contact_settings.combined_friction = manifold.friction;
    contact_settings.combined_restitution = manifold.restitution;
    contact_settings.is_sensor = body_a.sensor || body_b.sensor;
    const int32_t material_id_a = events::reports_contacts(events) ? shapes::get_shape_material(body_a.shape, manifold.sub_shape_id_a) : -1;
    const int32_t material_id_b = events::reports_contacts(events) ? shapes::get_shape_material(body_b.shape, manifold.sub_shape_id_b) : -1;
    const bool kept = report_manifold(events, contact_index, manifold_index, true, manifold.began, body_a, body_b, manifold.sub_shape_id_a, manifold.sub_shape_id_b,
                                      material_id_a, material_id_b, normal, penetration, num_points, positions_a, positions_b, contact_settings);

    const bool constrained = kept && !contact_settings.is_sensor && has_dynamic_mass(body_a, body_b, contact_settings);
    if (!constrained) {
        contacts::clear_impulses(manifold);
        return false;
    }
    ContactRow &row = push_row(contact_constraints, contact_index, manifold_index);
    set_row_settings(row, bodies, body_a, body_b, contact_settings);
    set_friction(manifold, row, contact_settings, r_as, manifold.friction_impulse_1, manifold.friction_impulse_2, manifold.twist_impulse);
    return true;
}

void stamp_rows(ContactConstraints &contact_constraints, const Contacts &contacts, uint32_t first, uint32_t end) {
    for (uint32_t r = first; r < end; r++) {
        ContactRow &row = contact_constraints.rows[r];
        const Contacts::Contact &contact = contacts.contacts[row.contact_index];
        row.body_index_a = (uint32_t)contact.body_index[0];
        row.body_index_b = (uint32_t)contact.body_index[1];
        row.colour = contact.colour;
        row.manifold_class = contact.manifold_class;
        row.manifold_block = contact.manifold_block;
        row.scalar = contact.multi_manifold || contact.manifold_count > 1;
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
