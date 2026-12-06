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

static ContactRow &push_row(collections::Array<ContactRow> &rows, int32_t contact_index, uint32_t manifold_index) {
    const ContactRow empty = {};
    rows.push(empty);
    ContactRow &row = rows[rows.length - 1];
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

bool report_manifold(collections::Array<ContactBeginEvent> &contact_begins, WorldEvents &events, int32_t contact_index, uint32_t manifold_index, bool persisted, bool &began, const RigidBody &body_a,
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
        contact_begins.push({body_a.id, body_b.id, sub_shape_id_a, sub_shape_id_b, contact_index});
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

/** where a draft joined its contact, what it takes from the manifold it replaced, and the settings it is reported and built with */
struct StagedDraft {
    uint32_t manifold_index;
    bool persisted;
    int32_t material_id_a;
    int32_t material_id_b;
    ContactSettings settings;
    float normal_impulses[manifold::MAX_CONTACT_POINTS];
    float friction_impulse_1;
    float friction_impulse_2;
    float twist_impulse;
};

/** the impulses of the manifold a persisting draft replaces: its points' for the draft's points of the same feature, and its friction in the draft's tangents, when the normals are close enough to continue them */
static void carry_impulses(StagedDraft &staged, const Draft &draft, const Manifold &previous, float min_cos) {
    const Manifold &fresh = draft.manifold;
    const Vec3f normal = vec3f::load(fresh.normal);
    const Vec3f previous_normal = vec3f::load(previous.normal);
    for (uint32_t i = 0; i < manifold::MAX_CONTACT_POINTS; i++) staged.normal_impulses[i] = 0.0f;
    staged.friction_impulse_1 = staged.friction_impulse_2 = staged.twist_impulse = 0.0f;
    if (!staged.persisted || vec3f::dot(previous_normal, normal) < min_cos) return;

    uint32_t claimed = 0;
    for (uint32_t i = 0; i < fresh.point_count; i++) {
        const ContactPoint &point = fresh.points[i];
        for (uint32_t j = 0; j < previous.point_count; j++) {
            if ((claimed & (1u << j)) || previous.points[j].feature_id != point.feature_id || previous.points[j].primitive != point.primitive) continue;
            staged.normal_impulses[i] = previous.points[j].normal_impulse;
            claimed |= 1u << j;
            break;
        }
    }
    const Vec3f previous_tangent_1 = tangent_1_of(previous_normal);
    const Vec3f previous_friction = vec3f::scale_and_add(vec3f::scale(previous_tangent_1, previous.friction_impulse_1),
                                                         vec3f::cross(previous_normal, previous_tangent_1), previous.friction_impulse_2);
    const Vec3f tangent_1 = tangent_1_of(normal);
    staged.friction_impulse_1 = vec3f::dot(previous_friction, tangent_1);
    staged.friction_impulse_2 = vec3f::dot(previous_friction, vec3f::cross(normal, tangent_1));
    staged.twist_impulse = previous.twist_impulse;
}

/**
 * the first part of a draft's commit, which writes only its contact's manifolds: the draft made the contact's manifold of
 * its sub shapes, new or continuing one, which the impulses of the one it replaces are carried from; and the settings the
 * draft is reported with, from the materials, which are only read
 */
static StagedDraft stage_draft(const ContactConstraints &contact_constraints, Contacts &contacts, int32_t contact_index, const RigidBody &body_a,
                               const RigidBody &body_b, Draft &draft, const WorldSettings &settings) {
    Manifold &fresh = draft.manifold;
    Contacts::Contact &contact = contacts.contacts[(uint32_t)contact_index];
    const float min_cos = settings.narrowphase.normal_cos_max_delta_rotation;
    Manifold *existing = match_manifold(contacts, contact, fresh, min_cos);
    Manifold *record = existing;
    if (record == nullptr) record = contacts::add_manifold(contacts, contact, fresh.sub_shape_id_a, fresh.sub_shape_id_b);
    record->last_processed_frame = contacts.frame_stamp;
    fresh.last_processed_frame = contacts.frame_stamp;

    StagedDraft staged;
    staged.manifold_index = (uint32_t)(record - contacts::manifolds_of(contacts, contact));
    staged.persisted = existing != nullptr;
    carry_impulses(staged, draft, *record, min_cos);

    staged.material_id_a = shapes::get_shape_material(body_a.shape, fresh.sub_shape_id_a);
    staged.material_id_b = shapes::get_shape_material(body_b.shape, fresh.sub_shape_id_b);
    staged.settings = make_contact_settings(contact_constraints, body_a, staged.material_id_a, body_b, staged.material_id_b);
    fresh.friction = staged.settings.combined_friction;
    fresh.restitution = staged.settings.combined_restitution;
    return staged;
}

/**
 * the middle part, which runs in pair order: the contact listener hears the draft and may change its settings or reject
 * it, and a kept draft of a body observing contacts that has not begun begins. false when rejected
 */
static bool report_draft(collections::Array<ContactBeginEvent> &contact_begins, WorldEvents &events, Contacts &contacts, int32_t contact_index,
                         StagedDraft &staged, const RigidBody &body_a, const RigidBody &body_b, Draft &draft) {
    Manifold &fresh = draft.manifold;
    Manifold &record = contacts::manifolds_of(contacts, contacts.contacts[(uint32_t)contact_index])[staged.manifold_index];
    const bool kept = report_manifold(contact_begins, events, contact_index, staged.manifold_index, staged.persisted, record.began, body_a, body_b,
                                      fresh.sub_shape_id_a, fresh.sub_shape_id_b, staged.material_id_a, staged.material_id_b,
                                      vec3f::load(fresh.normal), draft.penetration, fresh.point_count, draft.world_a, draft.world_b, staged.settings);
    fresh.began = record.began;
    return kept;
}

/**
 * the last part: the draft stored as its contact's manifold, and for a kept one that is not a sensor's and has a dynamic
 * body to move, a row made of it from the staged settings and the impulses carried. true when it made a row
 */
static bool finish_draft(collections::Array<ContactRow> &rows, Contacts &contacts, const Bodies &bodies, int32_t contact_index, const RigidBody &body_a,
                         const RigidBody &body_b, Draft &draft, const StagedDraft &staged, bool kept) {
    Manifold &fresh = draft.manifold;
    Manifold &record = contacts::manifolds_of(contacts, contacts.contacts[(uint32_t)contact_index])[staged.manifold_index];
    const bool constrained = kept && !staged.settings.is_sensor && has_dynamic_mass(body_a, body_b, staged.settings);
    if (!constrained) {
        fresh.friction_impulse_1 = fresh.friction_impulse_2 = fresh.twist_impulse = 0.0f;
        record = fresh;
        return false;
    }

    const uint32_t num_points = fresh.point_count;
    for (uint32_t i = 0; i < num_points; i++) fresh.points[i].normal_impulse = staged.normal_impulses[i];
    ContactRow &row = push_row(rows, contact_index, staged.manifold_index);
    row.point_count = (uint8_t)num_points;
    set_row_settings(row, bodies, body_a, body_b, staged.settings);
    Vec3f r_as[manifold::MAX_CONTACT_POINTS];
    for (uint32_t i = 0; i < num_points; i++) r_as[i] = vec3f::load(fresh.points[i].anchor_a);
    set_friction(fresh, row, staged.settings, r_as, staged.friction_impulse_1, staged.friction_impulse_2, staged.twist_impulse);
    record = fresh;
    return true;
}

/**
 * the draft made the contact's manifold of its sub shapes, which takes the impulses of the one it replaces for the points
 * that name the same feature; tells the listener; and makes a row of it unless it is a sensor's. the bodies are the contact's.
 * the staging writes only the contact, so it can run apart from the reporting, which a listener needs in pair order
 */
static bool commit_draft(ContactOutput &out, const ContactConstraints &contact_constraints, Contacts &contacts, const Bodies &bodies, int32_t contact_index,
                         RigidBody &body_a, RigidBody &body_b, Draft &draft, const WorldSettings &settings, WorldEvents &events) {
    StagedDraft staged = stage_draft(contact_constraints, contacts, contact_index, body_a, body_b, draft, settings);
    const bool kept = report_draft(out.contact_begins, events, contacts, contact_index, staged, body_a, body_b, draft);
    return finish_draft(out.rows, contacts, bodies, contact_index, body_a, body_b, draft, staged, kept);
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
    return commit_draft(out, contact_constraints, contacts, bodies, contact_index, body_a, body_b, draft, settings, events);
}

struct StagedCached {
    Vec3f normal;
    float penetration;
    Vec3f r_as[manifold::MAX_CONTACT_POINTS];
    Float3 positions_a[manifold::MAX_CONTACT_POINTS];
    Float3 positions_b[manifold::MAX_CONTACT_POINTS];
    int32_t material_id_a;
    int32_t material_id_b;
    ContactSettings settings;
};

static StagedCached stage_cached(Contacts &contacts, const Bodies &bodies, const RigidBody &body_a, const RigidBody &body_b, int32_t contact_index,
                                 uint32_t manifold_index, const Float4 &rotation_a, const Float4 &rotation_b, bool reports) {
    Manifold &manifold = contacts::manifolds_of(contacts, contacts.contacts[(uint32_t)contact_index])[manifold_index];
    manifold.last_processed_frame = contacts.frame_stamp;
    const uint32_t num_points = manifold.point_count;

    const BodySim &sim_a = bodies::sim(bodies, body_a);
    const BodySim &sim_b = bodies::sim(bodies, body_b);
    StagedCached staged;
    staged.normal = vec3f::load(manifold.normal);
    const Quatf turn_a = quatf::multiply(sim_a.quaternion, quatf::conjugate(quatf::load(rotation_a)));
    const Quatf turn_b = quatf::multiply(sim_b.quaternion, quatf::conjugate(quatf::load(rotation_b)));
    const float centre_separation = vec3f::dot(vec3f::subtract(sim_b.center_of_mass_position, sim_a.center_of_mass_position), staged.normal);
    float max_penetration = -scalar::FLOAT_MAX;
    for (uint32_t i = 0; i < num_points; i++) {
        ContactPoint &point = manifold.points[i];
        staged.r_as[i] = vec3f::transform_quat(vec3f::load(point.anchor_a), turn_a);
        const Vec3f r_b = vec3f::transform_quat(vec3f::load(point.anchor_b), turn_b);
        point.separation = centre_separation + vec3f::dot(staged.normal, r_b) - vec3f::dot(staged.normal, staged.r_as[i]);
        vec3f::store(staged.positions_a[i], vec3f::add(sim_a.center_of_mass_position, staged.r_as[i]));
        vec3f::store(staged.positions_b[i], vec3f::add(sim_b.center_of_mass_position, r_b));
        max_penetration = scalar::max(max_penetration, -point.separation);
    }
    staged.penetration = num_points == 0 ? 0.0f : max_penetration;

    staged.settings = {};
    staged.settings.combined_friction = manifold.friction;
    staged.settings.combined_restitution = manifold.restitution;
    staged.settings.is_sensor = body_a.sensor || body_b.sensor;
    staged.material_id_a = reports ? shapes::get_shape_material(body_a.shape, manifold.sub_shape_id_a) : -1;
    staged.material_id_b = reports ? shapes::get_shape_material(body_b.shape, manifold.sub_shape_id_b) : -1;
    return staged;
}

static bool report_cached(collections::Array<ContactBeginEvent> &contact_begins, WorldEvents &events, Contacts &contacts, int32_t contact_index,
                          uint32_t manifold_index, const RigidBody &body_a, const RigidBody &body_b, StagedCached &staged) {
    Manifold &manifold = contacts::manifolds_of(contacts, contacts.contacts[(uint32_t)contact_index])[manifold_index];
    return report_manifold(contact_begins, events, contact_index, manifold_index, true, manifold.began, body_a, body_b, manifold.sub_shape_id_a,
                           manifold.sub_shape_id_b, staged.material_id_a, staged.material_id_b, staged.normal, staged.penetration, manifold.point_count,
                           staged.positions_a, staged.positions_b, staged.settings);
}

static bool finish_cached(collections::Array<ContactRow> &rows, Contacts &contacts, const Bodies &bodies, int32_t contact_index, uint32_t manifold_index,
                          const RigidBody &body_a, const RigidBody &body_b, const StagedCached &staged, bool kept) {
    Manifold &manifold = contacts::manifolds_of(contacts, contacts.contacts[(uint32_t)contact_index])[manifold_index];
    const bool constrained = kept && !staged.settings.is_sensor && has_dynamic_mass(body_a, body_b, staged.settings);
    if (!constrained) {
        contacts::clear_impulses(manifold);
        return false;
    }
    ContactRow &row = push_row(rows, contact_index, manifold_index);
    row.point_count = (uint8_t)manifold.point_count;
    set_row_settings(row, bodies, body_a, body_b, staged.settings);
    set_friction(manifold, row, staged.settings, staged.r_as, manifold.friction_impulse_1, manifold.friction_impulse_2, manifold.twist_impulse);
    return true;
}

bool add_contact_constraint_from_cache(ContactOutput &out, Contacts &contacts, const Bodies &bodies, RigidBody &body_a, RigidBody &body_b, int32_t contact_index, uint32_t manifold_index, const Float4 &rotation_a,
                                       const Float4 &rotation_b, WorldEvents &events) {
    StagedCached staged = stage_cached(contacts, bodies, body_a, body_b, contact_index, manifold_index, rotation_a, rotation_b, events::reports_contacts(events));
    const bool kept = report_cached(out.contact_begins, events, contacts, contact_index, manifold_index, body_a, body_b, staged);
    return finish_cached(out.rows, contacts, bodies, contact_index, manifold_index, body_a, body_b, staged, kept);
}

void stamp_rows(collections::Array<ContactRow> &rows, const Contacts &contacts, uint32_t first, uint32_t end) {
    for (uint32_t r = first; r < end; r++) {
        ContactRow &row = rows[r];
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
