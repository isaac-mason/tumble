#include "tumble/physics/constraints/contact_constraints.h"

#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/motion_type.h"
#include "tumble/physics/constraints/combine_material.h"
#include "tumble/physics/shapes/shapes.h"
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

/** combined materials and the bodies' inverse masses and inertia scales after the contact's scales */
static void set_constraint_settings(ContactConstraints::Constraint &constraint, const RigidBody &body_a, const RigidBody &body_b,
                                    const ContactSettings &settings) {
    constraint.friction = settings.combined_friction;
    constraint.restitution = settings.combined_restitution;

    constraint.inv_mass_a = body_a.motion_type == MotionType::DYNAMIC ? body_a.motion_properties.inv_mass * settings.inv_mass_scale_1 : 0.0f;
    constraint.inv_mass_b = body_b.motion_type == MotionType::DYNAMIC ? body_b.motion_properties.inv_mass * settings.inv_mass_scale_2 : 0.0f;
    constraint.inv_inertia_scale_a = settings.inv_inertia_scale_1;
    constraint.inv_inertia_scale_b = settings.inv_inertia_scale_2;
}

/**
 * the manifold's friction from the given lambdas, zero without friction: the relative surface velocity at a's friction
 * point (the mean of a's points, `r_as` each relative to a's centre of mass) along each tangent, and about the normal with
 * more than one point
 */
static void set_friction(ContactConstraints::Constraint &constraint, const ContactSettings &settings, const Vec3f *r_as, float friction_lambda_1,
                         float friction_lambda_2, float twist_lambda) {
    const uint32_t num_points = constraint.num_contact_points;
    if (settings.combined_friction <= 0.0f || num_points == 0) {
        constraint.friction_lambda_1 = constraint.friction_lambda_2 = constraint.twist_lambda = 0.0f;
        constraint.surface_velocity_1 = constraint.surface_velocity_2 = constraint.surface_twist = 0.0f;
        return;
    }
    constraint.friction_lambda_1 = friction_lambda_1;
    constraint.friction_lambda_2 = friction_lambda_2;
    constraint.twist_lambda = num_points > 1 ? twist_lambda : 0.0f;
    const bool still_surface = vec3f::exact_equals(settings.relative_linear_surface_velocity, vec3f::zero()) &&
                               vec3f::exact_equals(settings.relative_angular_surface_velocity, vec3f::zero());
    if (still_surface) {
        constraint.surface_velocity_1 = constraint.surface_velocity_2 = constraint.surface_twist = 0.0f;
        return;
    }
    Vec3f friction_point_a = r_as[0];
    for (uint32_t i = 1; i < num_points; i++) friction_point_a = vec3f::add(friction_point_a, r_as[i]);
    friction_point_a = vec3f::divide(friction_point_a, vec3f::splat((float)num_points));
    constraint.surface_velocity_1 = calculate_friction_bias(settings, friction_point_a, vec3f::load(constraint.tangent_1));
    constraint.surface_velocity_2 = calculate_friction_bias(settings, friction_point_a, vec3f::load(constraint.tangent_2));
    constraint.surface_twist = num_points > 1 ? vec3f::dot(settings.relative_angular_surface_velocity, vec3f::load(constraint.normal)) : 0.0f;
}

/**
 * the next constraint slot with the manifold-level fields both the narrowphase and the cache paths share: body ids,
 * sort key, normal and tangent basis, combined materials and scaled masses.
 */
static ContactConstraints::Constraint *begin_contact_constraint(ContactConstraints &contact_constraints, const RigidBody &body_a,
                                                   const RigidBody &body_b, int32_t contact_index, Vec3f world_space_normal,
                                                   const ContactSettings &settings) {
    if (contact_constraints.count >= contact_constraints.pool.length) contact_constraints.pool.push(ContactConstraints::Constraint());
    ContactConstraints::Constraint &constraint = contact_constraints.pool[contact_constraints.count];
    contact_constraints.count++;

    constraint.body_index_a = body_a.index;
    constraint.body_index_b = body_b.index;
    constraint.contact_index = contact_index;

    // normal and the orthonormal tangent basis from it
    vec3f::store(constraint.normal, world_space_normal);
    const Vec3f tangent_1 = vec3f::normalized_perpendicular(world_space_normal);
    vec3f::store(constraint.tangent_1, tangent_1);
    vec3f::store(constraint.tangent_2, vec3f::cross(world_space_normal, tangent_1));

    set_constraint_settings(constraint, body_a, body_b, settings);

    constraint.num_contact_points = 0;
    return &constraint;
}

/** a point relative to a manifold's base offset into body space: rot^T point - rot^T (centre of mass - base offset) */
static Vec3f to_body_space(const Mat4f &rotation, Vec3f point, Vec3f com_minus_base) {
    return vec3f::subtract(mat4f::multiply3x3_transposed_vec(rotation, point), mat4f::multiply3x3_transposed_vec(rotation, com_minus_base));
}

/**
 * the transferred friction lambdas mirrored into the write-side cache, so they hold if the constraint never runs;
 * store_applied_impulses overwrites them once solved
 */
static void mirror_friction_lambdas(Contacts::CachedManifold &write, const ContactConstraints::Constraint &constraint) {
    vec3f::store(write.friction_impulse, vec3f::scale_and_add(vec3f::scale(vec3f::load(constraint.tangent_1), constraint.friction_lambda_1),
                                                              vec3f::load(constraint.tangent_2), constraint.friction_lambda_2));
    write.angular_friction_lambda = constraint.twist_lambda;
}

static float cached_friction_along(const Contacts::CachedManifold &read, const Float3 &tangent) {
    return vec3f::dot(vec3f::load(read.friction_impulse), vec3f::load(tangent));
}

static void zero_friction_lambdas(Contacts::CachedManifold &write) {
    write.friction_impulse = {0.0f, 0.0f, 0.0f};
    write.angular_friction_lambda = 0.0f;
}

static ContactEvent make_contact_event(int32_t contact_index, int32_t constraint_index, const RigidBody &body_a, const RigidBody &body_b,
                                       SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b, int32_t material_id_a,
                                       int32_t material_id_b, Vec3f normal, float penetration, uint32_t num_points,
                                       const Float3 *points_a, const Float3 *points_b) {
    ContactEvent event;
    event.contact_index = contact_index;
    event.constraint_index = constraint_index;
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

static void observe_contact(WorldEvents &events, const RigidBody &body_a, const RigidBody &body_b, SubShapeId sub_shape_id_a,
                            SubShapeId sub_shape_id_b, const Float3 *points_a, uint32_t num_points, Vec3f normal, float penetration) {
    events.observed_contacts.push({body_a.index, body_b.index, sub_shape_id_a, sub_shape_id_b,
                                   num_points > 0 ? vec3f::load(points_a[0]) : vec3f::zero(), normal, penetration});
}

bool add_contact_constraint(ContactConstraints &contact_constraints, Contacts &contacts, Pairs &pairs, int32_t pair_record,
                            RigidBody &body_a_in, RigidBody &body_b_in, const ContactManifold &manifold_in,
                            const WorldSettings &settings, WorldEvents &events) {
    TUMBLE_ASSERT(manifold_in.num_contact_points <= manifold::MAX_CONTACT_POINTS);

    // swap bodies so that body a id < body b id
    RigidBody *body_a_ptr = &body_a_in;
    RigidBody *body_b_ptr = &body_b_in;
    const ContactManifold *manifold_ptr = &manifold_in;
    ContactManifold swapped;
    if (body_a_in.id > body_b_in.id) {
        body_a_ptr = &body_b_in;
        body_b_ptr = &body_a_in;
        swapped = manifold_in;
        manifold::swap_shapes(swapped);
        manifold_ptr = &swapped;
    }
    RigidBody &body_a = *body_a_ptr;
    RigidBody &body_b = *body_b_ptr;
    const ContactManifold &contact_manifold = *manifold_ptr;
    const uint32_t num_points = contact_manifold.num_contact_points;

    // find or create the contact nested under this pair record (every contact of the chain shares the id-sorted body
    // pair, so matching sub-shape ids is enough after the swap above)
    Contacts::Contact *existing_contact =
        contacts::find_contact_in_pair(contacts, pairs, pair_record, contact_manifold.sub_shape_id_a, contact_manifold.sub_shape_id_b);
    Contacts::Contact *contact = existing_contact;
    if (contact == nullptr) {
        contact = contacts::create_contact(contacts, pairs, pair_record, body_a, body_b, contact_manifold.sub_shape_id_a,
                                           contact_manifold.sub_shape_id_b);
    }
    const bool persisted = existing_contact != nullptr;

    // stamp contact as processed this frame (for stale contact cleanup)
    contact->last_processed_frame = contacts.frame_stamp;

    // the manifold the contact was last solved with, which this step's replaces
    Contacts::CachedManifold &write = contact->manifold;
    Contacts::CachedManifold read;
    if (persisted) read = write;

    // rotation matrices for both bodies, transposed for the inverse rotation
    const Mat4f rotation_a = mat4f::from_quat(body_a.quaternion);
    const Mat4f rotation_b = mat4f::from_quat(body_b.quaternion);

    // the world space normal into body b's local space
    const Vec3f world_space_normal = contact_manifold.world_space_normal;
    vec3f::store(write.contact_normal, vec3f::normalize(mat4f::multiply3x3_transposed_vec(rotation_b, world_space_normal)));
    write.num_contact_points = num_points;

    // each body's centre of mass relative to the base offset: the manifold's points go to body space and to moment arms
    // without passing through world space
    const Vec3f base_offset = contact_manifold.base_offset;
    const Vec3f com_minus_base_a = vec3f::subtract(body_a.center_of_mass_position, base_offset);
    const Vec3f com_minus_base_b = vec3f::subtract(body_b.center_of_mass_position, base_offset);

    // world points (for the event) and body-local points: local = rot^T point - rot^T (centre of mass - base offset)
    Float3 positions_a[manifold::MAX_CONTACT_POINTS];
    Float3 positions_b[manifold::MAX_CONTACT_POINTS];
    Float3 local_positions_a[manifold::MAX_CONTACT_POINTS];
    Float3 local_positions_b[manifold::MAX_CONTACT_POINTS];
    for (uint32_t i = 0; i < num_points; i++) {
        vec3f::store(positions_a[i], manifold::get_world_space_contact_point_on_a(contact_manifold, i));
        vec3f::store(positions_b[i], manifold::get_world_space_contact_point_on_b(contact_manifold, i));
        vec3f::store(local_positions_a[i], to_body_space(rotation_a, contact_manifold.relative_contact_points_on_a[i], com_minus_base_a));
        vec3f::store(local_positions_b[i], to_body_space(rotation_b, contact_manifold.relative_contact_points_on_b[i], com_minus_base_b));
    }

    // a contact's materials are its shapes', by sub shape id, as jolt's: what the hits found carries none
    const int32_t material_id_a = shapes::get_shape_material(body_a.shape, contact_manifold.sub_shape_id_a);
    const int32_t material_id_b = shapes::get_shape_material(body_b.shape, contact_manifold.sub_shape_id_b);
    ContactSettings contact_settings = make_contact_settings(contact_constraints, body_a, material_id_a, body_b, material_id_b);
    contact->combined_friction = contact_settings.combined_friction;
    contact->combined_restitution = contact_settings.combined_restitution;

    if (persisted) write.flags |= Contacts::CachedManifoldFlags::MANIFOLD_FLAG_CONTACT_PERSISTED;
    bool kept = true;
    if (events::reports_contacts(events)) {
        const bool would_constrain = !contact_settings.is_sensor && has_dynamic_mass(body_a, body_b, contact_settings);
        const ContactEvent event = make_contact_event(
            contact->contact_index, would_constrain ? (int32_t)contact_constraints.count : -1, body_a, body_b, contact_manifold.sub_shape_id_a,
            contact_manifold.sub_shape_id_b, material_id_a, material_id_b, contact_manifold.world_space_normal,
            contact_manifold.penetration_depth, num_points, positions_a, positions_b);
        kept = events::report_contact(events, persisted, event, contact_settings);
    }
    if (kept && (body_a.observes_contacts || body_b.observes_contacts)) {
        observe_contact(events, body_a, body_b, contact_manifold.sub_shape_id_a, contact_manifold.sub_shape_id_b, positions_a, num_points,
                        contact_manifold.world_space_normal, contact_manifold.penetration_depth);
    }

    // a sensor makes no constraint, and one of the bodies must be dynamic and have mass
    const bool constrained = kept && !contact_settings.is_sensor && has_dynamic_mass(body_a, body_b, contact_settings);

    ContactConstraints::Constraint *constraint = nullptr;
    if (constrained) {
        constraint = begin_contact_constraint(contact_constraints, body_a, body_b, contact->contact_index, world_space_normal, contact_settings);
    }

    if (constraint != nullptr) {
        Vec3f r_as[manifold::MAX_CONTACT_POINTS];
        const float threshold = settings.contacts.contact_point_preserve_lambda_max_dist_sq;

        for (uint32_t i = 0; i < num_points; i++) {
            ContactConstraints::WorldContactPoint &point = constraint->contact_points[i];
            constraint->num_contact_points++;
            const Vec3f position_a = vec3f::load(positions_a[i]);
            const Vec3f position_b = vec3f::load(positions_b[i]);
            vec3f::store(point.anchor_a, vec3f::subtract(position_a, body_a.center_of_mass_position));
            vec3f::store(point.anchor_b, vec3f::subtract(position_b, body_b.center_of_mass_position));
            point.separation = vec3f::dot(vec3f::subtract(position_b, position_a), world_space_normal);

            // a close contact point from last update carries its lambda over (first match wins, both points within the
            // threshold); friction lambdas carry over at manifold level below
            point.normal_lambda = 0.0f;
            if (persisted) {
                for (uint32_t j = 0; j < read.num_contact_points; j++) {
                    const Contacts::CachedContactPoint &cached = read.contact_points[j];
                    if (vec3f::squared_distance(vec3f::load(local_positions_a[i]), vec3f::load(cached.position_1)) <= threshold &&
                        vec3f::squared_distance(vec3f::load(local_positions_b[i]), vec3f::load(cached.position_2)) <= threshold) {
                        point.normal_lambda = cached.normal_lambda;
                        break;
                    }
                }
            }

            r_as[i] = vec3f::subtract(contact_manifold.relative_contact_points_on_a[i], com_minus_base_a);
        }

        if (persisted) {
            set_friction(*constraint, contact_settings, r_as, cached_friction_along(read, constraint->tangent_1),
                         cached_friction_along(read, constraint->tangent_2), read.angular_friction_lambda);
        } else {
            set_friction(*constraint, contact_settings, r_as, 0.0f, 0.0f, 0.0f);
        }

        // the write-side cache for next frame's warm starting; the impulses are updated after solving
        for (uint32_t i = 0; i < num_points; i++) {
            const ContactConstraints::WorldContactPoint &point = constraint->contact_points[i];
            Contacts::CachedContactPoint &cached = write.contact_points[i];
            cached.position_1 = local_positions_a[i];
            cached.position_2 = local_positions_b[i];
            cached.anchor_a = point.anchor_a;
            cached.anchor_b = point.anchor_b;
            cached.normal_lambda = point.normal_lambda;
        }
        mirror_friction_lambdas(write, *constraint);
        contact->solved = *constraint;
        contact->has_solved = true;
        return true;
    }

    // no constraint (a sensor, no dynamic mass): the points still go to the write-side cache, so the next step reports
    // the contact persisted, with no impulses
    contact->has_solved = false;
    for (uint32_t i = 0; i < num_points; i++) {
        Contacts::CachedContactPoint &cached = write.contact_points[i];
        cached.position_1 = local_positions_a[i];
        cached.position_2 = local_positions_b[i];
        vec3f::store(cached.anchor_a, vec3f::subtract(vec3f::load(positions_a[i]), body_a.center_of_mass_position));
        vec3f::store(cached.anchor_b, vec3f::subtract(vec3f::load(positions_b[i]), body_b.center_of_mass_position));
        cached.normal_lambda = 0.0f;
    }
    zero_friction_lambdas(write);
    return false;
}

bool add_contact_constraint_from_cache(ContactConstraints &contact_constraints, Contacts &contacts, RigidBody &body_a,
                                       RigidBody &body_b, Contacts::Contact &contact, WorldEvents &events) {
    // stamp contact as processed this frame (for stale contact cleanup)
    contact.last_processed_frame = contacts.frame_stamp;

    Contacts::CachedManifold &write = contact.manifold;
    const Contacts::CachedManifold &read = write;
    const uint32_t num_points = read.num_contact_points;

    // the cached manifold carries forward as it is; store_applied_impulses overwrites the lambdas once solved
    write.flags |= Contacts::CachedManifoldFlags::MANIFOLD_FLAG_CONTACT_PERSISTED;

    const bool reports = events::reports_contacts(events);
    const bool observed = body_a.observes_contacts || body_b.observes_contacts;
    if (contact.has_solved && !reports && !observed && !body_a.sensor && !body_b.sensor) {
        // the constraint of the last solve with its normal, anchors and impulses; the separations follow the cached
        // body-local points under the current rotations
        if (contact_constraints.count >= contact_constraints.pool.length) contact_constraints.pool.push(ContactConstraints::Constraint());
        ContactConstraints::Constraint &constraint = contact_constraints.pool[contact_constraints.count++];
        constraint = contact.solved;
        constraint.friction = contact.combined_friction;
        constraint.restitution = contact.combined_restitution;
        constraint.inv_mass_a = body_a.motion_type == MotionType::DYNAMIC ? body_a.motion_properties.inv_mass : 0.0f;
        constraint.inv_mass_b = body_b.motion_type == MotionType::DYNAMIC ? body_b.motion_properties.inv_mass : 0.0f;
        constraint.inv_inertia_scale_a = 1.0f;
        constraint.inv_inertia_scale_b = 1.0f;
        constraint.surface_velocity_1 = constraint.surface_velocity_2 = constraint.surface_twist = 0.0f;
        const Mat4f rotation_a = mat4f::from_quat(body_a.quaternion);
        const Mat4f rotation_b = mat4f::from_quat(body_b.quaternion);
        const Vec3f normal = vec3f::load(constraint.normal);
        const Vec3f centre_offset = vec3f::subtract(body_b.center_of_mass_position, body_a.center_of_mass_position);
        for (uint32_t i = 0; i < num_points; i++) {
            const Contacts::CachedContactPoint &cached = read.contact_points[i];
            const Vec3f r_a = mat4f::multiply3x3_vec(rotation_a, vec3f::load(cached.position_1));
            const Vec3f r_b = mat4f::multiply3x3_vec(rotation_b, vec3f::load(cached.position_2));
            constraint.contact_points[i].separation = vec3f::dot(vec3f::add(centre_offset, vec3f::subtract(r_b, r_a)), normal);
        }
        return true;
    }
    contact.has_solved = false;

    const Mat4f rotation_a = mat4f::from_quat(body_a.quaternion);
    const Mat4f rotation_b = mat4f::from_quat(body_b.quaternion);

    // the normal is cached in b's local space
    const Vec3f world_space_normal = vec3f::normalize(mat4f::multiply3x3_vec(rotation_b, vec3f::load(read.contact_normal)));

    ContactSettings contact_settings = {};
    contact_settings.combined_friction = contact.combined_friction;
    contact_settings.combined_restitution = contact.combined_restitution;
    contact_settings.is_sensor = body_a.sensor || body_b.sensor;

    // the anchors keep their world orientation from the last narrowphase, and the separation follows the cached
    // body-local points under the current transforms
    const Vec3f centre_offset = vec3f::subtract(body_b.center_of_mass_position, body_a.center_of_mass_position);
    if (!reports && !observed) {
        if (contact_settings.is_sensor || !has_dynamic_mass(body_a, body_b, contact_settings)) {
            for (uint32_t i = 0; i < num_points; i++) write.contact_points[i].normal_lambda = 0.0f;
            zero_friction_lambdas(write);
            return false;
        }
        ContactConstraints::Constraint &constraint =
            *begin_contact_constraint(contact_constraints, body_a, body_b, contact.contact_index, world_space_normal, contact_settings);
        Vec3f r_as[manifold::MAX_CONTACT_POINTS];
        for (uint32_t i = 0; i < num_points; i++) {
            const Contacts::CachedContactPoint &cached = read.contact_points[i];
            ContactConstraints::WorldContactPoint &point = constraint.contact_points[i];
            r_as[i] = mat4f::multiply3x3_vec(rotation_a, vec3f::load(cached.position_1));
            const Vec3f r_b = mat4f::multiply3x3_vec(rotation_b, vec3f::load(cached.position_2));
            point.anchor_a = cached.anchor_a;
            point.anchor_b = cached.anchor_b;
            point.separation = vec3f::dot(vec3f::add(centre_offset, vec3f::subtract(r_b, r_as[i])), world_space_normal);
            point.normal_lambda = cached.normal_lambda;
        }
        constraint.num_contact_points = num_points;
        set_friction(constraint, contact_settings, r_as, cached_friction_along(read, constraint.tangent_1),
                     cached_friction_along(read, constraint.tangent_2), read.angular_friction_lambda);
        mirror_friction_lambdas(write, constraint);
        contact.solved = constraint;
        contact.has_solved = true;
        return true;
    }

    Float3 positions_a[manifold::MAX_CONTACT_POINTS];
    Float3 positions_b[manifold::MAX_CONTACT_POINTS];
    float separations[manifold::MAX_CONTACT_POINTS];
    Vec3f r_as[manifold::MAX_CONTACT_POINTS];
    for (uint32_t i = 0; i < num_points; i++) {
        const Contacts::CachedContactPoint &cached = read.contact_points[i];
        r_as[i] = mat4f::multiply3x3_vec(rotation_a, vec3f::load(cached.position_1));
        const Vec3f r_b = mat4f::multiply3x3_vec(rotation_b, vec3f::load(cached.position_2));
        separations[i] = vec3f::dot(vec3f::add(centre_offset, vec3f::subtract(r_b, r_as[i])), world_space_normal);
        const Vec3f anchored_a = vec3f::add(vec3f::load(cached.anchor_a), body_a.center_of_mass_position);
        const Vec3f anchored_b = vec3f::add(vec3f::load(cached.anchor_b), body_b.center_of_mass_position);
        const float shift = vec3f::dot(vec3f::subtract(anchored_b, anchored_a), world_space_normal) - separations[i];
        vec3f::store(positions_a[i], vec3f::scale_and_add(anchored_a, world_space_normal, shift));
        vec3f::store(positions_b[i], anchored_b);
    }

    bool kept = true;
    {
        // we don't have the penetration depth anymore: estimate it as the deepest of the points
        float max_penetration = -scalar::FLOAT_MAX;
        for (uint32_t i = 0; i < num_points; i++) max_penetration = scalar::max(max_penetration, -separations[i]);
        const float penetration = num_points == 0 ? 0.0f : max_penetration;
        if (reports) {
            const int32_t material_id_a = shapes::get_shape_material(body_a.shape, contact.sub_shape_id_a);
            const int32_t material_id_b = shapes::get_shape_material(body_b.shape, contact.sub_shape_id_b);
            const bool would_constrain = !contact_settings.is_sensor && has_dynamic_mass(body_a, body_b, contact_settings);
            const ContactEvent event = make_contact_event(
                contact.contact_index, would_constrain ? (int32_t)contact_constraints.count : -1, body_a, body_b, contact.sub_shape_id_a,
                contact.sub_shape_id_b, material_id_a, material_id_b, world_space_normal, penetration, num_points, positions_a, positions_b);
            kept = events::report_contact(events, true, event, contact_settings);
        }
        if (kept && observed) {
            observe_contact(events, body_a, body_b, contact.sub_shape_id_a, contact.sub_shape_id_b, positions_a, num_points,
                            world_space_normal, penetration);
        }
    }
    // a sensor makes no constraint, and one of the bodies must be dynamic and have mass
    const bool constrained = kept && !contact_settings.is_sensor && has_dynamic_mass(body_a, body_b, contact_settings);

    ContactConstraints::Constraint *constraint = nullptr;
    if (constrained) {
        constraint = begin_contact_constraint(contact_constraints, body_a, body_b, contact.contact_index, world_space_normal, contact_settings);
    }

    if (constraint != nullptr) {
        for (uint32_t i = 0; i < num_points; i++) {
            ContactConstraints::WorldContactPoint &point = constraint->contact_points[i];
            constraint->num_contact_points++;
            point.anchor_a = read.contact_points[i].anchor_a;
            point.anchor_b = read.contact_points[i].anchor_b;
            point.separation = separations[i];
            point.normal_lambda = read.contact_points[i].normal_lambda;
        }

        set_friction(*constraint, contact_settings, r_as, cached_friction_along(read, constraint->tangent_1),
                     cached_friction_along(read, constraint->tangent_2), read.angular_friction_lambda);
        mirror_friction_lambdas(write, *constraint);
        contact.solved = *constraint;
        contact.has_solved = true;
        return true;
    }

    // no constraint: the points carried over are kept for persisted semantics, but nothing solves, so the write-side
    // lambdas read zero
    for (uint32_t i = 0; i < num_points; i++) write.contact_points[i].normal_lambda = 0.0f;
    zero_friction_lambdas(write);
    return false;
}

Vec3f world_point_a(const ContactConstraints::Constraint &constraint, const ContactConstraints::WorldContactPoint &point, const Bodies &bodies) {
    return vec3f::add(bodies.pool[constraint.body_index_a]->center_of_mass_position, vec3f::load(point.anchor_a));
}

Vec3f world_point_b(const ContactConstraints::Constraint &constraint, const ContactConstraints::WorldContactPoint &point, const Bodies &bodies) {
    return vec3f::add(bodies.pool[constraint.body_index_b]->center_of_mass_position, vec3f::load(point.anchor_b));
}

void store_applied_impulses(ContactConstraints &contact_constraints, Contacts &contacts) {
    for (uint32_t i = 0; i < contact_constraints.count; i++) {
        const ContactConstraints::Constraint &constraint = contact_constraints.pool[i];
        Contacts::Contact &contact = contacts.contacts[(uint32_t)constraint.contact_index];
        Contacts::CachedManifold &write = contact.manifold;
        ContactConstraints::Constraint &solved = contact.solved;

        // per-point non-penetration impulse
        for (uint32_t j = 0; j < constraint.num_contact_points; j++) {
            write.contact_points[j].normal_lambda = constraint.contact_points[j].normal_lambda;
            solved.contact_points[j].normal_lambda = constraint.contact_points[j].normal_lambda;
        }
        solved.friction_lambda_1 = constraint.friction_lambda_1;
        solved.friction_lambda_2 = constraint.friction_lambda_2;
        solved.twist_lambda = constraint.twist_lambda;

        // manifold-level friction impulses
        mirror_friction_lambdas(write, constraint);
    }
}

}  // namespace contact_constraints

TUMBLE_NAMESPACE_END
