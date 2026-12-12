#include "tumble/physics/ccd.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/transform.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/collision/cast_utils.h"
#include "tumble/physics/collision/narrowphase.h"
#include "tumble/physics/constraints/constraint_part/contact_constraint_part.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/parallel_for.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/physics/world.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace ccd {

void reset_ccd_body(CCD::Body &ccd_body) {
    ccd_body.body_index = ~0u;
    ccd_body.hit_body_index = ~0u;
    ccd_body.delta_position = vec3f::zero();
    ccd_body.contact_normal = vec3f::zero();
    ccd_body.contact_point = vec3f::zero();
    ccd_body.fraction = 1.0f;
    ccd_body.fraction_plus_slop = 1.0f;
    ccd_body.linear_cast_threshold_sq = 0.0f;
    ccd_body.max_penetration = 0.0f;
    ccd_body.contact_settings = ContactSettings();
}

void clear(CCD &ccd, Bodies &bodies, TempAllocator &temp) {
    // unlink the bodies with a ccd record. only those ever point at one, so this stays proportional to the ccd body count
    // rather than the body pool. a body removed between steps has no sim to clear, and one re-created in its slot already
    // reads -1.
    for (uint32_t i = 0; i < ccd.ccd_bodies.length; i++) {
        const RigidBody &body = *bodies.pool[ccd.ccd_bodies[i].body_index];
        if (body.set_index != solver_set::NONE) bodies::sim(bodies, body).ccd_body_index = -1;
    }
    temp_allocator::free_span(temp, ccd.order);
    temp_allocator::free(temp, ccd.ccd_bodies.data, ccd.ccd_body_capacity);
    ccd.ccd_bodies = {};
    ccd.ccd_body_capacity = 0;
    ccd.order = {};
}

AABox compute_swept_aabb(const BodySim &sim, Vec3f displacement) {
    // the body's aabb, and the same translated by the displacement
    const AABox aabb = sim.aabb;
    return aabox::union_(aabb, {vec3f::add(aabb.min, displacement), vec3f::add(aabb.max, displacement)});
}

/** a body's motion still to come this step: a dynamic linear cast body has not moved yet, anything else (kinematic too) has */
static void calculate_body_motion(Vec3f &out, const Bodies &bodies, const RigidBody &body, float delta_time) {
    if (body.motion_type == MotionType::DYNAMIC && bodies::sim(bodies, body).motion.motion_quality == MotionQuality::LINEAR_CAST) {
        out = vec3f::scale(bodies::linear_velocity(bodies, body), delta_time);
        return;
    }
    out = vec3f::zero();
}

/** one ccd body's sweep through the broadphase: the visitor's and the cast collector's state, and the earliest hit */
struct CCDSweep {
    World *world;
    CCD::Body *ccd_body;
    RigidBody *body_a;
    const RigidBody *body_b;
    float delta_time;
    CastShapeSettings cast_settings;
    /** the earliest hit, with the faces the manifold needs */
    CastShapeHit hit;
};

/** the cast collector: keeps the hit that, with the penetration allowance, comes earliest */
static void ccd_add_hit(CastShapeCollector &collector, const CastShapeHit &hit) {
    CCDSweep &sweep = *static_cast<CCDSweep *>(collector.context);
    CCD::Body &ccd_body = *sweep.ccd_body;
    const float fraction = hit.fraction;

    const Vec3f normal = vec3f::normalize(hit.penetration_axis);

    // A cast starting in contact has already spent part of its penetration allowance.
    const float denominator = vec3f::dot(normal, ccd_body.delta_position);
    const float allowance = fraction == 0.0f ? scalar::max(0.0f, ccd_body.max_penetration - hit.penetration_depth) : ccd_body.max_penetration;
    if (denominator <= allowance) return;
    const float fraction_plus_slop = fraction + allowance / denominator;

    // only the earliest hit
    if (fraction_plus_slop >= ccd_body.fraction_plus_slop) return;

    cast_shape::copy_hit(sweep.hit, hit);

    ccd_body.hit_body_index = sweep.body_b->index;
    ccd_body.fraction = fraction;
    ccd_body.fraction_plus_slop = fraction_plus_slop;
    ccd_body.contact_normal = normal;

    // the cast assumed body b still; a linear cast body b has not moved yet, so the hit moves with it to the impact
    Vec3f body_b_motion;
    calculate_body_motion(body_b_motion, sweep.world->bodies, *sweep.body_b, sweep.delta_time);
    body_b_motion = vec3f::scale(body_b_motion, fraction);
    if (vec3f::squared_length(body_b_motion) > 1e-12f) {
        sweep.hit.point_a = vec3f::add(sweep.hit.point_a, body_b_motion);
        sweep.hit.point_b = vec3f::add(sweep.hit.point_b, body_b_motion);
        for (uint32_t i = 0; i < sweep.hit.face_a.num_vertices; i++) sweep.hit.face_a.vertices[i] = vec3f::add(sweep.hit.face_a.vertices[i], body_b_motion);
        for (uint32_t i = 0; i < sweep.hit.face_b.num_vertices; i++) sweep.hit.face_b.vertices[i] = vec3f::add(sweep.hit.face_b.vertices[i], body_b_motion);
    }

    ContactSettings &settings = ccd_body.contact_settings;
    contact_constraints::combine_materials(settings, sweep.world->contact_constraints, *sweep.body_a,
                                           shapes::get_shape_material(sweep.body_a->shape, hit.sub_shape_id_a), *sweep.body_b,
                                           shapes::get_shape_material(sweep.body_b->shape, hit.sub_shape_id_b));
    // ccd supports no sensors; the scales stay 1
    settings.is_sensor = false;

    collector.early_out_fraction = fraction_plus_slop;
}

/** a body the swept bounds reach: the filters, a ray test against its bounds, then the shape cast */
static void visit_ccd_body(BodyVisitor *visitor, const RigidBody *body_b) {
    CCDSweep &sweep = *static_cast<CCDSweep *>(visitor->context);
    World &world = *sweep.world;
    CCD::Body &ccd_body = *sweep.ccd_body;
    RigidBody &body_a = *sweep.body_a;

    if (body_a.index == body_b->index) return;

    // two ccd bodies: the lower body index does the pair
    const int32_t ccd_body_b_index = bodies::sim(world.bodies, *body_b).ccd_body_index;
    if (ccd_body_b_index >= 0 && ccd_body.body_index > world.ccd.ccd_bodies[(uint32_t)ccd_body_b_index].body_index) return;

    if (!filter::should_pair_collide(body_a.collision_groups, body_a.collision_mask, body_b->collision_groups, body_b->collision_mask)) return;
    if (!constraints::should_bodies_collide(world.constraints, body_a, *body_b)) return;

    // ccd supports no sensors
    if (body_b->sensor) return;

    // every dynamic linear cast body counts as moving by velocity * dt, also one below its threshold that already moved
    Vec3f body_b_motion;
    calculate_body_motion(body_b_motion, world.bodies, *body_b, sweep.delta_time);
    const Vec3f relative_displacement = vec3f::subtract(ccd_body.delta_position, body_b_motion);

    if (vec3f::squared_length(relative_displacement) < ccd_body.linear_cast_threshold_sq) return;

    // a ray from a's position along the relative displacement against b's bounds grown by a's half extent. the ray's
    // length is 1, so the slab values and the cap are both sweep fractions
    const BodySim &sim_a = bodies::sim(world.bodies, body_a);
    const BodySim &sim_b = bodies::sim(world.bodies, *body_b);
    const Vec3f extent = vec3f::scale(aabox::size(sim_a.aabb), 0.5f);
    const AABox expanded = aabox::expand_by_extents(sim_b.aabb, extent);
    const Rayf ray = {sim_a.position, relative_displacement, 1.0f};
    if (!cast_utils::ray_hits_box3(ray, expanded)) return;

    sweep.body_b = body_b;
    CastShapeCollector collector = cast_shape::create_collector(CollectorKind::CUSTOM);
    collector.body_id_b = body_b->id;
    collector.custom_add_hit = ccd_add_hit;
    collector.context = &sweep;
    // starts from the visitor's best so far
    collector.early_out_fraction = visitor->early_out_fraction;

    sweep.cast_settings.collide_with_backfaces_triangles = world.settings.narrowphase.collide_with_backfaces;
    sweep.cast_settings.collide_only_with_active_edges = world.settings.narrowphase.collide_only_with_active_edges;
    sweep.cast_settings.active_edge_movement_direction = relative_displacement;

    narrowphase::cast_shape_vs_shape(collector, sweep.cast_settings, body_a.shape, sub_shape::builder(), transform::make(sim_a.position, sim_a.quaternion),
                                     relative_displacement, body_b->shape, sub_shape::builder(), transform::make(sim_b.position, sim_b.quaternion));

    visitor->early_out_fraction = scalar::min(visitor->early_out_fraction, collector.early_out_fraction);
}

/**
 * the contact of a ccd hit: the combined material, and the contact under the pair (made when the broadphase never found
 * it), told to the contact listener. false when the listener rejects it
 */
static bool on_ccd_contact_added(World &world, WorkerContext &worker, RigidBody &body_a, RigidBody &body_b, const ContactManifold &contact_manifold,
                                 ContactSettings &contact_settings) {
    contact_constraints::combine_materials(contact_settings, world.contact_constraints, body_a,
                                           shapes::get_shape_material(body_a.shape, contact_manifold.sub_shape_id_a), body_b,
                                           shapes::get_shape_material(body_b.shape, contact_manifold.sub_shape_id_b));
    contact_settings.is_sensor = body_a.sensor || body_b.sensor;

    // the contact keeps body a's id at most b's, as add_contact_constraint orders them
    RigidBody *ordered_a = &body_a;
    RigidBody *ordered_b = &body_b;
    const ContactManifold *ordered_manifold = &contact_manifold;
    ContactManifold &swapped = worker.narrowphase.ccd_swapped;
    if (body_a.id > body_b.id) {
        ordered_a = &body_b;
        ordered_b = &body_a;
        swapped = contact_manifold;
        manifold::swap_shapes(swapped);
        ordered_manifold = &swapped;
    }

    // ccd can hit a pair the broadphase never found: a real contact implies a real overlapping pair, and the next sweep
    // keeps the contact if the fat bounds overlap or destroys it through the usual cascade
    int32_t contact_index = contacts::find_contact(world.contacts, *ordered_a, *ordered_b);
    if (contact_index == contacts::INVALID_CONTACT_KEY) contact_index = contacts::create_contact(world.contacts, *ordered_a, *ordered_b);
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)contact_index];

    Manifold *record = contacts::find_manifold(world.contacts, contact, ordered_manifold->sub_shape_id_a, ordered_manifold->sub_shape_id_b);
    if (record == nullptr) record = contacts::add_manifold(world.contacts, contact, ordered_manifold->sub_shape_id_a, ordered_manifold->sub_shape_id_b);
    record->last_processed_frame = world.contacts.frame_stamp;

    const uint32_t num_points = ordered_manifold->num_contact_points < manifold::MAX_CONTACT_POINTS ? ordered_manifold->num_contact_points : manifold::MAX_CONTACT_POINTS;
    Float3 points_a[manifold::MAX_CONTACT_POINTS];
    Float3 points_b[manifold::MAX_CONTACT_POINTS];
    for (uint32_t i = 0; i < num_points; i++) {
        vec3f::store(points_a[i], manifold::get_world_space_contact_point_on_a(*ordered_manifold, i));
        vec3f::store(points_b[i], manifold::get_world_space_contact_point_on_b(*ordered_manifold, i));
    }
    const bool kept = contact_constraints::report_manifold(
        world.events.contact_begins, world.events, *record, contact_settings, contact_index, *ordered_a, *ordered_b,
        shapes::get_shape_material(ordered_a->shape, ordered_manifold->sub_shape_id_a),
        shapes::get_shape_material(ordered_b->shape, ordered_manifold->sub_shape_id_b), ordered_manifold->world_space_normal,
        ordered_manifold->penetration_depth, num_points, points_a, points_b);

    if (&body_a != ordered_a) {
        const float inv_mass_scale = contact_settings.inv_mass_scale_1;
        contact_settings.inv_mass_scale_1 = contact_settings.inv_mass_scale_2;
        contact_settings.inv_mass_scale_2 = inv_mass_scale;
        const float inv_inertia_scale = contact_settings.inv_inertia_scale_1;
        contact_settings.inv_inertia_scale_1 = contact_settings.inv_inertia_scale_2;
        contact_settings.inv_inertia_scale_2 = inv_inertia_scale;
    }
    return kept;
}

struct CCDHitRange {
    uint32_t worker;
    uint32_t begin;
    uint32_t end;
};

struct CCDFindContext {
    CCDHitRange *ranges;
    World *world;
    float delta_time;
};

static constexpr uint32_t CCD_BLOCK_SIZE = 4;

static void find_ccd_range(uint32_t begin, uint32_t end, uint32_t worker_index, void *context) {
    const CCDFindContext &find = *static_cast<const CCDFindContext *>(context);
    World &world = *find.world;
    WorkerContext &worker = world.workers[worker_index];
    Filter &body_filter = worker.ccd_filter;

    CCDSweep sweep;
    sweep.world = &world;
    sweep.delta_time = find.delta_time;
    sweep.cast_settings = cast_shape::default_settings();
    sweep.cast_settings.collect_faces = true;
    sweep.cast_settings.return_deepest_point = true;
    sweep.cast_settings.collide_with_backfaces_convex = false;

    for (uint32_t i = begin; i < end; i++) {
        CCD::Body &ccd_body = world.ccd.ccd_bodies[i];
        RigidBody &body_a = *world.bodies.pool[ccd_body.body_index];

        const AABox swept_aabb = ccd::compute_swept_aabb(bodies::sim(world.bodies, body_a), ccd_body.delta_position);

        sweep.ccd_body = &ccd_body;
        sweep.body_a = &body_a;

        BodyVisitor visitor = body_visitor::create(visit_ccd_body, &sweep);
        visitor.early_out_fraction = ccd_body.fraction_plus_slop;

        filter::set_from_layer(body_filter, world.settings.layers, body_a.object_layer, body_a.collision_groups, body_a.collision_mask);
        broadphase::cast_aabb(world.broadphase, world.bodies, swept_aabb, ccd_body.delta_position, body_filter, visitor);

        if (ccd_body.fraction_plus_slop >= 1.0f) continue;

        const CastShapeHit &hit = sweep.hit;
        CCDHit ccd_hit;
        ccd_hit.ccd_index = i;

        ContactManifold &contact_manifold = ccd_hit.manifold;
        manifold::reset(contact_manifold);
        contact_manifold.base_offset = bodies::sim(world.bodies, body_a).center_of_mass_position;
        manifold::manifold_between_two_faces(contact_manifold, hit.point_a, hit.point_b, hit.penetration_axis,
                                             world.settings.ccd.manifold_tolerance, hit.face_a, hit.face_b);
        contact_manifold.sub_shape_id_a = hit.sub_shape_id_a;
        contact_manifold.sub_shape_id_b = hit.sub_shape_id_b;
        contact_manifold.penetration_depth = hit.penetration_depth;
        contact_manifold.world_space_normal = ccd_body.contact_normal;

        if (contact_manifold.num_contact_points > 1) {
            Vec3f average = vec3f::make(0.0f, 0.0f, 0.0f);
            for (uint32_t j = 0; j < contact_manifold.num_contact_points; j++) {
                average = vec3f::add(average, contact_manifold.relative_contact_points_on_b[j]);
            }
            average = vec3f::scale(average, 1.0f / (float)contact_manifold.num_contact_points);
            ccd_hit.contact_point = vec3f::add(contact_manifold.base_offset, average);
        } else {
            ccd_hit.contact_point = hit.point_b;
        }
        worker.ccd_hits.push(ccd_hit);
    }
}

static void find_ccd_blocks(uint32_t begin, uint32_t end, uint32_t worker, void *context) {
    CCDFindContext &find = *static_cast<CCDFindContext *>(context);
    World &world = *find.world;
    const auto &hits = world.workers[worker].ccd_hits;
    const uint32_t count = world.ccd.ccd_bodies.length;
    for (uint32_t block = begin; block < end; block++) {
        const uint32_t first = block * CCD_BLOCK_SIZE;
        const uint32_t size = count - first < CCD_BLOCK_SIZE ? count - first : CCD_BLOCK_SIZE;
        const uint32_t hit_begin = hits.length;
        find_ccd_range(first, first + size, worker, context);
        find.ranges[block] = {worker, hit_begin, hits.length};
    }
}

static void apply_ccd_hits(World &world, const collections::Array<CCDHit> &hits, uint32_t begin, uint32_t end) {
    WorkerContext &first_worker = world.workers[0];
    for (uint32_t i = begin; i < end; i++) {
        const CCDHit &ccd_hit = hits[i];
        CCD::Body &ccd_body = world.ccd.ccd_bodies[ccd_hit.ccd_index];
        RigidBody &body_a = *world.bodies.pool[ccd_body.body_index];
        RigidBody &body_b = *world.bodies.pool[ccd_body.hit_body_index];

        const bool kept = on_ccd_contact_added(world, first_worker, body_a, body_b, ccd_hit.manifold, ccd_body.contact_settings);

        if (!kept || ccd_body.contact_settings.is_sensor) {
            ccd_body.fraction_plus_slop = 1.0f;
            ccd_body.hit_body_index = ~0u;
        } else {
            ccd_body.contact_point = ccd_hit.contact_point;
        }
    }
}

/**
 * each ccd body's earliest hit along its displacement, after velocity integration. the sweeps only read the world, so they
 * run over the workers; the contacts of the hits are made and told to the listener after them, in ccd body order
 */
[[gnu::noinline]] void find_contacts(World &world, float delta_time) {
    CCDFindContext find = {nullptr, &world, delta_time};
    const uint32_t count = world.ccd.ccd_bodies.length;
    if (world.workers.length == 1 || count <= CCD_BLOCK_SIZE || !world.settings.tasks.enqueue_task || !world.settings.tasks.finish_task) {
        find_ccd_range(0, count, 0, &find);
        auto &hits = world.workers[0].ccd_hits;
        apply_ccd_hits(world, hits, 0, hits.length);
        hits.length = 0;
        return;
    }

    const uint32_t blocks = 1 + (count - 1) / CCD_BLOCK_SIZE;
    find.ranges = temp_allocator::allocate<CCDHitRange>(world.temp_allocator, blocks);
    parallel_for_blocks(world, find_ccd_blocks, blocks, &find);
    for (uint32_t i = 0; i < blocks; i++) {
        const CCDHitRange &range = find.ranges[i];
        apply_ccd_hits(world, world.workers[range.worker].ccd_hits, range.begin, range.end);
    }
    for (uint32_t w = 0; w < world.workers.length; w++) world.workers[w].ccd_hits.length = 0;
    temp_allocator::free(world.temp_allocator, find.ranges, blocks);
}

/** the world inverse inertia of a dynamic body at its rotation, scaled by a contact's inverse inertia scale */
static Mat4f scaled_inverse_inertia(const BodySim &sim, float scale) {
    const Mat4f inverse_inertia = motion_properties::get_inverse_inertia_for_rotation(sim.motion, mat4f::from_quat(sim.quaternion));
    return scale == 1.0f ? inverse_inertia : mat4f::multiply_scalar(inverse_inertia, scale);
}

/**
 * the impulse of a ccd contact on its dynamic body a: one velocity iteration of a normal part and, within the friction
 * cone, a friction part
 */
template <MotionType TYPE_B>
static void resolve_ccd_contact(World &world, const CCD::Body &ccd_body, RigidBody &body_a, RigidBody &body_b) {
    constexpr MotionType TYPE_A = MotionType::DYNAMIC;
    Bodies &bodies = world.bodies;
    const BodySim &sim_a = bodies::sim(bodies, body_a);
    const BodySim &sim_b = bodies::sim(bodies, body_b);

    // r1 + u: the contact point relative to a's centre of mass at the impact
    const Vec3f contact_point = ccd_body.contact_point;
    const Vec3f contact_normal = ccd_body.contact_normal;
    const Vec3f body_a_position_at_hit =
        vec3f::scale_and_add(sim_a.center_of_mass_position, ccd_body.delta_position, ccd_body.fraction);
    const Vec3f r1_plus_u = vec3f::subtract(contact_point, body_a_position_at_hit);
    const Vec3f r2 = vec3f::subtract(contact_point, sim_b.center_of_mass_position);

    const Vec3f v1 = bodies::get_velocity_at_point_com(bodies, body_a, r1_plus_u);
    const Vec3f v2 = TYPE_B != MotionType::STATIC ? bodies::get_velocity_at_point_com(bodies, body_b, r2) : vec3f::zero();
    const Vec3f relative_velocity = vec3f::subtract(v2, v1);
    const float normal_velocity = vec3f::dot(relative_velocity, contact_normal);

    const ContactSettings &settings = ccd_body.contact_settings;

    float normal_velocity_bias = 0.0f;
    if (settings.combined_restitution > 0.0f && normal_velocity < -world.settings.solver.min_velocity_for_restitution) {
        normal_velocity_bias = settings.combined_restitution * normal_velocity;
    }

    const float inv_mass_a = settings.inv_mass_scale_1 * sim_a.motion.inv_mass;
    const Mat4f inv_inertia_a = scaled_inverse_inertia(sim_a, settings.inv_inertia_scale_1);
    float inv_mass_b = 0.0f;
    Mat4f inv_inertia_b = mat4f::zero();
    if constexpr (TYPE_B == MotionType::DYNAMIC) {
        inv_mass_b = settings.inv_mass_scale_2 * sim_b.motion.inv_mass;
        inv_inertia_b = scaled_inverse_inertia(sim_b, settings.inv_inertia_scale_2);
    }

    BodyState &state_a = bodies::state(bodies, body_a);
    Vec3f linear_velocity_a = state_a.linear_velocity;
    Vec3f angular_velocity_a = state_a.angular_velocity;
    Vec3f linear_velocity_b = vec3f::zero();
    Vec3f angular_velocity_b = vec3f::zero();
    if constexpr (TYPE_B != MotionType::STATIC) {
        linear_velocity_b = bodies::linear_velocity(bodies, body_b);
        angular_velocity_b = bodies::angular_velocity(bodies, body_b);
    }

    ContactConstraintPart normal_constraint = {};
    contact_constraint_part::calculate_constraint_properties<TYPE_A, TYPE_B>(normal_constraint, inv_mass_a, inv_inertia_a, r1_plus_u, inv_mass_b,
                                                                             inv_inertia_b, r2, contact_normal, normal_velocity_bias);
    contact_constraint_part::solve_velocity_constraint<TYPE_A, TYPE_B>(normal_constraint, linear_velocity_a, angular_velocity_a,
                                                                       linear_velocity_b, angular_velocity_b, inv_mass_a, inv_mass_b,
                                                                       contact_normal, -scalar::FLOAT_MAX, scalar::FLOAT_MAX);

    if (settings.combined_friction > 0.0f) {
        // the tangential velocity, the normal part removed
        const Vec3f tangent_velocity = vec3f::scale_and_add(relative_velocity, contact_normal, -normal_velocity);
        const float tangent_length_sq = vec3f::squared_length(tangent_velocity);
        if (tangent_length_sq > 1e-12f) {
            const Vec3f friction_direction = vec3f::scale(tangent_velocity, 1.0f / scalar::sqrt(tangent_length_sq));

            // the coulomb cone from the normal lambda
            const float max_friction = settings.combined_friction * normal_constraint.total_lambda;

            ContactConstraintPart friction_constraint = {};
            contact_constraint_part::calculate_constraint_properties<TYPE_A, TYPE_B>(
                friction_constraint, inv_mass_a, inv_inertia_a, r1_plus_u, inv_mass_b, inv_inertia_b, r2, friction_direction, 0.0f);
            contact_constraint_part::solve_velocity_constraint<TYPE_A, TYPE_B>(friction_constraint, linear_velocity_a, angular_velocity_a,
                                                                               linear_velocity_b, angular_velocity_b, inv_mass_a, inv_mass_b,
                                                                               friction_direction, -max_friction, max_friction);
        }
    }

    motion_properties::set_linear_velocity(
        sim_a.motion, state_a, motion_properties::apply_translation_dof_constraint(linear_velocity_a, sim_a.motion.allowed_degrees_of_freedom));
    motion_properties::set_angular_velocity(sim_a.motion, state_a, angular_velocity_a);
    if constexpr (TYPE_B == MotionType::DYNAMIC) {
        BodyState &state_b = bodies::state(bodies, body_b);
        motion_properties::set_linear_velocity(
            sim_b.motion, state_b, motion_properties::apply_translation_dof_constraint(linear_velocity_b, sim_b.motion.allowed_degrees_of_freedom));
        motion_properties::set_angular_velocity(sim_b.motion, state_b, angular_velocity_b);
    }
}

static void apply_ccd(World &world, const CCD::Body &ccd_body, RigidBody &body_a, RigidBody &body_b) {
    if (body_a.motion_type != MotionType::DYNAMIC) return;
    switch (body_b.motion_type) {
        case MotionType::STATIC: resolve_ccd_contact<MotionType::STATIC>(world, ccd_body, body_a, body_b); break;
        case MotionType::KINEMATIC: resolve_ccd_contact<MotionType::KINEMATIC>(world, ccd_body, body_a, body_b); break;
        case MotionType::DYNAMIC: resolve_ccd_contact<MotionType::DYNAMIC>(world, ccd_body, body_a, body_b); break;
    }
}

/** a ccd body's place in the order: earliest impact first, the body index breaking ties */
struct CCDOrderEntry {
    uint64_t key;
    uint32_t ccd_body_index;
};

/**
 * the ccd bodies in time of impact order (fraction_plus_slop, which includes the penetration allowance, for stability), as
 * indices into ccd.order so the records and every body's ccd_body_index stay where they are. a non-negative fraction's
 * bits order as the fraction does
 */
void sort_bodies(CCD &ccd, TempAllocator &temp) {
    collections::Span<uint32_t> &order = ccd.order;
    const uint32_t count = ccd.ccd_bodies.length;
    order = temp_allocator::allocate_span<uint32_t>(temp, count);
    collections::Span<CCDOrderEntry> entries = temp_allocator::allocate_span<CCDOrderEntry>(temp, count);
    collections::Span<CCDOrderEntry> scratch = temp_allocator::allocate_span<CCDOrderEntry>(temp, count);
    for (uint32_t i = 0; i < count; i++) {
        const CCD::Body &ccd_body = ccd.ccd_bodies[i];
        entries[i] = {((uint64_t)__builtin_bit_cast(uint32_t, ccd_body.fraction_plus_slop) << 32) | ccd_body.body_index, i};
    }
    const CCDOrderEntry *sorted =
        sort::radix_sort_by(entries.data, scratch.data, count, [](const CCDOrderEntry &entry) { return entry.key; });
    for (uint32_t i = 0; i < count; i++) order[i] = sorted[i].ccd_body_index;
    temp_allocator::free_span(temp, scratch);
    temp_allocator::free_span(temp, entries);
}

/** in time of impact order: each ccd body moves to its impact (or the whole way), with the impulse of its contact */
[[gnu::noinline]] void resolve_contacts(World &world) {
    const collections::Span<uint32_t> order = world.ccd.order;
    for (uint32_t i = 0; i < order.length; i++) {
        CCD::Body &ccd_body = world.ccd.ccd_bodies[order[i]];
        RigidBody &body_a = *world.bodies.pool[ccd_body.body_index];

        if (ccd_body.hit_body_index != ~0u) {
            RigidBody &body_b = *world.bodies.pool[ccd_body.hit_body_index];
            const int32_t ccd_index_b = bodies::sim(world.bodies, body_b).ccd_body_index;
            CCD::Body *ccd_body_b = ccd_index_b >= 0 ? &world.ccd.ccd_bodies[(uint32_t)ccd_index_b] : nullptr;

            // hitting a ccd body earlier than it hits anything itself cancels its own hit (we do the response) and shortens
            // its travel to the time of our impact
            if (ccd_body_b != nullptr && ccd_body_b->fraction > ccd_body.fraction) {
                ccd_body_b->hit_body_index = ~0u;
                ccd_body_b->fraction_plus_slop = ccd_body.fraction;
            }

            // a ccd body that stopped against something else before we reached it is not where we hit it, so there is no
            // response. we still only move to the impact, the last position known to be free
            if (ccd_body_b == nullptr || ccd_body_b->fraction >= ccd_body.fraction) {
                // woken first: its velocity lives in its state, which only an awake body has
                if (bodies::is_sleeping(body_b)) sleep::wake(world, &body_b);
                apply_ccd(world, ccd_body, body_a, body_b);
            }
        }

        // to the impact with the penetration allowance, or as far as an earlier hit by another body allows (only dynamic
        // bodies make ccd bodies, kinematic ones already moved in velocity integration)
        const BodySim &sim_a = bodies::sim(world.bodies, body_a);
        const Vec3f position = vec3f::scale_and_add(sim_a.position, ccd_body.delta_position, ccd_body.fraction_plus_slop);
        bodies::set_transform(world, body_a, position, sim_a.quaternion, false);
    }
}

}  // namespace ccd

TUMBLE_NAMESPACE_END
