#include "tumble/physics/update.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/transform.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body_step.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/collision/cast_utils.h"
#include "tumble/physics/collision/narrowphase.h"
#include "tumble/physics/constraints/constraint_part/contact_constraint_part.h"
#include "tumble/physics/constraints/contact_solver.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace update {


/** the most manifolds the reduction keeps per body pair */
static constexpr uint32_t MAX_REDUCTION_MANIFOLDS = NarrowphaseScratch::MAX_REDUCTION_MANIFOLDS;

/** the body's pose as the narrowphase takes it: the shape origin, unscaled */
static Transform body_transform(const RigidBody &body) { return transform::make(body.position, body.quaternion); }

/** what integrating an active body reads each substep, gathered once a step */
struct BodyMotion {
    Vec3f linear_acceleration;
    Vec3f angular_acceleration;
    float linear_damping;
    float angular_damping;
    float max_linear_velocity;
    float max_angular_velocity;
    uint32_t allowed_degrees_of_freedom;
    bool accelerates;
    bool torqued;
};

/** whether a dynamic body asks for its own iteration counts */
static bool read_motions(World &world, SolverBodies &solver_bodies, BodyMotion *motions, float substep_time) {
    const float gravity_enabled = world.settings.gravity_enabled ? 1.0f : 0.0f;
    const Vec3f gravity = world.settings.gravity;
    uint32_t overrides = 0;
    const bool memo_inertia = world.islands.joints.length > 0;
    for (uint32_t i = 0; i < world.bodies.active_body_count; i++) {
        RigidBody *body = world.bodies.pool[world.bodies.active_body_indices[i]];
        if (memo_inertia) {
            contact_solver::read_solver_body(solver_bodies, i, *body, world.bodies.step_stamp);
        } else {
            contact_solver::read_solver_body(solver_bodies, i, *body);
        }
        const MotionProperties &mp = body->motion_properties;
        BodyMotion &motion = motions[i];
        const bool dynamic = body->motion_type == MotionType::DYNAMIC;
        if (dynamic) overrides |= mp.num_velocity_steps_override | mp.num_position_steps_override;
        motion.accelerates = dynamic && !rigid_body::is_sleeping(*body);
        motion.max_linear_velocity = dynamic ? mp.max_linear_velocity : scalar::INF;
        motion.max_angular_velocity = dynamic ? mp.max_angular_velocity : scalar::INF;
        motion.allowed_degrees_of_freedom = mp.allowed_degrees_of_freedom;
        if (!motion.accelerates) continue;

        const float gravity_scale = gravity_enabled * mp.gravity_factor;
        motion.linear_acceleration = vec3f::scale_and_add(vec3f::scale(vec3f::load(mp.force), mp.inv_mass), gravity, gravity_scale);
        motion.linear_damping = scalar::max(0.0f, 1.0f - mp.linear_damping * substep_time);
        motion.angular_damping = scalar::max(0.0f, 1.0f - mp.angular_damping * substep_time);
        // gravity applies no torque, so most bodies have none and skip it; the vector form rotates t into inertia space and
        // back without building the world inverse inertia
        motion.torqued = mp.torque.x != 0.0f || mp.torque.y != 0.0f || mp.torque.z != 0.0f;
        if (motion.torqued) {
            motion.angular_acceleration = motion_properties::multiply_world_space_inverse_inertia_by_vector(mp, body->quaternion, vec3f::load(mp.torque));
        }
    }
    return overrides != 0;
}

/** integrates forces into velocities (a = F/m + g, v += a dt), applies damping and the velocity clamps and the dof masks */
static void acceleration_integration_update(uint32_t count, const BodyMotion *motions, BodyState *states, float delta_time) {
    for (uint32_t i = 0; i < count; i++) {
        const BodyMotion &motion = motions[i];
        if (!motion.accelerates) continue;
        BodyState &state = states[i];

        // v += a dt, then v *= max(0, 1 - damping dt)
        Vec3f linear_velocity = vec3f::scale_and_add(state.linear_velocity, motion.linear_acceleration, delta_time);
        linear_velocity = vec3f::scale(linear_velocity, motion.linear_damping);
        state.linear_velocity = motion_properties::apply_translation_dof_constraint(
            motion_properties::clamp_length(linear_velocity, motion.max_linear_velocity), motion.allowed_degrees_of_freedom);

        Vec3f angular_velocity = state.angular_velocity;
        if (motion.torqued) angular_velocity = vec3f::scale_and_add(angular_velocity, motion.angular_acceleration, delta_time);
        angular_velocity = vec3f::scale(angular_velocity, motion.angular_damping);
        state.angular_velocity = motion_properties::apply_rotation_dof_constraint(
            motion_properties::clamp_length(angular_velocity, motion.max_angular_velocity), motion.allowed_degrees_of_freedom);
    }
}

[[gnu::noinline]] static void step_begin(World &world, float delta_time) {
    world.step_index++;
    world.delta_time = delta_time;

    world.events.joints.length = 0;
    world.events.observed_contacts.length = 0;
    world.events.woken = 0;

    // a step of no time only brings the broadphase up to date, as jolt's: no collision, no events, the contacts and the
    // queued removals kept for the next step and the forces added for it left to it
    if (delta_time <= 0.0f) {
        broadphase::optimize(world.broadphase, world.bodies);
        return;
    }

    // the contact removals queued by body removal since the last step
    contacts::flush_pending_contact_removed(world.contacts, world.events);

    ccd::clear(world.ccd, world.bodies, world.temp_allocator);
    islands::release(world.islands);
    temp_allocator::grow(world.temp_allocator);

    // the step before's contact constraints
    world.contact_constraints.contact_indices.length = 0;

    // this step's first find_pairs sweeps
    world.pairs.swept = false;

    // a contact is fresh this step iff its last_processed_frame matches
    world.contacts.frame_stamp++;

    // keys the per-step world inverse inertia memo, and never equals STEP_STAMP_NONE
    world.bodies.step_stamp++;
    if (world.bodies.step_stamp == motion_properties::STEP_STAMP_NONE) world.bodies.step_stamp = 0;

    // dirty-gated balanced rebuild, one tree per step (round-robin)
    broadphase::optimize(world.broadphase, world.bodies);
}

[[gnu::noinline]] static void find_pairs(World &world) {
    if (world.delta_time <= 0.0f) return;
    const float speculative_contact_distance = world.settings.narrowphase.speculative_contact_distance;
    if (!world.pairs.swept) {
        pairs::find_colliding_pairs(world.pairs, world.contacts, world.broadphase, world.settings.layers, world.bodies,
                                    world.constraints, speculative_contact_distance, world.events);
    } else {
        // a later call this step: the bodies the narrowphase's contacts woke bring their own pairs
        pairs::find_woken_body_pairs(world.pairs, world.settings.layers, world.bodies, speculative_contact_distance);
    }
}

/** the narrowphase collectors' shared state: the body pair and where its constraints go */
struct NarrowphaseContext {
    World *world;
    RigidBody *body_a;
    RigidBody *body_b;
    int32_t pair_record;
    /** the reduction collector's manifolds in use */
    uint32_t num_manifolds;
    /** Merge compatible normals only when reduction is enabled. */
    bool reduce_across_leaves;
};

static float max_contact_distance(const World &world) {
    return world.settings.narrowphase.speculative_contact_distance + world.settings.narrowphase.manifold_tolerance;
}

static void start_manifold(ContactManifold &m, Vec3f base_offset, Vec3f world_space_normal,
                           const CollideShapeHit &hit) {
    manifold::reset(m);
    m.base_offset = base_offset;
    m.world_space_normal = world_space_normal;
    m.penetration_depth = hit.penetration;
    m.sub_shape_id_a = hit.sub_shape_id_a;
    m.sub_shape_id_b = hit.sub_shape_id_b;
}

/** the hit's contact points, or its faces clipped against each other when it made none */
static void add_hit_points(ContactManifold &m, const CollideShapeHit &hit, float max_contact_distance) {
    if (hit.num_points == 0) {
        manifold::manifold_between_two_faces(m, hit.point_a, hit.point_b, hit.penetration_axis, max_contact_distance, hit.face_a, hit.face_b);
        for (uint32_t i = 0; i < m.num_contact_points; ++i) m.sources[i] = {hit.sub_shape_id_a, hit.sub_shape_id_b, UINT32_MAX, 0};
        return;
    }
    for (uint32_t i = 0; i < hit.num_points && m.num_contact_points < manifold::MAX_CLIPPING_CONTACT_POINTS; i++) {
        m.sources[m.num_contact_points] = {hit.sub_shape_id_a, hit.sub_shape_id_b, hit.has_features ? hit.primitives[i] : UINT32_MAX,
                                           hit.has_features ? hit.features[i] : 0};
        m.relative_contact_points_on_a[m.num_contact_points] = vec3f::add(hit.points_a[i], vec3f::subtract(hit.points_origin, m.base_offset));
        m.relative_contact_points_on_b[m.num_contact_points] = vec3f::add(hit.points_b[i], vec3f::subtract(hit.points_origin, m.base_offset));
        m.num_contact_points++;
    }
}

/** with manifold reduction: the hit's points join the manifold whose first normal it is within the max delta rotation of */
static ContactManifold &manifold_at(NarrowphaseContext &context, uint32_t index) {
    NarrowphaseScratch &scratch = context.world->narrowphase_scratch;
    if (index < NarrowphaseScratch::INLINE_MANIFOLDS) return scratch.manifolds[index];
    return scratch.overflow_manifolds[index - NarrowphaseScratch::INLINE_MANIFOLDS];
}

static void reduction_add_hit(CollideShapeCollector &collector, const CollideShapeHit &hit) {
    NarrowphaseContext &context = *static_cast<NarrowphaseContext *>(collector.context);
    World &world = *context.world;
    NarrowphaseScratch &scratch = world.narrowphase_scratch;
    const Vec3f base_offset = context.body_a->position;
    const float normal_threshold = world.settings.narrowphase.normal_cos_max_delta_rotation;

    Vec3f world_space_normal = vec3f::normalize(hit.penetration_axis);

    // an existing manifold with a similar normal
    int32_t found_index = -1;
    for (uint32_t i = 0; context.reduce_across_leaves && i < context.num_manifolds; i++) {
        if (vec3f::dot(world_space_normal, scratch.first_world_space_normals[i]) >= normal_threshold) {
            found_index = (int32_t)i;
            break;
        }
    }

    if (found_index < 0) {
        if (context.reduce_across_leaves && context.num_manifolds >= MAX_REDUCTION_MANIFOLDS) {
            // full: replace the shallowest manifold if this hit is deeper
            uint32_t shallowest = 0;
            for (uint32_t i = 1; i < context.num_manifolds; i++) {
                if (manifold_at(context, i).penetration_depth < manifold_at(context, shallowest).penetration_depth) shallowest = i;
            }
            if (hit.penetration < manifold_at(context, shallowest).penetration_depth) return;
            found_index = (int32_t)shallowest;
        } else {
            found_index = (int32_t)context.num_manifolds;
            if (context.num_manifolds >= NarrowphaseScratch::INLINE_MANIFOLDS + scratch.overflow_manifolds.length) {
                scratch.overflow_manifolds.push(manifold::create());
            }
            context.num_manifolds++;
        }
        start_manifold(manifold_at(context, found_index), base_offset, world_space_normal, hit);
        if (context.reduce_across_leaves) scratch.first_world_space_normals[found_index] = world_space_normal;
    } else {
        // accumulate the normal, normalised before the constraints are made
        ContactManifold &found = manifold_at(context, found_index);
        found.world_space_normal = vec3f::add(found.world_space_normal, world_space_normal);
    }
    ContactManifold &found = manifold_at(context, found_index);

    // the hit's contact points, appended to the manifold
    ContactManifold &temp = scratch.temp_manifold;
    manifold::reset(temp);
    temp.base_offset = base_offset;
    add_hit_points(temp, hit, max_contact_distance(world));
    for (uint32_t i = 0; i < temp.num_contact_points; i++) {
        if (found.num_contact_points >= manifold::MAX_CLIPPING_CONTACT_POINTS) break;
        found.sources[found.num_contact_points] = temp.sources[i];
        found.relative_contact_points_on_a[found.num_contact_points] = temp.relative_contact_points_on_a[i];
        found.relative_contact_points_on_b[found.num_contact_points] = temp.relative_contact_points_on_b[i];
        found.num_contact_points++;
    }

    found.penetration_depth = scalar::max(found.penetration_depth, hit.penetration);

    // prune past 32 points so the next hit has room (the accumulated normal is not unit yet, so along the first)
    if (found.num_contact_points > 32) manifold::prune_contact_points(found, context.reduce_across_leaves ? scratch.first_world_space_normals[found_index] : vec3f::normalize(found.world_space_normal));
}

/** the reduced manifolds made into contact constraints; whether any was created */
static bool reduction_finalize_and_create_constraints(NarrowphaseContext &context) {
    World &world = *context.world;
    bool constraints_created = false;
    for (uint32_t i = 0; i < context.num_manifolds; i++) {
        ContactManifold &m = manifold_at(context, i);

        // the sum of every merged hit's normal
        m.world_space_normal = vec3f::normalize(m.world_space_normal);

        if (m.num_contact_points > manifold::MAX_CONTACT_POINTS) manifold::prune_contact_points(m, m.world_space_normal);

        if (m.num_contact_points > 0) {
            m.penetration_depth = -scalar::FLOAT_MAX;
            for (uint32_t j = 0; j < m.num_contact_points; ++j) {
                const Vec3f gap = vec3f::subtract(m.relative_contact_points_on_a[j], m.relative_contact_points_on_b[j]);
                m.penetration_depth = scalar::max(m.penetration_depth, vec3f::dot(gap, m.world_space_normal));
            }
            const bool created = contact_constraints::add_contact_constraint(
                world.contact_constraints, world.contacts, world.pairs, context.pair_record, *context.body_a, *context.body_b, m,
                world.settings, world.events);
            constraints_created = constraints_created || created;
        }
    }
    return constraints_created;
}

/** a convex pair's manifold made straight into its contact constraint; whether one was created */
static bool narrowphase_convex_pair(World &world, RigidBody &body_a, RigidBody &body_b, const Transform &transform_a,
                                    const Transform &transform_b, float speculative_distance, int32_t pair_record) {
    LocalManifold local;
    if (!convex::collide_convex_pair(local, body_a.shape, transform_a, body_b.shape, transform_b, speculative_distance,
                                     pairs::get_convex_cache(world.pairs, pair_record, body_a, body_b),
                                     world.narrowphase_scratch.polytopes) ||
        local.count == 0) {
        return false;
    }

    const Mat4f a_in_world = mat4f::from_rotation_translation(transform_a.quaternion, transform_a.position);
    ContactManifold &m = world.narrowphase_scratch.temp_manifold;
    const Vec3f normal = vec3f::normalize(mat4f::multiply3x3_vec(a_in_world, vec3f::load(local.normal)));
    m.base_offset = body_a.position;
    m.world_space_normal = normal;
    m.sub_shape_id_a = sub_shape::EMPTY_SUB_SHAPE_ID;
    m.sub_shape_id_b = sub_shape::EMPTY_SUB_SHAPE_ID;
    float deepest = local.points[0].separation;
    const uint32_t count = local.count < manifold::MAX_CLIPPING_CONTACT_POINTS ? local.count : manifold::MAX_CLIPPING_CONTACT_POINTS;
    for (uint32_t i = 0; i < count; i++) {
        const Vec3f middle = mat4f::multiply3x3_vec(a_in_world, vec3f::load(local.points[i].point));
        m.sources[i] = {m.sub_shape_id_a, m.sub_shape_id_b, 0, local.points[i].feature_id};
        const float half = 0.5f * local.points[i].separation;
        m.relative_contact_points_on_a[i] = vec3f::scale_and_add(middle, normal, -half);
        m.relative_contact_points_on_b[i] = vec3f::scale_and_add(middle, normal, half);
        deepest = scalar::min(deepest, local.points[i].separation);
    }
    m.num_contact_points = count;
    m.penetration_depth = -deepest;
    if (m.num_contact_points > manifold::MAX_CONTACT_POINTS) manifold::prune_contact_points(m, m.world_space_normal);

    return contact_constraints::add_contact_constraint(world.contact_constraints, world.contacts, world.pairs, pair_record, body_a, body_b, m,
                                                       world.settings, world.events);
}

/**
 * the narrowphase of one body pair: collides the shapes and makes contact constraints from the manifolds; whether any
 * constraint was created.
 *
 * the collision runs in world space and each shape pair handler moves into a shape's local space, so the manifolds keep
 * their precision; the constraints take centre of mass local points.
 */
static bool narrowphase_pair(World &world, RigidBody &body_a, RigidBody &body_b, int32_t pair_record) {
    const WorldSettings::Narrowphase &narrowphase_settings = world.settings.narrowphase;
    const bool edge_removal = body_a.enhanced_internal_edge_removal || body_b.enhanced_internal_edge_removal;
    if (!edge_removal && shapes::collide_fn(body_a.shape->type, body_b.shape->type) == convex::collide_convex_vs_convex) {
        const float speculative_distance = body_a.sensor || body_b.sensor ? 0.0f : narrowphase_settings.speculative_contact_distance;
        return narrowphase_convex_pair(world, body_a, body_b, body_transform(body_a), body_transform(body_b), speculative_distance, pair_record);
    }

    CollideShapeSettings settings = collide_shape::default_settings();
    settings.relative_witnesses = true;
    settings.collect_faces = edge_removal;
    settings.collide_with_backfaces = narrowphase_settings.collide_with_backfaces;
    settings.collision_tolerance = narrowphase_settings.collision_tolerance;
    settings.collide_only_with_active_edges = narrowphase_settings.collide_only_with_active_edges;
    settings.internal_edge_removal_vertex_tolerance_sq = narrowphase_settings.internal_edge_removal_vertex_tolerance_sq;
    // the active edges direction from the relative linear velocity
    settings.active_edge_movement_direction = vec3f::subtract(body_a.motion_properties.linear_velocity, body_b.motion_properties.linear_velocity);
    settings.max_separation_distance = body_a.sensor || body_b.sensor ? 0.0f : narrowphase_settings.speculative_contact_distance;
    if (shapes::collide_fn(body_a.shape->type, body_b.shape->type) == triangle_mesh::collide_convex_vs_triangle_mesh) {
        settings.mesh_cache = &pairs::get_mesh_cache(world.pairs, pair_record);
    }

    const bool use_manifold_reduction =
        narrowphase_settings.use_manifold_reduction && body_a.use_manifold_reduction && body_b.use_manifold_reduction;

    NarrowphaseContext context = {&world, &body_a, &body_b, pair_record, 0, use_manifold_reduction};
    CollideShapeCollector collector = collide_shape::create_collector(CollectorKind::CUSTOM);
    collector.body_id_b = body_b.id;
    collector.custom_add_hit = reduction_add_hit;
    collector.context = &context;

    const Transform transform_a = body_transform(body_a);
    const Transform transform_b = body_transform(body_b);
    if (edge_removal) {
        narrowphase::collide_shape_vs_shape_with_internal_edge_removal(collector, settings, body_a.shape, sub_shape::builder(), transform_a,
                                                                       body_b.shape, sub_shape::builder(), transform_b);
    } else {
        narrowphase::collide_shape_vs_shape(collector, settings, body_a.shape, sub_shape::builder(), transform_a, body_b.shape,
                                            sub_shape::builder(), transform_b);
    }

    return reduction_finalize_and_create_constraints(context);
}

/**
 * the pair from last step's cached manifolds instead of the narrowphase: true when neither body moved enough relative to
 * the other since the pair's last narrowphase. A handled manifold may produce no constraint (e.g. a sensor).
 */
static bool get_contacts_from_cache(World &world, const RigidBody &body_a, const RigidBody &body_b, int32_t pair_record,
                                    bool &any_constraints_created) {
    // a pair whose last contact died must not cache-hit into reconstructing zero contacts: on wake the record survives
    // with its pose cache valid but its chain emptied, so the narrowphase must run clean
    if (world.pairs.first_contact[(uint32_t)pair_record] == contacts::INVALID_CONTACT_KEY) return false;
    if (!pairs::can_recycle(world.pairs.pose_cache[(uint32_t)pair_record], body_a, body_b, world.settings.narrowphase.contact_recycle_distance)) {
        return false;
    }

    // every contact of the chain rebuilt from its read side cache
    int32_t contact_index = world.pairs.first_contact[(uint32_t)pair_record];
    while (contact_index != contacts::INVALID_CONTACT_KEY) {
        Contacts::Contact &contact = world.contacts.contacts[(uint32_t)contact_index];
        const int32_t next_index = contact.next_in_pair;

        if (contact.constraint.num_contact_points > 0) {
            // the contact stores body a's id at most b's; passing the bodies that way round makes the build's swap a no-op
            RigidBody &ordered_a = *world.bodies.pool[contact.body_index_a];
            RigidBody &ordered_b = *world.bodies.pool[contact.body_index_b];
            any_constraints_created |= contact_constraints::add_contact_constraint_from_cache(
                world.contact_constraints, world.contacts, ordered_a, ordered_b, contact, world.events);
        }

        contact_index = next_index;
    }

    return true;
}

static PairEvent make_pair_event(const RigidBody &more_active, const RigidBody &less_active, int32_t pair_record) {
    const bool swap = more_active.motion_type > less_active.motion_type ||
                      (more_active.motion_type == less_active.motion_type && less_active.id < more_active.id);
    const RigidBody &a = swap ? less_active : more_active;
    const RigidBody &b = swap ? more_active : less_active;
    return {a.index, b.index, a.id, b.id, a.user_data, b.user_data, pair_record};
}

[[gnu::noinline]] static void narrowphase(World &world) {
    if (world.delta_time <= 0.0f) return;
    const bool use_body_pair_cache = world.settings.narrowphase.use_body_pair_contact_cache;
    const collections::Array<Pairs::CollidingPair> &colliding_pairs = world.pairs.colliding_pairs;
    const uint32_t colliding_pair_count = colliding_pairs.length;
    ContactListener *listener = world.events.listener;
    const OnBodyPairValidate validate_pair = listener != nullptr ? listener->on_body_pair_validate : nullptr;

    // a later call this step picks up where the last stopped, at the pairs find_pairs added since
    for (uint32_t i = world.pairs.narrowphase_index; i < colliding_pair_count; i++) {
        const int32_t pair_record = colliding_pairs[i].pair_record;
        RigidBody *body_a = world.bodies.pool[colliding_pairs[i].body_index_a];
        RigidBody *body_b = world.bodies.pool[colliding_pairs[i].body_index_b];

        if (validate_pair != nullptr && !validate_pair(*listener, make_pair_event(*body_a, *body_b, pair_record))) {
            if (world.pairs.first_contact[(uint32_t)pair_record] != contacts::INVALID_CONTACT_KEY) {
                contacts::destroy_pair_chain(world.contacts, world.pairs, pair_record, world.events, false);
            }
            continue;
        }

        // body a has the higher motion type (dynamic trumps kinematic), so the collision runs in the space of a moving body,
        // which avoids accuracy problems testing a very large static object against a small dynamic one; the lower id
        // first when the motion types are the same
        if (body_a->motion_type < body_b->motion_type || (body_a->motion_type == body_b->motion_type && body_b->id < body_a->id)) {
            RigidBody *temp = body_a;
            body_a = body_b;
            body_b = temp;
        }

        // a convex pair with no contacts whose shapes cannot reach each other has nothing to collide
        if (world.pairs.first_contact[(uint32_t)pair_record] == contacts::INVALID_CONTACT_KEY && body_a->convex_reach >= 0.0f &&
            body_b->convex_reach >= 0.0f && !body_a->enhanced_internal_edge_removal && !body_b->enhanced_internal_edge_removal &&
            shapes::collide_fn(body_a->shape->type, body_b->shape->type) == convex::collide_convex_vs_convex) {
            const float speculative_distance = body_a->sensor || body_b->sensor ? 0.0f : world.settings.narrowphase.speculative_contact_distance;
            const float reach = body_a->convex_reach + body_b->convex_reach + speculative_distance;
            if (vec3f::squared_length(vec3f::subtract(body_b->position, body_a->position)) > reach * reach) continue;
        }

        // the body pair contact cache: a pair that barely moved relative to itself since the last narrowphase reuses its
        // manifolds, skipping the collision (and the per step jitter of the penetration axis that perturbs friction in stacks)
        bool pair_handled = false;
        bool any_constraints_created = false;
        const bool pair_cacheable = use_body_pair_cache && body_a->caches_pairs && body_b->caches_pairs;
        const Pairs::PoseCache &pose_cache = world.pairs.pose_cache[(uint32_t)pair_record];
        const bool has_contacts = world.pairs.first_contact[(uint32_t)pair_record] != contacts::INVALID_CONTACT_KEY;
        const bool senses = body_a->sensor || body_b->sensor;
        const bool reduce = world.settings.narrowphase.use_manifold_reduction && body_a->use_manifold_reduction && body_b->use_manifold_reduction;
        if (pair_cacheable && pose_cache.valid && pose_cache.reduced == reduce) {
            if (has_contacts) {
                pair_handled = get_contacts_from_cache(world, *body_a, *body_b, pair_record, any_constraints_created);
            } else if (!pose_cache.touching && !senses) {
                // a pair the last narrowphase found apart stays apart while it moves less than the speculative distance
                const float recycle_distance = scalar::min(world.settings.narrowphase.contact_recycle_distance,
                                                           world.settings.narrowphase.speculative_contact_distance);
                pair_handled = pairs::can_recycle(pose_cache, *body_a, *body_b, recycle_distance);
            }
        }

        if (!pair_handled) {
            // Fresh manifolds replace the geometry associated with the old pose, even if a listener makes them sensors.
            world.pairs.pose_cache[(uint32_t)pair_record].valid = false;
            world.pairs.pose_cache[(uint32_t)pair_record].reduced = reduce;
            any_constraints_created = narrowphase_pair(world, *body_a, *body_b, pair_record);
        }

        // the cache keeps the relative pose of the last fresh narrowphase, refreshed only when the narrowphase ran: a hit
        // carries the old pose forward so the threshold measures the total drift since then, not since the last step
        if (pair_cacheable && !pair_handled && any_constraints_created) pairs::set_cache(world.pairs, pair_record, *body_a, *body_b, true);

        // a contact constraint wakes the sleeping dynamic bodies
        if (any_constraints_created) {
            if (body_a->motion_type == MotionType::DYNAMIC && rigid_body::is_sleeping(*body_a)) rigid_body::wake(world, body_a);
            if (body_b->motion_type == MotionType::DYNAMIC && rigid_body::is_sleeping(*body_b)) rigid_body::wake(world, body_b);
        }

        // contacts not stamped this step (sub shapes no longer colliding); a cache hit stamped every one
        if (!pair_handled) contacts::destroy_stale_contacts_in_pair(world.contacts, world.pairs, pair_record, world.events);

        if (pair_cacheable && !pair_handled && !any_constraints_created && !senses &&
            world.pairs.first_contact[(uint32_t)pair_record] == contacts::INVALID_CONTACT_KEY) {
            pairs::set_cache(world.pairs, pair_record, *body_a, *body_b, false);
        }
    }

    world.pairs.narrowphase_index = colliding_pair_count;

    // the bodies its contacts woke: the next find_pairs brings their pairs
    const uint32_t active_body_count = world.bodies.active_body_count;
    world.events.woken = world.pairs.swept && active_body_count > world.pairs.active_read_index ? active_body_count - world.pairs.active_read_index : 0;
}

/**
 * wakes the sleeping bodies of active user constraints: enabled, with a body awake and a body dynamic. bodies joined by
 * constraints sleep together, and a wake spreads through a chain one step at a time
 */
static void wake_bodies_in_user_constraints(World &world) {
    for (uint32_t type = 0; type < constraint_id::CONSTRAINT_TYPE_COUNT; type++) {
        Constraints::Pool &pool = world.constraints.pools[type];
        if (pool.stride == 0) continue;
        for (uint32_t i = 0; i < pool.count; i++) {
            const ConstraintBase &constraint = *constraints::base_at(pool, i);
            if (constraint.pooled || !constraint.enabled) continue;

            RigidBody *body_a = world.bodies.pool[constraint.body_index_a];
            RigidBody *body_b = world.bodies.pool[constraint.body_index_b];

            // a static body is never active: a sleeping body jointed to one stays asleep
            const bool has_active_body = rigid_body::is_active(*body_a) || rigid_body::is_active(*body_b);
            const bool has_dynamic_body = body_a->motion_type == MotionType::DYNAMIC || body_b->motion_type == MotionType::DYNAMIC;
            if (has_active_body && has_dynamic_body) {
                if (body_a->motion_type == MotionType::DYNAMIC && rigid_body::is_sleeping(*body_a)) rigid_body::wake(world, body_a);
                if (body_b->motion_type == MotionType::DYNAMIC && rigid_body::is_sleeping(*body_b)) rigid_body::wake(world, body_b);
            }
        }
    }
}

static bool wakes_a_body(const RigidBody &body_a, const RigidBody &body_b) {
    return (body_a.motion_type == MotionType::DYNAMIC && rigid_body::is_sleeping(body_a)) ||
           (body_b.motion_type == MotionType::DYNAMIC && rigid_body::is_sleeping(body_b));
}

/**
 * the joints to solve, in creation order, each prepared and its sleeping flag updated; whether one asks for its own
 * iteration counts. with may_wake, a joint that would wake a body stops the collection: the bodies of every user
 * constraint are woken, `woke` is set, and the caller collects again without waking
 */
static bool collect_joints(World &world, const JointContext &context, bool may_wake, bool &woke) {
    collections::Array<ConstraintId> &joints = world.islands.joints;
    joints.length = 0;
    joints.reserve(world.constraints.list.length);
    uint32_t overrides = 0;
    woke = false;
    for (uint32_t i = 0; i < world.constraints.list.length; i++) {
        ConstraintBase &constraint = *constraints::get(world.constraints, world.constraints.list[i]);
        const RigidBody &body_a = *world.bodies.pool[constraint.body_index_a];
        const RigidBody &body_b = *world.bodies.pool[constraint.body_index_b];
        const bool has_active_body = rigid_body::is_active(body_a) || rigid_body::is_active(body_b);
        constraint.sleeping = !has_active_body;
        if (!constraint.enabled || !has_active_body) continue;
        if (body_a.motion_type != MotionType::DYNAMIC && body_b.motion_type != MotionType::DYNAMIC) continue;
        if (may_wake && wakes_a_body(body_a, body_b)) {
            wake_bodies_in_user_constraints(world);
            woke = true;
            return false;
        }
        joints.data[joints.length++] = constraint.id;
        overrides |= constraint.num_velocity_steps_override | constraint.num_position_steps_override;
        constraints::prepare_joint(world.bodies, constraint, context);
    }
    return overrides != 0;
}

static void build_step_islands(World &world) {
    islands::prepare(world.islands, world.bodies, world.constraints, world.contact_constraints.contact_indices.length);
    islands::link_contact_constraints(world.islands, world.contact_constraints, world.contacts, world.bodies);
    islands::link_joints(world.islands, world.constraints, world.bodies);
    islands::finalize(world.islands, world.temp_allocator, world.bodies, world.constraints, world.settings);
}

void build_islands(World &world) { build_step_islands(world); }

/** integrates velocities into each body's motion this step, which finish_positions moves it by */
static void integrate_positions(uint32_t count, const BodyMotion *motions, BodyState *states, float substep_time) {
    for (uint32_t i = 0; i < count; i++) {
        const BodyMotion &motion = motions[i];
        BodyState &state = states[i];
        state.linear_velocity = motion_properties::clamp_length(state.linear_velocity, motion.max_linear_velocity);
        state.angular_velocity = motion_properties::clamp_length(state.angular_velocity, motion.max_angular_velocity);

        const Quatf spin = {v4f::set_lane<3>(vec3f::scale(state.angular_velocity, 0.5f * substep_time).v, 0.0f)};
        state.rotation = quatf::normalize({v4f::add(state.rotation.v, quatf::multiply(spin, state.rotation).v)});
        state.position = vec3f::scale_and_add(state.position, state.linear_velocity, substep_time);
    }
}

/**
 * moves each active body by its motion this step. a dynamic linear cast body moving further than its threshold only
 * rotates here and becomes a ccd body; the ccd resolution moves it
 */
[[gnu::noinline]] static void finish_positions(World &world, const BodyState *states) {
    for (uint32_t i = 0; i < world.bodies.active_body_count; i++) {
        RigidBody *body = world.bodies.pool[world.bodies.active_body_indices[i]];
        MotionProperties &mp = body->motion_properties;
        mp.linear_velocity = states[i].linear_velocity;
        mp.angular_velocity = states[i].angular_velocity;
        const Vec3f displacement = states[i].position;
        const Quatf rotated = quatf::normalize(quatf::multiply(states[i].rotation, body->quaternion));

        if (mp.motion_quality == MotionQuality::LINEAR_CAST && body->motion_type == MotionType::DYNAMIC && !body->sensor) {
            const float inner_radius = shapes::get_shape_inner_radius(body->shape);
            const float threshold = world.settings.ccd.linear_cast_threshold * inner_radius;
            if (vec3f::squared_length(displacement) > threshold * threshold) {
                CCD::Body ccd_body;
                ccd::reset_ccd_body(ccd_body);
                ccd_body.body_index = body->index;
                ccd_body.hit_body_index = ~0u;
                ccd_body.delta_position = displacement;
                ccd_body.fraction = 1.0f;
                ccd_body.fraction_plus_slop = 1.0f;
                ccd_body.linear_cast_threshold_sq = threshold * threshold;
                ccd_body.max_penetration =
                    scalar::min(world.settings.solver.penetration_slop, world.settings.ccd.linear_cast_max_penetration * inner_radius);
                world.ccd.ccd_bodies.data[world.ccd.ccd_bodies.length++] = ccd_body;
                body->ccd_body_index = (int32_t)(world.ccd.ccd_bodies.length - 1);

                // Rotate around the centre of mass before casting its pending translation.
                const Vec3f offset = vec3f::transform_quat(body->shape->center_of_mass, rotated);
                rigid_body::set_transform(world, body, vec3f::subtract(body->center_of_mass_position, offset), rotated, false);
                continue;
            }
        }

        body->quaternion = rotated;
        rigid_body_step::add_position_step(body, displacement);
        rigid_body_step::derive_transform(body);
        islands::finish_body(world.islands, body, world.broadphase, world.pairs, world.settings, world.delta_time, true);
    }
    broadphase::refit(world.broadphase);
}

/** a body's motion still to come this step: a dynamic linear cast body has not moved yet, anything else (kinematic too) has */
static void calculate_body_motion(Vec3f &out, const RigidBody &body, float delta_time) {
    if (body.motion_type == MotionType::DYNAMIC && body.motion_properties.motion_quality == MotionQuality::LINEAR_CAST) {
        out = vec3f::scale(body.motion_properties.linear_velocity, delta_time);
        return;
    }
    out = vec3f::zero();
}

/** one ccd body's sweep through the broadphase: the visitor's and the cast collector's state, and the earliest hit */
struct CCDSweep {
    World *world;
    CCD::Body *ccd_body;
    RigidBody *body_a;
    RigidBody *body_b;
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
    ccd_body.sub_shape_id_1 = hit.sub_shape_id_a;
    ccd_body.sub_shape_id_2 = hit.sub_shape_id_b;

    // the cast assumed body b still; a linear cast body b has not moved yet, so the hit moves with it to the impact
    Vec3f body_b_motion;
    calculate_body_motion(body_b_motion, *sweep.body_b, sweep.delta_time);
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
static void visit_ccd_body(BodyVisitor *visitor, RigidBody *body_b) {
    CCDSweep &sweep = *static_cast<CCDSweep *>(visitor->context);
    World &world = *sweep.world;
    CCD::Body &ccd_body = *sweep.ccd_body;
    RigidBody &body_a = *sweep.body_a;

    if (body_a.index == body_b->index) return;

    // two ccd bodies: the lower body index does the pair
    const int32_t ccd_body_b_index = body_b->ccd_body_index;
    if (ccd_body_b_index >= 0 && ccd_body.body_index > world.ccd.ccd_bodies[(uint32_t)ccd_body_b_index].body_index) return;

    if (!filter::should_pair_collide(body_a.collision_groups, body_a.collision_mask, body_b->collision_groups, body_b->collision_mask)) return;
    if (!constraints::should_bodies_collide(world.constraints, body_a, *body_b)) return;

    // ccd supports no sensors
    if (body_b->sensor) return;

    // every dynamic linear cast body counts as moving by velocity * dt, also one below its threshold that already moved
    Vec3f body_b_motion;
    calculate_body_motion(body_b_motion, *body_b, sweep.delta_time);
    const Vec3f relative_displacement = vec3f::subtract(ccd_body.delta_position, body_b_motion);

    if (vec3f::squared_length(relative_displacement) < ccd_body.linear_cast_threshold_sq) return;

    // a ray from a's position along the relative displacement against b's bounds grown by a's half extent. the ray's
    // length is 1, so the slab values and the cap are both sweep fractions
    const Vec3f extent = vec3f::scale(aabox::size(body_a.aabb), 0.5f);
    const AABox expanded = aabox::expand_by_extents(body_b->aabb, extent);
    const Rayf ray = {body_a.position, relative_displacement, 1.0f};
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

    narrowphase::cast_shape_vs_shape(collector, sweep.cast_settings, body_a.shape, sub_shape::builder(), body_transform(body_a),
                                     relative_displacement, body_b->shape, sub_shape::builder(), body_transform(*body_b));

    visitor->early_out_fraction = scalar::min(visitor->early_out_fraction, collector.early_out_fraction);
}

/**
 * the contact of a ccd hit: the combined material, and the contact under the pair (made when the broadphase never found
 * it), told to the contact listener. false when the listener rejects it
 */
static bool on_ccd_contact_added(World &world, RigidBody &body_a, RigidBody &body_b, const ContactManifold &contact_manifold,
                                 ContactSettings &contact_settings) {
    contact_constraints::combine_materials(contact_settings, world.contact_constraints, body_a,
                                           shapes::get_shape_material(body_a.shape, contact_manifold.sub_shape_id_a), body_b,
                                           shapes::get_shape_material(body_b.shape, contact_manifold.sub_shape_id_b));
    contact_settings.is_sensor = body_a.sensor || body_b.sensor;

    // the contact keeps body a's id at most b's, as add_contact_constraint orders them
    RigidBody *ordered_a = &body_a;
    RigidBody *ordered_b = &body_b;
    const ContactManifold *ordered_manifold = &contact_manifold;
    ContactManifold &swapped = world.narrowphase_scratch.temp_manifold;
    if (body_a.id > body_b.id) {
        ordered_a = &body_b;
        ordered_b = &body_a;
        swapped = contact_manifold;
        manifold::swap_shapes(swapped);
        ordered_manifold = &swapped;
    }

    // ccd can hit a pair the broadphase never found: a real contact implies a real overlapping pair, and the next sweep
    // keeps the record if the fat bounds overlap or destroys it through the usual cascade
    int32_t record = pairs::find_pair_record(world.pairs, *ordered_a, *ordered_b);
    if (record == pairs::INVALID_PAIR_KEY) record = pairs::add_pair_record(world.pairs, *ordered_a, *ordered_b);
    if (record == pairs::INVALID_PAIR_KEY) return true;

    Contacts::Contact *contact = contacts::find_contact_in_pair(world.contacts, world.pairs, record, ordered_manifold->sub_shape_id_a,
                                                                ordered_manifold->sub_shape_id_b);
    const bool persisted = contact != nullptr;
    if (!persisted) {
        contact = contacts::create_contact(world.contacts, world.pairs, record, *ordered_a, *ordered_b, ordered_manifold->sub_shape_id_a,
                                           ordered_manifold->sub_shape_id_b);
    }
    contact->last_processed_frame = world.contacts.frame_stamp;

    const Vec3f first_point_a =
        ordered_manifold->num_contact_points > 0 ? manifold::get_world_space_contact_point_on_a(*ordered_manifold, 0) : vec3f::zero();
    if (events::reports_contacts(world.events)) {
        ContactEvent event;
        event.contact_index = contact->contact_index;
        event.constraint_index = -1;
        event.body_index_a = ordered_a->index;
        event.body_index_b = ordered_b->index;
        event.body_id_a = ordered_a->id;
        event.body_id_b = ordered_b->id;
        event.user_data_a = ordered_a->user_data;
        event.user_data_b = ordered_b->user_data;
        event.sub_shape_id_a = ordered_manifold->sub_shape_id_a;
        event.sub_shape_id_b = ordered_manifold->sub_shape_id_b;
        event.material_id_a = shapes::get_shape_material(ordered_a->shape, ordered_manifold->sub_shape_id_a);
        event.material_id_b = shapes::get_shape_material(ordered_b->shape, ordered_manifold->sub_shape_id_b);
        event.normal = ordered_manifold->world_space_normal;
        event.penetration = ordered_manifold->penetration_depth;
        event.num_points = ordered_manifold->num_contact_points < manifold::MAX_CONTACT_POINTS ? ordered_manifold->num_contact_points : manifold::MAX_CONTACT_POINTS;
        for (uint32_t i = 0; i < manifold::MAX_CONTACT_POINTS; i++) {
            event.points_a[i] = i < event.num_points ? manifold::get_world_space_contact_point_on_a(*ordered_manifold, i) : vec3f::zero();
            event.points_b[i] = i < event.num_points ? manifold::get_world_space_contact_point_on_b(*ordered_manifold, i) : vec3f::zero();
        }
        if (!events::report_contact(world.events, persisted, event, contact_settings)) return false;
    }

    if (ordered_a->observes_contacts || ordered_b->observes_contacts) {
        world.events.observed_contacts.push({ordered_a->index, ordered_b->index, ordered_manifold->sub_shape_id_a,
                                             ordered_manifold->sub_shape_id_b, first_point_a, ordered_manifold->world_space_normal,
                                             ordered_manifold->penetration_depth});
    }
    return true;
}

/** each ccd body's earliest hit along its displacement, after velocity integration */
[[gnu::noinline]] static void find_ccd_contacts(World &world, float delta_time) {
    Filter &body_filter = world.ccd.body_filter;

    CCDSweep sweep;
    sweep.world = &world;
    sweep.delta_time = delta_time;
    sweep.cast_settings = cast_shape::default_settings();
    sweep.cast_settings.collect_faces = true;
    sweep.cast_settings.return_deepest_point = true;
    sweep.cast_settings.collide_with_backfaces_convex = false;

    for (uint32_t i = 0; i < world.ccd.ccd_bodies.length; i++) {
        CCD::Body &ccd_body = world.ccd.ccd_bodies[i];
        RigidBody &body_a = *world.bodies.pool[ccd_body.body_index];

        const AABox swept_aabb = ccd::compute_swept_aabb(body_a, ccd_body.delta_position);

        sweep.ccd_body = &ccd_body;
        sweep.body_a = &body_a;

        BodyVisitor visitor = body_visitor::create(visit_ccd_body, &sweep);
        visitor.early_out_fraction = ccd_body.fraction_plus_slop;

        filter::set_from_body(body_filter, world.settings.layers, &body_a);
        broadphase::cast_aabb(world.broadphase, world.bodies, swept_aabb, ccd_body.delta_position, body_filter, visitor);

        if (ccd_body.fraction_plus_slop < 1.0f) {
            RigidBody &body_b = *world.bodies.pool[ccd_body.hit_body_index];
            const CastShapeHit &hit = sweep.hit;

            // points by clipping, keeping face points within the manifold tolerance of the hit; relative to a's centre
            // of mass at the start of the sweep
            ContactManifold &contact_manifold = world.narrowphase_scratch.manifolds[0];
            manifold::reset(contact_manifold);
            contact_manifold.base_offset = body_a.center_of_mass_position;
            manifold::manifold_between_two_faces(contact_manifold, hit.point_a, hit.point_b, hit.penetration_axis,
                                                 world.settings.narrowphase.manifold_tolerance, hit.face_a, hit.face_b);
            contact_manifold.sub_shape_id_a = hit.sub_shape_id_a;
            contact_manifold.sub_shape_id_b = hit.sub_shape_id_b;
            contact_manifold.penetration_depth = hit.penetration_depth;
            contact_manifold.world_space_normal = ccd_body.contact_normal;

            // not pruned: every clipped point counts towards the mean below
            const bool kept = on_ccd_contact_added(world, body_a, body_b, contact_manifold, ccd_body.contact_settings);

            if (!kept || ccd_body.contact_settings.is_sensor) {
                ccd_body.fraction_plus_slop = 1.0f;
                ccd_body.hit_body_index = ~0u;
            } else if (contact_manifold.num_contact_points > 1) {
                // the mean of the points gives the same impulse as applying it at every point
                Vec3f average = vec3f::make(0.0f, 0.0f, 0.0f);
                for (uint32_t j = 0; j < contact_manifold.num_contact_points; j++) {
                    average = vec3f::add(average, contact_manifold.relative_contact_points_on_b[j]);
                }
                average = vec3f::scale(average, 1.0f / (float)contact_manifold.num_contact_points);
                ccd_body.contact_point = vec3f::add(contact_manifold.base_offset, average);
            } else {
                ccd_body.contact_point = hit.point_b;
            }
        }
    }

}

/** the world inverse inertia of a dynamic body at its rotation, scaled by a contact's inverse inertia scale */
static Mat4f scaled_inverse_inertia(const RigidBody &body, float scale) {
    const Mat4f inverse_inertia =
        motion_properties::get_inverse_inertia_for_rotation(body.motion_properties, mat4f::from_quat(body.quaternion));
    return scale == 1.0f ? inverse_inertia : mat4f::multiply_scalar(inverse_inertia, scale);
}

/**
 * the impulse of a ccd contact on its dynamic body a: one velocity iteration of a normal part and, within the friction
 * cone, a friction part
 */
template <MotionType TYPE_B>
static void resolve_ccd_contact(World &world, const CCD::Body &ccd_body, RigidBody &body_a, RigidBody &body_b) {
    constexpr MotionType TYPE_A = MotionType::DYNAMIC;

    // r1 + u: the contact point relative to a's centre of mass at the impact
    const Vec3f contact_point = ccd_body.contact_point;
    const Vec3f contact_normal = ccd_body.contact_normal;
    const Vec3f body_a_position_at_hit =
        vec3f::scale_and_add(body_a.center_of_mass_position, ccd_body.delta_position, ccd_body.fraction);
    const Vec3f r1_plus_u = vec3f::subtract(contact_point, body_a_position_at_hit);
    const Vec3f r2 = vec3f::subtract(contact_point, body_b.center_of_mass_position);

    const Vec3f v1 = rigid_body::get_velocity_at_point_com(&body_a, r1_plus_u);
    const Vec3f v2 = TYPE_B != MotionType::STATIC ? rigid_body::get_velocity_at_point_com(&body_b, r2) : vec3f::zero();
    const Vec3f relative_velocity = vec3f::subtract(v2, v1);
    const float normal_velocity = vec3f::dot(relative_velocity, contact_normal);

    const ContactSettings &settings = ccd_body.contact_settings;

    float normal_velocity_bias = 0.0f;
    if (settings.combined_restitution > 0.0f && normal_velocity < -world.settings.ccd.min_velocity_for_restitution) {
        normal_velocity_bias = settings.combined_restitution * normal_velocity;
    }

    const float inv_mass_a = settings.inv_mass_scale_1 * body_a.motion_properties.inv_mass;
    const Mat4f inv_inertia_a = scaled_inverse_inertia(body_a, settings.inv_inertia_scale_1);
    float inv_mass_b = 0.0f;
    Mat4f inv_inertia_b = mat4f::zero();
    if constexpr (TYPE_B == MotionType::DYNAMIC) {
        inv_mass_b = settings.inv_mass_scale_2 * body_b.motion_properties.inv_mass;
        inv_inertia_b = scaled_inverse_inertia(body_b, settings.inv_inertia_scale_2);
    }

    Vec3f linear_velocity_a = body_a.motion_properties.linear_velocity;
    Vec3f angular_velocity_a = body_a.motion_properties.angular_velocity;
    Vec3f linear_velocity_b = vec3f::zero();
    Vec3f angular_velocity_b = vec3f::zero();
    if constexpr (TYPE_B != MotionType::STATIC) {
        linear_velocity_b = body_b.motion_properties.linear_velocity;
        angular_velocity_b = body_b.motion_properties.angular_velocity;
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
        body_a.motion_properties,
        motion_properties::apply_translation_dof_constraint(linear_velocity_a, body_a.motion_properties.allowed_degrees_of_freedom));
    motion_properties::set_angular_velocity(body_a.motion_properties, angular_velocity_a);
    if constexpr (TYPE_B == MotionType::DYNAMIC) {
        motion_properties::set_linear_velocity(
            body_b.motion_properties,
            motion_properties::apply_translation_dof_constraint(linear_velocity_b, body_b.motion_properties.allowed_degrees_of_freedom));
        motion_properties::set_angular_velocity(body_b.motion_properties, angular_velocity_b);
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
static void sort_ccd_bodies(CCD &ccd, TempAllocator &temp) {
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
[[gnu::noinline]] static void resolve_ccd_contacts(World &world) {
    const collections::Span<uint32_t> order = world.ccd.order;
    for (uint32_t i = 0; i < order.length; i++) {
        CCD::Body &ccd_body = world.ccd.ccd_bodies[order[i]];
        RigidBody &body_a = *world.bodies.pool[ccd_body.body_index];

        if (ccd_body.hit_body_index != ~0u) {
            RigidBody &body_b = *world.bodies.pool[ccd_body.hit_body_index];
            CCD::Body *ccd_body_b = body_b.ccd_body_index >= 0 ? &world.ccd.ccd_bodies[(uint32_t)body_b.ccd_body_index] : nullptr;

            // hitting a ccd body earlier than it hits anything itself cancels its own hit (we do the response) and shortens
            // its travel to the time of our impact
            if (ccd_body_b != nullptr && ccd_body_b->fraction > ccd_body.fraction) {
                ccd_body_b->hit_body_index = ~0u;
                ccd_body_b->fraction_plus_slop = ccd_body.fraction;
            }

            // a ccd body that stopped against something else before we reached it is not where we hit it, so there is no
            // response. we still only move to the impact, the last position known to be free
            if (ccd_body_b == nullptr || ccd_body_b->fraction >= ccd_body.fraction) {
                apply_ccd(world, ccd_body, body_a, body_b);
                if (rigid_body::is_sleeping(body_b)) rigid_body::wake(world, &body_b);
            }
        }

        // to the impact with the penetration allowance, or as far as an earlier hit by another body allows (only dynamic
        // bodies make ccd bodies, kinematic ones already moved in velocity integration)
        const Vec3f position = vec3f::scale_and_add(body_a.position, ccd_body.delta_position, ccd_body.fraction_plus_slop);
        rigid_body::set_transform(world, &body_a, position, body_a.quaternion, false);
    }
}

struct SolveSet {
    uint32_t push_passes;
    uint32_t relax_passes;
    uint32_t first_contact;
    uint32_t num_contacts;
    uint32_t first_joint;
    uint32_t num_joints;
    uint32_t group_joint_start[contact_solver::GRAPH_GROUP_COUNT + 1];
    ContactSolver contacts;
};

static uint32_t solve_set_of(collections::Span<SolveSet> sets, uint32_t &num_sets, const Islands::Island &island) {
    for (uint32_t s = 0; s < num_sets; s++) {
        if (sets[s].push_passes == island.num_position_steps && sets[s].relax_passes == island.num_velocity_steps) return s;
    }
    SolveSet &set = sets[num_sets];
    set = {};
    set.push_passes = island.num_position_steps;
    set.relax_passes = island.num_velocity_steps;
    return num_sets++;
}

static collections::Span<const Constraints::JointRef> joints_of(const SolveSet &set, collections::Span<Constraints::JointRef> joints_by_group, uint32_t group) {
    return {joints_by_group.data + set.first_joint + set.group_joint_start[group], set.group_joint_start[group + 1] - set.group_joint_start[group]};
}

static void colour_joints(World &world, SolveSet &set, collections::Span<ConstraintId> joints_in_set_order, collections::Span<uint32_t> joint_groups,
                          collections::Span<Constraints::JointRef> joints_by_group) {
    for (uint32_t i = set.first_joint; i < set.first_joint + set.num_joints; i++) {
        const ConstraintBase &joint = *constraints::get(world.constraints, joints_in_set_order[i]);
        joint_groups[i] = contact_solver::colour_group(set.contacts, joint.body_a, joint.body_b);
        set.group_joint_start[joint_groups[i] + 1]++;
    }
    for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) set.group_joint_start[group + 1] += set.group_joint_start[group];
    uint32_t fill[contact_solver::GRAPH_GROUP_COUNT];
    for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) fill[group] = set.first_joint + set.group_joint_start[group];
    for (uint32_t i = set.first_joint; i < set.first_joint + set.num_joints; i++) {
        const ConstraintId id = joints_in_set_order[i];
        joints_by_group[fill[joint_groups[i]]++] = {constraints::get(world.constraints, id), constraint_id::type(id)};
    }
}

[[gnu::noinline]] static void solve(World &world) {
    const float delta_time = world.delta_time;
    if (delta_time <= 0.0f) return;

    const WorldSettings::Solver &solver_settings = world.settings.solver;
    const float warm_start_ratio = solver_settings.warm_starting ? 1.0f : 0.0f;
    world.previous_time_step = delta_time;

    const uint32_t substeps = solver_settings.substeps > 0 ? solver_settings.substeps : 1;
    const float substep_time = delta_time / (float)substeps;
    const float inv_substep_time = 1.0f / substep_time;
    world.constraints.inv_substep_time = inv_substep_time;

    JointContext joint_context = {nullptr, world.bodies.active_body_count, world.bodies.step_stamp, substep_time, inv_substep_time,
                                  solver_settings.warm_starting};
    bool woke;
    bool joints_overridden = collect_joints(world, joint_context, true, woke);
    if (woke) {
        joint_context.static_slot = world.bodies.active_body_count;
        joints_overridden = collect_joints(world, joint_context, false, woke);
    }

    world.ccd.ccd_body_capacity = world.bodies.active_body_count;
    world.ccd.ccd_bodies = {temp_allocator::allocate<CCD::Body>(world.temp_allocator, world.ccd.ccd_body_capacity), 0};

    const uint32_t active_body_count = world.bodies.active_body_count;
    SolverBodies solver_bodies;
    contact_solver::read_inactive_bodies(solver_bodies, world.temp_allocator, world.bodies, world.contact_constraints, world.contacts);
    BodyState *states = solver_bodies.states.data;
    BodyMotion *motions = temp_allocator::allocate<BodyMotion>(world.temp_allocator, active_body_count);
    const bool bodies_overridden = read_motions(world, solver_bodies, motions, substep_time);

    const bool by_island = bodies_overridden || joints_overridden;
    if (by_island) build_step_islands(world);
    const uint32_t num_islands = by_island ? world.islands.islands.length : 1;
    const uint32_t total_contacts = world.contact_constraints.contact_indices.length;
    const uint32_t total_joints = world.islands.joints.length;

    collections::Span<SolveSet> sets = temp_allocator::allocate_span<SolveSet>(world.temp_allocator, num_islands);
    collections::Span<uint32_t> island_sets = temp_allocator::allocate_span<uint32_t>(world.temp_allocator, num_islands);
    collections::Span<uint32_t> contact_order = temp_allocator::allocate_span<uint32_t>(world.temp_allocator, total_contacts);
    collections::Span<ConstraintId> joints_in_set_order = temp_allocator::allocate_span<ConstraintId>(world.temp_allocator, total_joints);
    uint32_t num_sets = 0;
    if (by_island) {
        for (uint32_t i = 0; i < num_islands; i++) {
            const Islands::Island &island = islands::sorted_island(world.islands, i);
            island_sets[i] = solve_set_of(sets, num_sets, island);
            sets[island_sets[i]].num_contacts += island.num_contacts;
            sets[island_sets[i]].num_joints += island.num_constraints;
        }
        for (uint32_t s = 1; s < num_sets; s++) {
            sets[s].first_contact = sets[s - 1].first_contact + sets[s - 1].num_contacts;
            sets[s].first_joint = sets[s - 1].first_joint + sets[s - 1].num_joints;
        }
        for (uint32_t s = 0; s < num_sets; s++) {
            sets[s].num_contacts = 0;
            sets[s].num_joints = 0;
        }
        for (uint32_t i = 0; i < num_islands; i++) {
            const Islands::Island &island = islands::sorted_island(world.islands, i);
            SolveSet &set = sets[island_sets[i]];
            const collections::Span<uint32_t> island_contacts = islands::contacts_of(world.islands, island);
            const collections::Span<ConstraintId> island_joints = islands::constraints_of(world.islands, island);
            constraints::sort_constraint_ids(world.constraints, island_joints);
            for (uint32_t j = 0; j < island_contacts.length; j++) contact_order[set.first_contact + set.num_contacts + j] = island_contacts[j];
            for (uint32_t j = 0; j < island_joints.length; j++) joints_in_set_order[set.first_joint + set.num_joints + j] = island_joints[j];
            set.num_contacts += island_contacts.length;
            set.num_joints += island_joints.length;
        }
    } else {
        SolveSet &set = sets[num_sets++];
        set = {};
        set.push_passes = solver_settings.position_iterations;
        set.relax_passes = solver_settings.velocity_iterations;
        set.num_contacts = total_contacts;
        set.num_joints = total_joints;
        for (uint32_t i = 0; i < total_contacts; i++) contact_order[i] = i;
        for (uint32_t i = 0; i < total_joints; i++) joints_in_set_order[i] = world.islands.joints[i];
    }

    const float contact_hertz = scalar::min(solver_settings.contact_hertz, 0.125f * inv_substep_time);
    const Softness contact_softness = softness::make(contact_hertz, solver_settings.contact_damping_ratio, substep_time);
    const Softness static_softness = softness::make(2.0f * contact_hertz, 0.5f * solver_settings.contact_damping_ratio, substep_time);

    joint_context.states = states;

    collections::Span<uint32_t> joint_groups = temp_allocator::allocate_span<uint32_t>(world.temp_allocator, total_joints);
    collections::Span<Constraints::JointRef> joints_by_group = temp_allocator::allocate_span<Constraints::JointRef>(world.temp_allocator, total_joints);
    for (uint32_t s = 0; s < num_sets; s++) {
        SolveSet &set = sets[s];
        contact_solver::begin_colouring(set.contacts, world.temp_allocator, world.bodies);
        colour_joints(world, set, joints_in_set_order, joint_groups, joints_by_group);
        contact_solver::prepare(set.contacts, world.temp_allocator, world.contact_constraints, world.contacts, world.bodies, solver_bodies,
                                collections::Span<const uint32_t>(contact_order.data + set.first_contact, set.num_contacts), warm_start_ratio,
                                contact_softness, static_softness, world.settings.narrowphase.speculative_contact_distance);
    }

    for (uint32_t substep = 0; substep < substeps; substep++) {
        world.bodies.step_stamp++;
        if (world.bodies.step_stamp == motion_properties::STEP_STAMP_NONE) world.bodies.step_stamp = 0;

        acceleration_integration_update(active_body_count, motions, states, substep_time);

        for (uint32_t s = 0; s < num_sets; s++) {
            SolveSet &set = sets[s];
            for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) {
                constraints::warm_start_joints(joints_of(set, joints_by_group, group), joint_context);
                if (substep > 0 || warm_start_ratio > 0.0f) contact_solver::warm_start(set.contacts, group);
            }
        }

        for (uint32_t s = 0; s < num_sets; s++) {
            SolveSet &set = sets[s];
            for (uint32_t pass = 0; pass < set.push_passes; pass++) {
                for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) {
                    constraints::solve_joints(joints_of(set, joints_by_group, group), joint_context, true);
                    contact_solver::push(set.contacts, group, inv_substep_time, solver_settings.contact_push_max_velocity);
                }
            }
        }

        integrate_positions(active_body_count, motions, states, substep_time);

        for (uint32_t s = 0; s < num_sets; s++) {
            SolveSet &set = sets[s];
            for (uint32_t pass = 0; pass < set.relax_passes; pass++) {
                for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) {
                    constraints::solve_joints(joints_of(set, joints_by_group, group), joint_context, false);
                    contact_solver::relax(set.contacts, group, inv_substep_time);
                }
            }
        }
    }

    for (uint32_t s = 0; s < num_sets; s++) {
        for (uint32_t i = 0; i < solver_settings.restitution_iterations; i++) {
            contact_solver::apply_restitution(sets[s].contacts, inv_substep_time, solver_settings.min_velocity_for_restitution);
        }
        contact_solver::store_impulses(sets[s].contacts, world.contacts);
    }
    constraints::append_joint_events(world.constraints, joints_in_set_order, world.events.joints);

    contact_solver::write_inactive_velocities(solver_bodies, world.bodies);
    for (uint32_t s = num_sets; s-- > 0;) contact_solver::release(sets[s].contacts, world.temp_allocator);
    temp_allocator::free_span(world.temp_allocator, joints_by_group);
    temp_allocator::free_span(world.temp_allocator, joint_groups);
    temp_allocator::free_span(world.temp_allocator, joints_in_set_order);
    temp_allocator::free_span(world.temp_allocator, contact_order);
    temp_allocator::free_span(world.temp_allocator, island_sets);
    temp_allocator::free_span(world.temp_allocator, sets);
    islands::begin_finish(world.islands, world.bodies);
    finish_positions(world, states);
    temp_allocator::free(world.temp_allocator, motions, active_body_count);
    contact_solver::release_bodies(solver_bodies, world.temp_allocator);

    find_ccd_contacts(world, delta_time);
    sort_ccd_bodies(world.ccd, world.temp_allocator);
    resolve_ccd_contacts(world);

    for (uint32_t i = 0; i < world.ccd.ccd_bodies.length; i++) {
        RigidBody *body = world.bodies.pool[world.ccd.ccd_bodies[i].body_index];
        rigid_body_step::derive_transform(body);
        islands::finish_body(world.islands, body, world.broadphase, world.pairs, world.settings, delta_time, false);
    }
    if (world.settings.sleeping.allow_sleeping && world.islands.num_sleepy > 0) {
        build_step_islands(world);
        islands::mark_awake(world.islands);
        islands::sleep_islands(world.islands, world.bodies, world.settings);
    }
}

void step(World &world, float delta_time) {
    step_begin(world, delta_time);
    do {
        find_pairs(world);
        narrowphase(world);
    } while (world.events.woken > 0);
    solve(world);
}

}  // namespace update

TUMBLE_NAMESPACE_END
