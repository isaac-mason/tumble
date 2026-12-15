#include "tumble/physics/update.h"

#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/transform.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body_step.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/collision/narrowphase.h"
#include "tumble/physics/collision/linear_angular_cast.h"
#include "tumble/physics/constraints/contact_solver.h"
#include "tumble/physics/parallel_for.h"
#include "tumble/physics/stage_runner.h"
#include "tumble/physics/shapes/container.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/shapes.h"

TUMBLE_NAMESPACE_BEGIN

namespace update {


/** the body's pose as the narrowphase takes it: the shape origin, unscaled */
static Transform body_transform(const Bodies &bodies, const RigidBody &body) {
    const BodySim &sim = bodies::sim(bodies, body);
    return transform::make(sim.position, sim.quaternion);
}

/** what integrating an awake body reads each substep, worked out once a step */
struct BodyMotion {
    Vec3f linear_acceleration;
    Vec3f angular_acceleration;
    Vec3f inertia;
    float linear_damping;
    float angular_damping;
    float max_linear_velocity;
    float max_angular_velocity;
    uint32_t allowed_degrees_of_freedom;
    bool accelerates;
    bool torqued;
    bool gyroscopic;
};

/** the awake bodies' stages of the solve over a range of them, a body at a time on whichever worker holds it */
struct BodyStage {
    World *world;
    BodyMotion *motions;
    contact_solver::SolverBody *solver_bodies;
    BodyState *states;
    float substep_time;
};

constexpr uint32_t COLLIDE_MIN_RANGE = 20;

static bool prepare_gyroscopic_inertia(Vec3f &inertia, Vec3f inverse_inertia) {
    if (!v4f::all_true(v4f::gt(inverse_inertia.v, v4f::zero()))) return false;
    inertia = vec3f::inverse(inverse_inertia);
    const float mean = vec3f::reduce_sum(inertia) / 3.0f;
    const float deviation = vec3f::squared_length(vec3f::subtract(inertia, vec3f::splat(mean)));
    constexpr float isotropic_inertia_tolerance = 0.2f;
    return 2.0f * deviation > 3.0f * isotropic_inertia_tolerance * isotropic_inertia_tolerance * mean * mean;
}

static void read_motion_range(BodyStage &stage, uint32_t begin, uint32_t end) {
    const World &world = *stage.world;
    BodyMotion *motions = stage.motions;
    const float substep_time = stage.substep_time;
    const float gravity_enabled = world.settings.gravity_enabled ? 1.0f : 0.0f;
    const Vec3f gravity = world.settings.gravity;
    const collections::Array<BodySim> &sims = bodies::awake_sims(world.bodies);
    for (uint32_t i = begin; i < end; i++) {
        body_state::clear_motion(stage.states[i]);
        const BodySim &sim = sims[i];
        const RigidBody *body = world.bodies.pool[sim.body_index];
        const MotionProperties &mp = sim.motion;
        contact_solver::read_body(stage.solver_bodies[i], mp, body->motion_type);
        BodyMotion &motion = motions[i];
        const bool dynamic = body->motion_type == MotionType::DYNAMIC;
        motion.accelerates = dynamic;
        motion.max_linear_velocity = dynamic ? mp.max_linear_velocity : scalar::INF;
        motion.max_angular_velocity = dynamic ? mp.max_angular_velocity : scalar::INF;
        motion.allowed_degrees_of_freedom = mp.allowed_degrees_of_freedom;
        if (!motion.accelerates) continue;

        const float gravity_scale = gravity_enabled * mp.gravity_factor;
        motion.linear_acceleration = vec3f::scale_and_add(vec3f::scale(vec3f::load(mp.force), mp.inv_mass), gravity, gravity_scale);
        motion.linear_damping = scalar::max(0.0f, 1.0f - mp.linear_damping * substep_time);
        motion.angular_damping = scalar::max(0.0f, 1.0f - mp.angular_damping * substep_time);
        motion.gyroscopic = prepare_gyroscopic_inertia(motion.inertia, mp.inv_inertia_diagonal);
        // gravity applies no torque, so most bodies have none and skip it; the vector form rotates t into inertia space and
        // back without building the world inverse inertia
        motion.torqued = mp.torque.x != 0.0f || mp.torque.y != 0.0f || mp.torque.z != 0.0f;
        if (motion.torqued) {
            motion.angular_acceleration = motion_properties::multiply_world_space_inverse_inertia_by_vector(mp, sim.quaternion, vec3f::load(mp.torque));
        }
    }
}

static Vec3f integrate_gyroscopic_torque(const BodySim &sim, Quatf delta_rotation, Vec3f inertia, Vec3f angular_velocity, float h) {
    const Quatf rotation = quatf::multiply(delta_rotation, sim.quaternion);
    const Mat4f principal = mat4f::from_quat(quatf::multiply(rotation, sim.motion.inertia_rotation));
    const Vec3f omega = mat4f::multiply3x3_transposed_vec(principal, angular_velocity);
    const float wx = vec3f::x(omega), wy = vec3f::y(omega), wz = vec3f::z(omega);
    const float ix = vec3f::x(inertia), iy = vec3f::y(inertia), iz = vec3f::z(inertia);
    const float dx = h * (iz - iy), dy = h * (ix - iz), dz = h * (iy - ix);
    const Vec3f residual = vec3f::make(dx * wy * wz, dy * wz * wx, dz * wx * wy);
    const Vec3f jx = vec3f::make(ix, dy * wz, dz * wy);
    const Vec3f jy = vec3f::make(dx * wz, iy, dz * wx);
    const Vec3f jz = vec3f::make(dx * wy, dy * wx, iz);
    const Vec3f row_x = vec3f::cross(jy, jz);
    const float determinant = vec3f::dot(jx, row_x);
    if (scalar::abs(determinant) > 1000.0f * scalar::FLOAT_MIN_NORMAL) {
        const Vec3f row_y = vec3f::cross(jz, jx);
        const Vec3f row_z = vec3f::cross(jx, jy);
        const Vec3f correction = vec3f::make(vec3f::dot(row_x, residual), vec3f::dot(row_y, residual), vec3f::dot(row_z, residual));
        return mat4f::multiply3x3_vec(principal, vec3f::subtract(omega, vec3f::scale(correction, 1.0f / determinant)));
    }
    return mat4f::multiply3x3_vec(principal, omega);
}

static void acceleration_integration_range(const BodyStage &stage, uint32_t begin, uint32_t end) {
    const BodyMotion *motions = stage.motions;
    const collections::Array<BodySim> &sims = bodies::awake_sims(stage.world->bodies);
    BodyState *states = stage.states;
    const float delta_time = stage.substep_time;
    for (uint32_t i = begin; i < end; i++) {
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
        if (motion.gyroscopic) {
            angular_velocity = integrate_gyroscopic_torque(sims[i], state.rotation, motion.inertia, angular_velocity, delta_time);
        }
        state.angular_velocity = motion_properties::apply_rotation_dof_constraint(
            motion_properties::clamp_length(angular_velocity, motion.max_angular_velocity), motion.allowed_degrees_of_freedom);
    }
}

[[gnu::noinline]] static void step_begin(World &world, float delta_time) {
    world.step_index++;
    world.delta_time = delta_time;

    world.events.joints.length = 0;
    world.events.contact_begins.length = 0;
    world.events.contact_ends.length = 0;

    // a zero-duration step preserves contacts, pending removals and accumulated forces.
    if (delta_time <= 0.0f) {
        broadphase::finish_additions(world.broadphase, world.bodies);
        return;
    }

    contacts::flush_pending_contact_removed(world.contacts, world.events);

    ccd::clear(world.ccd, world.bodies, world.temp_allocator);
    temp_allocator::grow(world.temp_allocator);

    world.contact_constraints.rows.length = 0;

    contacts::begin_step(world.contacts);
}

struct StepTimer {
    uint64_t (*clock_ns)();
    uint64_t previous;

    void finish(uint64_t &duration) {
        if (clock_ns) {
            const uint64_t now = clock_ns();
            duration = now - previous;
            previous = now;
        }
    }
};

[[gnu::noinline]] static void update_pairs(World &world, StepTimer &timer) {
    const float distance = world.settings.narrowphase.speculative_contact_distance;
    pairs::discover_pairs(world, distance);
    timer.finish(world.profile.pair_discovery);
    pairs::add_found_pairs(world.pairs, world.contacts, world.bodies);
    timer.finish(world.profile.add_found_pairs);
    pairs::sweep_pairs(world, distance);
    timer.finish(world.profile.pair_sweep);
}

/**
 * the narrowphase of one body pair: collides the shapes into manifolds of the pair, each into the contact's manifold it
 * continues, built into constraints; whether any constraint was created.
 *
 * the shapes' pair functions work in world space and move into a shape's local space, so the manifolds keep their
 * precision; the points are relative to body a's position.
 */
static bool narrowphase_pair(CollideOutput &output, World &world, NarrowphaseScratch &scratch, RigidBody &body_a, RigidBody &body_b, int32_t contact_index) {
    const WorldSettings::Narrowphase &narrowphase_settings = world.settings.narrowphase;
    const CollidePairFn fn = shapes::pair_fn(body_a.shape->type, body_b.shape->type);
    if (fn == nullptr) return false;

    pair::clear(scratch.pair);
    const Transform transform_a = body_transform(world.bodies, body_a);
    const Transform transform_b = body_transform(world.bodies, body_b);
    PairContext context = pair::create(scratch.pair, transform_a.position);
    context.polytopes = scratch.polytopes;
    context.merge = narrowphase_settings.use_manifold_reduction && body_a.use_manifold_reduction && body_b.use_manifold_reduction;
    context.merge_cos = narrowphase_settings.normal_cos_max_delta_rotation;
    if (fn == convex::collide_pair_convex_vs_convex) {
        context.convex_cache = &contacts::get_convex_cache(world.contacts, contact_index, body_a, body_b);
    } else if (fn == container::collide_pair_container<false> || fn == container::collide_pair_container<true>) {
        if (body_a.caches_pairs && body_b.caches_pairs) context.leaf_cache = &contacts::get_leaf_cache(world.contacts, contact_index);
    }

    CollideShapeSettings settings = collide_shape::default_settings();
    settings.relative_witnesses = true;
    settings.collide_with_backfaces = narrowphase_settings.collide_with_backfaces;
    settings.internal_edge_removal_vertex_tolerance_sq = narrowphase_settings.internal_edge_removal_vertex_tolerance_sq;
    settings.collision_tolerance = narrowphase_settings.collision_tolerance;
    settings.collide_only_with_active_edges = narrowphase_settings.collide_only_with_active_edges;
    settings.max_separation_distance = body_a.sensor || body_b.sensor ? 0.0f : narrowphase_settings.speculative_contact_distance;
    fn(context, settings, body_a.shape, sub_shape::builder(), transform_a, body_b.shape, sub_shape::builder(), transform_b);

    pair::finish(context, settings.internal_edge_removal_vertex_tolerance_sq);

    bool constraints_created = false;
    for (uint32_t i = 0; i < scratch.pair.manifolds.length; i++) {
        const PairManifold &manifold = scratch.pair.manifolds[i];
        if (manifold.point_count == 0) continue;
        const bool created =
            contact_constraints::add_pair_manifold(output.contacts, world.contact_constraints, world.contacts, world.bodies, contact_index, body_a, body_b, manifold,
                                                   scratch.pair.points.data + manifold.first_point, context.base, world.settings, world.events);
        constraints_created = constraints_created || created;
    }
    return constraints_created;
}

/**
 * the pair from last step's cached manifolds instead of the narrowphase: true when neither body moved enough relative to
 * the other since the pair's last narrowphase. A handled manifold may produce no constraint (e.g. a sensor).
 */
static bool get_contacts_from_cache(CollideOutput &output, World &world, const RigidBody &body_a, const RigidBody &body_b, int32_t contact_index,
                                    bool &any_constraints_created) {
    const Contacts::Contact &contact = world.contacts.contacts[(uint32_t)contact_index];
    // a pair whose last manifold died must not cache-hit into reconstructing none: on wake the contact survives
    // with its pose cache valid but its manifolds gone, so the narrowphase must run clean
    if (contact.manifold_count == 0) return false;
    if (!contacts::can_recycle(contact.pose_cache, world.bodies, body_a, body_b, world.settings.narrowphase.contact_recycle_distance)) {
        return false;
    }

    // every manifold kept; the contact stores body a's id at most b's, and the pose cache body a's of the narrowphase's order
    RigidBody &ordered_a = *world.bodies.pool[(uint32_t)contact.body_index[0]];
    RigidBody &ordered_b = *world.bodies.pool[(uint32_t)contact.body_index[1]];
    const bool reversed = body_a.index != ordered_a.index;
    const Contacts::PoseCache &cache = contact.pose_cache;
    const BodySim &sim_a = bodies::sim(world.bodies, ordered_a);
    const BodySim &sim_b = bodies::sim(world.bodies, ordered_b);
    const Quatf turn_a = quatf::multiply(sim_a.quaternion, quatf::conjugate(quatf::load(reversed ? cache.rotation_b : cache.rotation_a)));
    const Quatf turn_b = quatf::multiply(sim_b.quaternion, quatf::conjugate(quatf::load(reversed ? cache.rotation_a : cache.rotation_b)));
    const Vec3f delta = vec3f::subtract(sim_b.center_of_mass_position, sim_a.center_of_mass_position);
    const Manifold *manifolds = contacts::manifolds_of(world.contacts, contact);
    for (uint32_t i = 0; i < contact.manifold_count; i++) {
        if (manifolds[i].point_count == 0) continue;
        any_constraints_created |= contact_constraints::add_contact_constraint_from_cache(
            output.contacts, world.contacts, world.bodies, ordered_a, ordered_b, contact_index, i, turn_a, turn_b, delta, world.events);
    }

    return true;
}

static bool wakes_a_body(const RigidBody &body_a, const RigidBody &body_b) {
    return (body_a.motion_type == MotionType::DYNAMIC && bodies::is_sleeping(body_a)) ||
           (body_b.motion_type == MotionType::DYNAMIC && bodies::is_sleeping(body_b));
}

/** the pair a listener rejected has no contacts this step: its island link and manifolds are removed, the ends pushed to `ends` */
static void remove_rejected_pair(World &world, collections::Array<ContactEndEvent> &ends, int32_t contact_index) {
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)contact_index];
    islands::unlink_contact(world.islands, world.contacts, contact_index);
    if (contact.manifold_count != 0) contacts::clear_manifolds(ends, world.contacts, contact, world.events, false);
}

/** the rows made for the contact since `first_row` take the places its manifolds will have once the ones not processed this step are removed */
static void reindex_rows(collections::Array<ContactRow> &rows, const Contacts &contacts, const Contacts::Contact &contact, uint32_t first_row) {
    const Manifold *manifolds = contacts::manifolds_of(contacts, contact);
    uint32_t stale = 0;
    for (uint32_t i = 0; i < contact.manifold_count; i++) stale += manifolds[i].last_processed_frame != contacts.frame_stamp;
    if (stale == 0) return;
    for (uint32_t r = first_row; r < rows.length; r++) {
        uint32_t index = 0;
        for (uint32_t i = 0; i < rows[r].manifold_index; i++) index += manifolds[i].last_processed_frame == contacts.frame_stamp;
        rows[r].manifold_index = index;
    }
}

/**
 * the contact's manifolds for this step, from its pose cache when the pair barely moved since its last narrowphase, else
 * from a narrowphase, built into constraints; whether any constraint was created
 */
static bool collide_contact(CollideOutput &output, World &world, NarrowphaseScratch &scratch, int32_t contact_index, RigidBody *body_a, RigidBody *body_b) {
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)contact_index];

    // body a has the higher motion type (dynamic trumps kinematic), so the collision runs in the space of a moving body,
    // which avoids accuracy problems testing a very large static object against a small dynamic one; the lower id
    // first when the motion types are the same
    if (body_a->motion_type < body_b->motion_type || (body_a->motion_type == body_b->motion_type && body_b->id < body_a->id)) {
        RigidBody *temp = body_a;
        body_a = body_b;
        body_b = temp;
    }

    // the body pair contact cache: a pair that barely moved relative to itself since the last narrowphase reuses its
    // manifolds, skipping the collision (and the per step jitter of the penetration axis that perturbs friction in stacks)
    bool pair_handled = false;
    bool any_constraints_created = false;
    collections::Array<ContactRow> &rows = output.contacts.rows;
    const uint32_t first_row = rows.length;
    const bool pair_cacheable = body_a->caches_pairs && body_b->caches_pairs;
    const Contacts::PoseCache &pose_cache = contact.pose_cache;
    const bool has_contacts = contact.manifold_count != 0;
    const bool senses = body_a->sensor || body_b->sensor;
    const bool reduce = world.settings.narrowphase.use_manifold_reduction && body_a->use_manifold_reduction && body_b->use_manifold_reduction;
    if (pair_cacheable && pose_cache.valid && pose_cache.reduced == reduce) {
        if (has_contacts) {
            pair_handled = get_contacts_from_cache(output, world, *body_a, *body_b, contact_index, any_constraints_created);
        } else if (!pose_cache.touching && !senses) {
            // a pair the last narrowphase found apart stays apart while it moves less than the speculative distance
            const float recycle_distance = scalar::min(world.settings.narrowphase.contact_recycle_distance,
                                                       world.settings.narrowphase.speculative_contact_distance);
            pair_handled = contacts::can_recycle(pose_cache, world.bodies, *body_a, *body_b, recycle_distance);
        }
    }

    if (!pair_handled) {
        // Fresh manifolds replace the geometry associated with the old pose, even if a listener makes them sensors.
        contact.pose_cache.valid = false;
        contact.pose_cache.reduced = reduce;
        any_constraints_created = narrowphase_pair(output, world, scratch, *body_a, *body_b, contact_index);
    }

    // the drift threshold is relative to the last fresh narrowphase.
    if (pair_cacheable && !pair_handled && any_constraints_created) contacts::set_cache(world.contacts, world.bodies, contact_index, *body_a, *body_b, true);

    // manifolds not stamped this step (sub shapes no longer colliding); a cache hit stamped every one
    if (!pair_handled) {
        reindex_rows(rows, world.contacts, contact, first_row);
        contacts::remove_stale_manifolds(output.contact_ends, world.contacts, contact, world.events);
    }

    if (pair_cacheable && !pair_handled && !any_constraints_created && !senses &&
        contact.manifold_count == 0) {
        contacts::set_cache(world.contacts, world.bodies, contact_index, *body_a, *body_b, false);
    }

    contact_constraints::stamp_rows(rows, world.contacts, first_row, rows.length);
    return any_constraints_created;
}

/** `source`'s elements after `destination`'s, leaving `source` empty */
template <typename T>
static void concatenate(collections::Array<T> &destination, collections::Array<T> &source) {
    static_assert(__is_trivially_copyable(T));
    if (!source.length) return;
    if (destination.length == 0) {
        destination.swap(source);
    } else {
        destination.reserve(destination.length + source.length);
        util::copy(destination.data + destination.length, source.data, source.length * sizeof(T));
        destination.length += source.length;
    }
    source.length = 0;
}

static void merge_rows(World &world, collections::Span<CollideOutput> outputs) {
    auto &rows = world.contact_constraints.rows;
    constexpr uint32_t MAX_BLOCKS = parallel_for_detail::BLOCKS_PER_WORKER * MAX_WORKER_COUNT;
    uint32_t offsets[MAX_BLOCKS];
    uint32_t total = rows.length;
    for (uint32_t b = 0; b < outputs.length; b++) {
        offsets[b] = total;
        total += outputs[b].contacts.rows.length;
    }
    if (total == rows.length) return;
    if (outputs.length == 1 && !rows.length) {
        rows.swap(outputs[0].contacts.rows);
        return;
    }
    rows.reserve(total);
    rows.length = total;
    const auto blocks = parallel_for_detail::layout(world, outputs.length, 4);
    parallel_for_detail::run(world, blocks, outputs.length, [&](uint32_t, uint32_t begin, uint32_t end, uint32_t) {
        for (uint32_t b = begin; b < end; b++) {
            auto &source = outputs[b].contacts.rows;
            if (!source.length) continue;
            const uint32_t offset = offsets[b];
            util::copy(rows.data + offset, source.data, source.length * sizeof(ContactRow));
            for (uint32_t i = 0; i < source.length;) {
                auto &range = world.contacts.row_ranges[source[i].contact_index];
                range.first = offset + i;
                i += range.count;
            }
            source.length = 0;
        }
    });
}

/**
 * one worker owns the contacts in [begin, end) and its output. callbacks follow pair order within
 * a range and may run concurrently across ranges.
 */
static void collide_pairs(CollideOutput &output, World &world, NarrowphaseScratch &scratch, uint32_t begin, uint32_t end) {
    const collections::Array<Pairs::CollidingPair> &colliding_pairs = world.pairs.colliding_pairs;
    for (uint32_t i = begin; i < end; i++) {
        if (i + 8 < colliding_pairs.length) {
            const Pairs::CollidingPair &ahead = colliding_pairs[i + 8];
            __builtin_prefetch(world.bodies.pool[ahead.body_index_a]);
            __builtin_prefetch(world.bodies.pool[ahead.body_index_b]);
            __builtin_prefetch(&world.contacts.contacts[(uint32_t)ahead.contact_index]);
        }
        if (i + 4 < colliding_pairs.length) {
            const Pairs::CollidingPair &ahead = colliding_pairs[i + 4];
            __builtin_prefetch(&bodies::sim(world.bodies, *world.bodies.pool[ahead.body_index_a]));
            __builtin_prefetch(&bodies::sim(world.bodies, *world.bodies.pool[ahead.body_index_b]));
            const char *contact = (const char *)&world.contacts.contacts[(uint32_t)ahead.contact_index];
            __builtin_prefetch(contact + 64);
            __builtin_prefetch(contact + 128);
            __builtin_prefetch(contact + 192);
        }
        if (i + 2 < end) {
            const Contacts::Contact &ahead = world.contacts.contacts[(uint32_t)colliding_pairs[i + 2].contact_index];
            if (ahead.manifold_count != 0) {
                const char *manifolds = (const char *)contacts::manifolds_of(world.contacts, ahead);
                __builtin_prefetch(manifolds);
                __builtin_prefetch(manifolds + 64);
                __builtin_prefetch(manifolds + 128);
                __builtin_prefetch(manifolds + 192);
            }
        }
        const int32_t contact_index = colliding_pairs[i].contact_index;
        RigidBody *body_a = world.bodies.pool[colliding_pairs[i].body_index_a];
        RigidBody *body_b = world.bodies.pool[colliding_pairs[i].body_index_b];
        if (contacts::rejects_pair(world.contacts, world.events, *body_a, *body_b, contact_index)) {
            output.rejected_contacts.push(contact_index);
            continue;
        }
        const uint32_t first_end = output.contact_ends.length;
        const bool constrained = collide_contact(output, world, scratch, contact_index, body_a, body_b);
        for (uint32_t e = first_end; e < output.contact_ends.length; e++) output.end_slots.push((uint32_t)contact_index);
        if (constrained && wakes_a_body(*body_a, *body_b)) output.wake_contacts.push(contact_index);
        const auto &contact = world.contacts.contacts[contact_index];
        if (contact.touching != constrained ||
            (constrained && constraint_graph::needs_regroup(world.contacts, contact_index))) {
            output.touch_changes.push((contact_index << 1) | (constrained ? 1 : 0));
        }
    }
}

/** every pair the sweep emitted collided; a contact that made constraints against a sleeping dynamic body is recorded to wake it */
[[gnu::noinline]] static void collide(World &world) {
    world.pairs.wake_contacts.length = 0;
    const uint32_t pair_count = world.pairs.colliding_pairs.length;
    if (task_dispatch::worker_count(world) > 1) contacts::reserve_for_pairs(world.contacts, pair_count);
    auto outputs = parallel_for_outputs(world.collide_outputs, world, pair_count, COLLIDE_MIN_RANGE,
        [&](CollideOutput &out, uint32_t begin, uint32_t end, uint32_t worker) {
            collide_pairs(out, world, world.workers[worker].narrowphase, begin, end);
        });
    Pairs &pairs = world.pairs;
    merge_rows(world, outputs);
    for (uint32_t b = 0; b < outputs.length; b++) {
        auto &out = outputs[b];
        concatenate(world.events.contact_begins, out.contacts.contact_begins);
        concatenate(pairs.wake_contacts, out.wake_contacts);
        for (uint32_t i = 0; i < out.touch_changes.length; i++) {
            const uint32_t change = (uint32_t)out.touch_changes[i];
            const uint32_t slot = change >> 1;
            auto &bits = pairs.changes[slot / 32];
            (change & 1 ? bits.started : bits.stopped) |= 1u << (slot & 31);
        }
        out.touch_changes.length = 0;
        for (uint32_t i = 0; i < out.rejected_contacts.length; i++) {
            const uint32_t slot = (uint32_t)out.rejected_contacts[i];
            pairs.changes[slot / 32].clear |= 1u << (slot & 31);
        }
        out.rejected_contacts.length = 0;
        for (uint32_t i = 0; i < out.end_slots.length; i++) {
            const uint32_t slot = out.end_slots[i];
            pairs.changes[slot / 32].ends |= 1u << (slot & 31);
        }
        concatenate(pairs.end_slots, out.end_slots);
        concatenate(pairs.stale_ends, out.contact_ends);
    }
}

static void wake_dynamic_bodies(World &world, RigidBody &body_a, RigidBody &body_b) {
    if (body_a.motion_type == MotionType::DYNAMIC && bodies::is_sleeping(body_a)) sleep::wake(world, &body_a);
    if (body_b.motion_type == MotionType::DYNAMIC && bodies::is_sleeping(body_b)) sleep::wake(world, &body_b);
}

/** the contact linked into or unlinked from its island to match whether it made constraints, bodies awake */
static void set_touching(World &world, int32_t contact_index, bool touching) {
    if (touching) {
        islands::link_contact(world, contact_index);
    } else {
        islands::unlink_contact(world.islands, world.contacts, contact_index);
    }
}

/**
 * `read` is the first unvisited awake body. processing its contacts can wake more bodies.
 * on return `read` is past the last body woken.
 */
static void add_woken_contacts(World &world, WorkerContext &worker, uint32_t &read) {
    auto &output = world.collide_outputs.serial;
    auto &scratch = worker.narrowphase;
    while (read < bodies::awake_count(world.bodies)) {
        const RigidBody &woken = bodies::awake_body(world.bodies, read++);
        int32_t key = woken.head_pair_key;
        while (key != contacts::INVALID_CONTACT_KEY) {
            const int32_t contact_index = contacts::edge_contact(key);
            Contacts::Contact &contact = world.contacts.contacts[(uint32_t)contact_index];
            key = contact.edges[contacts::edge_side(key)].next;
            if (contact.manifold_count == 0 || contact.collided_frame == world.contacts.frame_stamp) continue;

            RigidBody &body_a = *world.bodies.pool[(uint32_t)contact.body_index[0]];
            RigidBody &body_b = *world.bodies.pool[(uint32_t)contact.body_index[1]];
            if (!pairs::can_collide(world, body_a, body_b) ||
                contacts::rejects_pair(world.contacts, world.events, body_a, body_b, contact_index)) {
                remove_rejected_pair(world, output.contact_ends, contact_index);
                continue;
            }
            const bool constrained = collide_contact(output, world, scratch, contact_index, &body_a, &body_b);
            if (constrained) wake_dynamic_bodies(world, body_a, body_b);
            if (contact.touching != constrained) set_touching(world, contact_index, constrained);
            else if (constrained && constraint_graph::needs_regroup(world.contacts, contact_index)) {
                constraint_graph::regroup_contact(world.islands.graph, world.contacts, contact_index);
            }
        }
    }
    merge_rows(world, {&output, 1});
    concatenate(world.events.contact_begins, output.contacts.contact_begins);
    concatenate(world.events.contact_ends, output.contact_ends);
}

/**
 * `first_woken` is the awake count before any body woke
 */
[[gnu::noinline]] static void update_contact_states(World &world, uint32_t &first_woken) {
    const collections::Array<int32_t> &wake_contacts = world.pairs.wake_contacts;
    for (uint32_t i = 0; i < wake_contacts.length; i++) {
        const Contacts::Contact &contact = world.contacts.contacts[(uint32_t)wake_contacts[i]];
        wake_dynamic_bodies(world, *world.bodies.pool[(uint32_t)contact.body_index[0]], *world.bodies.pool[(uint32_t)contact.body_index[1]]);
    }
    pairs::apply_contact_changes(world);
    add_woken_contacts(world, world.workers[0], first_woken);
}

/** integrates velocities into each body's motion this step, which finish_positions moves it by */
static void integrate_positions_range(const BodyStage &stage, uint32_t begin, uint32_t end) {
    const BodyMotion *motions = stage.motions;
    BodyState *states = stage.states;
    const float substep_time = stage.substep_time;
    for (uint32_t i = begin; i < end; i++) {
        const BodyMotion &motion = motions[i];
        BodyState &state = states[i];
        state.linear_velocity = motion_properties::clamp_length(state.linear_velocity, motion.max_linear_velocity);
        state.angular_velocity = motion_properties::clamp_length(state.angular_velocity, motion.max_angular_velocity);

        const Quatf spin = {v4f::set_lane<3>(vec3f::scale(state.angular_velocity, 0.5f * substep_time).v, 0.0f)};
        state.rotation = quatf::normalize({v4f::add(state.rotation.v, quatf::multiply(spin, state.rotation).v)});
        state.position = vec3f::scale_and_add(state.position, state.linear_velocity, substep_time);
    }
}

static constexpr uint32_t FINISH_MIN_RANGE = 16;

static void finish_body(FinishOutput &out, World &world, RigidBody *body, BodySim &sim) {
    rigid_body_step::derive_transform(*body, sim);
    AABox fat_bounds;
    if (broadphase::prepare_move(fat_bounds, world.broadphase, body, sim)) out.escaped.push({body->index, fat_bounds});
    islands::finish_body(out, world.islands, body, sim, world.settings, world.delta_time);
}

static void finish_range(FinishOutput &out, World &world, const BodyState *states, uint32_t begin, uint32_t end) {
    collections::Array<BodySim> &sims = bodies::awake_sims(world.bodies);
    for (uint32_t i = begin; i < end; i++) {
        BodySim &sim = sims[i];
        RigidBody *body = world.bodies.pool[sim.body_index];
        body->keep_awake = false;
        const Vec3f displacement = states[i].position;
        const Quatf end = quatf::normalize(quatf::multiply(states[i].rotation, sim.quaternion));
        if (sim.motion.motion_quality != MotionQuality::DISCRETE && body->motion_type == MotionType::DYNAMIC && !body->sensor) {
            const float radius = shapes::get_shape_inner_radius(body->shape);
            const float threshold = world.settings.ccd.linear_cast_threshold * radius;
            Vec3f travel = displacement;
            bool swept = false;
            bool linear = true;
            if (sim.motion.motion_quality == MotionQuality::LINEAR_ANGULAR_CAST) {
                if (linear_angular_cast::supports_mover(body->shape)) {
                    linear = false;
                    travel = motion_properties::apply_translation_dof_constraint(displacement, sim.motion.allowed_degrees_of_freedom);
                    const auto &sleeping = world.settings.sleeping;
                    const float sleep_speed = sleeping.allow_sleeping && sim.motion.allow_sleeping ? sleeping.point_velocity_sleep_threshold : 0.0f;
                    if (!aabox::is_empty(sim.aabb) && linear_angular_cast::fast_body(sim, states[i], travel, world.delta_time, radius, sleep_speed)) {
                        swept = linear_angular_cast::fast_shape(body->shape, {sim.center_of_mass_position, travel, sim.quaternion, end});
                        if (swept) {
                            const float extent = vec3f::length(sim.max_extent);
                            out.turns.push({out.ccd_bodies.length, end, extent, linear_angular_cast::angular_reach(extent, sim.quaternion, end)});
                        }
                    }
                } else {
                    out.downgraded++;
                }
            }
            if (swept || (linear && vec3f::squared_length(travel) > threshold * threshold)) {
                if (!swept) {
                    sim.quaternion = end;
                    bodies::refresh_world_inverse_inertia(*body, sim);
                    rigid_body_step::derive_transform(*body, sim);
                }
                CCD::Body cast;
                ccd::reset_ccd_body(cast);
                cast.body_index = body->index;
                cast.displacement = travel;
                cast.threshold_sq = threshold * threshold;
                cast.max_penetration = scalar::min(world.settings.ccd.max_penetration, world.settings.ccd.linear_cast_max_penetration * radius);
                out.ccd_bodies.push(cast);
                continue;
            }
        }
        sim.quaternion = end;
        bodies::refresh_world_inverse_inertia(*body, sim);
        rigid_body_step::add_position_step(sim, displacement);
        finish_body(out, world, body, sim);
    }
}

static void apply_finish(World &world, FinishOutput &out) {
    for (uint32_t i = 0; i < out.escaped.length; i++) {
        RigidBody *body = world.bodies.pool[out.escaped[i].body_index];
        broadphase::move_escaped(world.broadphase, body, out.escaped[i].fat_bounds);
        pairs::mark_moved(world.pairs, *body);
    }
    out.escaped.length = 0;
    islands::merge_finish(world.islands, out);
}

[[gnu::noinline]] static void finish_positions(World &world, const BodyState *states) {
    auto outputs = parallel_for_outputs(world.finish_outputs, world, bodies::awake_count(world.bodies), FINISH_MIN_RANGE,
        [&](FinishOutput &out, uint32_t begin, uint32_t end, uint32_t) { finish_range(out, world, states, begin, end); });
    uint32_t count = 0;
    uint32_t turns = 0;
    world.ccd.downgraded = 0;
    for (uint32_t b = 0; b < outputs.length; b++) {
        count += outputs[b].ccd_bodies.length;
        turns += outputs[b].turns.length;
        world.ccd.downgraded += outputs[b].downgraded;
        outputs[b].downgraded = 0;
    }
    auto &casts = world.ccd.ccd_bodies;
    casts = temp_allocator::allocate_span<CCD::Body>(world.temp_allocator, count);
    if (turns) {
        world.ccd.paths = temp_allocator::allocate_span<CCD::Path>(world.temp_allocator, count);
        world.ccd.results = temp_allocator::allocate_span<CCD::Result>(world.temp_allocator, count);
    }
    uint32_t offset = 0;
    for (uint32_t b = 0; b < outputs.length; b++) {
        auto &out = outputs[b];
        if (out.ccd_bodies.length) {
            util::copy(casts.data + offset, out.ccd_bodies.data, out.ccd_bodies.length * sizeof(CCD::Body));
            for (uint32_t i = 0; i < out.ccd_bodies.length; i++) {
                RigidBody &body = *world.bodies.pool[out.ccd_bodies[i].body_index];
                bodies::sim(world.bodies, body).ccd_body_index = (int32_t)(offset + i);
            }
            if (turns) {
                uint32_t next = 0;
                for (uint32_t i = 0; i < out.ccd_bodies.length; i++) {
                    const auto &cast = casts[offset + i];
                    const auto &sim = bodies::sim(world.bodies, *world.bodies.pool[cast.body_index]);
                    const bool swept = next < out.turns.length && out.turns[next].index == i;
                    auto &path = world.ccd.paths[offset + i];
                    path.sweep = {sim.center_of_mass_position, cast.displacement, sim.quaternion, sim.quaternion};
                    path.swept = swept;
                    if (swept) {
                        const auto &turn = out.turns[next++];
                        path.sweep.end = turn.end;
                        path.bounds = linear_angular_cast::sweep_bounds(path.sweep, sim.aabb, turn.radius, turn.reach);
                    } else {
                        path.bounds = linear_angular_cast::translated_bounds(sim.aabb, cast.displacement, toi::PADDING);
                    }
                    world.ccd.results[offset + i] = {};
                }
                out.turns.length = 0;
            }
            offset += out.ccd_bodies.length;
            out.ccd_bodies.length = 0;
        }
        apply_finish(world, out);
    }
    broadphase::refit(world.broadphase);
}

[[gnu::noinline]] static void finish_ccd(World &world) {
    const auto casts = world.ccd.ccd_bodies;
    if (!casts.length) return;
    auto outputs = parallel_for_outputs(world.finish_outputs, world, casts.length, FINISH_MIN_RANGE,
        [&](FinishOutput &out, uint32_t begin, uint32_t end, uint32_t) {
            for (uint32_t i = begin; i < end; i++) {
                const CCD::Body &cast = casts[i];
                RigidBody *body = world.bodies.pool[cast.body_index];
                finish_body(out, world, body, bodies::sim(world.bodies, *body));
                if (cast.fraction_plus_slop < 1.0f) sleep::reset_sleep_timer(world.bodies, *body);
            }
        });
    for (uint32_t b = 0; b < outputs.length; b++) apply_finish(world, outputs[b]);
    broadphase::refit(world.broadphase);
}

enum SolveStageKind : uint32_t {
    STAGE_READ_MOTIONS,
    STAGE_PREPARE_JOINT_ROWS,
    STAGE_FILL_BATCHES,
    STAGE_INTEGRATE_VELOCITIES,
    STAGE_WARM_START,
    STAGE_PUSH,
    STAGE_INTEGRATE_POSITIONS,
    STAGE_RELAX,
    STAGE_RESTITUTION,
    STAGE_STORE_IMPULSES,
};

constexpr uint32_t MIN_BODIES_PER_BLOCK = 32;
constexpr uint32_t MIN_JOINTS_PER_BLOCK = 4;
constexpr uint32_t MIN_BATCHES_PER_BLOCK = 4;
constexpr uint32_t GROUP_COUNT = contact_solver::GRAPH_GROUP_COUNT;
constexpr uint32_t STAGE_CAPACITY = 4 * GROUP_COUNT + 8;

/** a solve's stages and what its blocks read, which the workers share */
struct SolveContext {
    StepTimer *timer;
    World *world;
    ContactSolver *contacts;
    BodyStage body_stage;
    const JointContext *joint_context;
    collections::Span<Constraints::JointRef> joint_refs;
    uint32_t joint_offsets[GROUP_COUNT];
    float inv_substep_time;
    bool warm_start_contacts;

    uint32_t substeps;
    uint32_t push_passes;
    uint32_t relax_passes;
    bool warm_starting;

    uint32_t read_motions;
    uint32_t prepare_joint_rows;
    uint32_t fill_batches;
    uint32_t integrate_velocities;
    uint32_t integrate_positions;
    uint32_t store_impulses;
    uint32_t group_count;
    uint32_t warm_start[GROUP_COUNT];
    uint32_t push[GROUP_COUNT];
    uint32_t relax[GROUP_COUNT];
    uint32_t restitution_count;
    uint32_t restitution[GROUP_COUNT];
};

/** the blocks of a solve's stages, in an array the temp allocator gave */
struct BlockPool {
    stage_runner::Block *blocks;
    uint32_t count;
    stage_runner::Stage stages[STAGE_CAPACITY];
    uint32_t stage_count;
    uint32_t max_blocks;
    uint32_t max_stage_blocks;

    stage_runner::Block *add_block(uint32_t first, uint32_t end, uint32_t joint_first, uint32_t joint_end) {
        stage_runner::Block &block = blocks[count++];
        block = {first, end, joint_first, joint_end, 0};
        return &block;
    }

    uint32_t add_stage(uint32_t kind, stage_runner::Block *first_block, uint32_t block_count) {
        if (block_count > max_stage_blocks) max_stage_blocks = block_count;
        stages[stage_count] = {kind, first_block, block_count};
        return stage_count++;
    }

    uint32_t block_size(uint32_t items, uint32_t min_items) const {
        return parallel_for_detail::block_size(items, min_items, max_blocks);
    }

    uint32_t add_even_blocks(uint32_t items, uint32_t min_items) {
        const uint32_t size = block_size(items, min_items);
        for (uint32_t first = 0; first < items; first += size) add_block(first, first + size < items ? first + size : items, 0, 0);
        return (items + size - 1) / size;
    }
};

static void execute_solve_block(void *context, uint32_t kind, const stage_runner::Block &block) {
    SolveContext &solve = *static_cast<SolveContext *>(context);
    ContactSolver &contacts = *solve.contacts;
    World &world = *solve.world;
    const WorldSettings::Solver &settings = world.settings.solver;
    const collections::Span<const Constraints::JointRef> joints = {solve.joint_refs.data + block.joint_first, block.joint_end - block.joint_first};
    switch (kind) {
        case STAGE_READ_MOTIONS: read_motion_range(solve.body_stage, block.first, block.end); break;
        case STAGE_PREPARE_JOINT_ROWS:
            for (uint32_t i = block.first; i < block.end; i++) {
                const ConstraintId id = world.bodies.sets.sets[solver_set::AWAKE].joints[i];
                ConstraintBase &joint = *constraints::get(world.constraints, id);
                TUMBLE_ASSERT(joint.enabled && world.islands.graph.colours[joint.colour].joints[joint.graph_index] == id);
                auto &ref = solve.joint_refs[solve.joint_offsets[joint.colour] + joint.graph_index];
                ref = {&joint, constraint_id::type(id)};
                constraints::prepare_joint_bodies(world.bodies, joint, *solve.joint_context);
                constraints::prepare_joint_rows(world.bodies, joint, ref.type, *solve.joint_context);
            }
            break;
        case STAGE_FILL_BATCHES: contact_solver::fill_batches(contacts, block.first, block.end); break;
        case STAGE_INTEGRATE_VELOCITIES: acceleration_integration_range(solve.body_stage, block.first, block.end); break;
        case STAGE_WARM_START:
            constraints::warm_start_joints(joints, *solve.joint_context);
            if (solve.warm_start_contacts) contact_solver::warm_start(contacts, block.first, block.end);
            break;
        case STAGE_PUSH:
            constraints::solve_joints(joints, *solve.joint_context, true);
            contact_solver::push(contacts, block.first, block.end, solve.inv_substep_time, settings.contact_push_max_velocity);
            break;
        case STAGE_INTEGRATE_POSITIONS: integrate_positions_range(solve.body_stage, block.first, block.end); break;
        case STAGE_RELAX:
            constraints::solve_joints(joints, *solve.joint_context, false);
            contact_solver::relax(contacts, block.first, block.end, solve.inv_substep_time);
            break;
        case STAGE_RESTITUTION:
            contact_solver::apply_restitution(contacts, block.first, block.end, settings.min_velocity_for_restitution);
            break;
        case STAGE_STORE_IMPULSES: contact_solver::store_impulses(contacts, world.contact_constraints, world.contacts, block.first, block.end); break;
        default: break;
    }
}

static void run_solve_stages(void *context, stage_runner::Runner &runner) {
    SolveContext &solve = *static_cast<SolveContext *>(context);
    stage_runner::run(runner, solve.read_motions);
    stage_runner::run(runner, solve.prepare_joint_rows);
    stage_runner::run(runner, solve.fill_batches);
    solve.timer->finish(solve.world->profile.solve_prepare);
    for (uint32_t substep = 0; substep < solve.substeps; substep++) {
        stage_runner::run(runner, solve.integrate_velocities);
        solve.warm_start_contacts = substep > 0 || solve.warm_starting;
        for (uint32_t i = 0; i < solve.group_count; i++) stage_runner::run(runner, solve.warm_start[i]);
        for (uint32_t pass = 0; pass < solve.push_passes; pass++) {
            for (uint32_t i = 0; i < solve.group_count; i++) stage_runner::run(runner, solve.push[i]);
        }
        stage_runner::run(runner, solve.integrate_positions);
        for (uint32_t pass = 0; pass < solve.relax_passes; pass++) {
            for (uint32_t i = 0; i < solve.group_count; i++) stage_runner::run(runner, solve.relax[i]);
        }
    }
    solve.timer->finish(solve.world->profile.solve_substeps);
    for (uint32_t i = 0; i < solve.restitution_count; i++) stage_runner::run(runner, solve.restitution[i]);
    stage_runner::run(runner, solve.store_impulses);
}

static void add_group_stages(BlockPool &pool, SolveContext &solve, const ContactSolver &contacts, uint32_t group, uint32_t joint_offset, uint32_t joint_count) {
    const uint32_t batch_first = contacts.group_batch_start[group];
    const uint32_t batch_end = contacts.group_batch_start[group + 1];
    const uint32_t batch_count = batch_end - batch_first;
    if (batch_count + joint_count == 0) return;

    stage_runner::Block *first_block = pool.blocks + pool.count;
    uint32_t contact_blocks = 0;
    if (group == 0 || pool.max_blocks == 1) {
        pool.add_block(batch_first, batch_end, joint_offset, joint_offset + joint_count);
        contact_blocks = batch_count > 0 ? 1 : 0;
    } else {
        const uint32_t batch_size = pool.block_size(batch_count, MIN_BATCHES_PER_BLOCK);
        for (uint32_t first = batch_first; first < batch_end;) {
            uint32_t end = first + batch_size < batch_end ? first + batch_size : batch_end;
            if (end > contacts.group_single_end[group]) end = contacts.batches[end - 1].bundle_end;
            pool.add_block(first, end, 0, 0);
            contact_blocks++;
            first = end;
        }
        const uint32_t joint_size = pool.block_size(joint_count, MIN_JOINTS_PER_BLOCK);
        for (uint32_t first = 0; first < joint_count; first += joint_size) {
            const uint32_t end = first + joint_size < joint_count ? first + joint_size : joint_count;
            pool.add_block(batch_end, batch_end, joint_offset + first, joint_offset + end);
        }
    }
    const uint32_t block_count = (uint32_t)(pool.blocks + pool.count - first_block);
    const uint32_t index = solve.group_count++;
    solve.warm_start[index] = pool.add_stage(STAGE_WARM_START, first_block, block_count);
    solve.push[index] = pool.add_stage(STAGE_PUSH, first_block, block_count);
    solve.relax[index] = pool.add_stage(STAGE_RELAX, first_block, block_count);
    if (solve.world->islands.graph.group(group).restitution_count) {
        solve.restitution[solve.restitution_count++] = pool.add_stage(STAGE_RESTITUTION, first_block, contact_blocks);
    }
}

[[gnu::noinline]] static void solve(World &world, StepTimer &timer, void *tree_task) {
    const float delta_time = world.delta_time;

    const WorldSettings::Solver &solver_settings = world.settings.solver;
    const float warm_start_ratio = solver_settings.warm_starting ? 1.0f : 0.0f;

    const uint32_t substeps = solver_settings.substeps > 0 ? solver_settings.substeps : 1;
    const float substep_time = delta_time / (float)substeps;
    const float inv_substep_time = 1.0f / substep_time;
    world.constraints.inv_substep_time = inv_substep_time;

    if (bodies::awake_count(world.bodies) == 0) {
        task_dispatch::join(world, tree_task);
        return;
    }

    islands::SplitTasks split_tasks;
    islands::enqueue_split(world, split_tasks);
    JointContext joint_context = {nullptr, bodies::awake_count(world.bodies), substep_time, inv_substep_time,
                                  solver_settings.warm_starting};

    const uint32_t active_body_count = bodies::awake_count(world.bodies);
    BodyState *states = contact_solver::reserve_states(world.bodies);
    BodyMotion *motions = temp_allocator::allocate<BodyMotion>(world.temp_allocator, active_body_count);

    const collections::Array<ConstraintId> &awake_joints = world.bodies.sets.sets[solver_set::AWAKE].joints;

    const float contact_hertz = scalar::min(solver_settings.contact_hertz, 0.125f * inv_substep_time);
    const Softness contact_softness = softness::make(contact_hertz, solver_settings.contact_damping_ratio, substep_time);
    const Softness static_softness = softness::make(2.0f * contact_hertz, 0.5f * solver_settings.contact_damping_ratio, substep_time);

    joint_context.states = states;

    ContactSolver contacts = {};
    contact_solver::prepare(contacts, world, warm_start_ratio, contact_softness, static_softness, world.settings.narrowphase.speculative_contact_distance);

    const uint32_t batch_count = contacts.batches.length;
    const uint32_t worker_count = task_dispatch::worker_count(world);
    const uint32_t max_blocks = parallel_for_detail::max_blocks(worker_count);
    const uint32_t block_capacity = (3 + 2 * GROUP_COUNT) * max_blocks + GROUP_COUNT + 4;
    collections::Span<stage_runner::Block> blocks = temp_allocator::allocate_span<stage_runner::Block>(world.temp_allocator, block_capacity);

    BlockPool pool = {};
    pool.blocks = blocks.data;
    pool.max_blocks = max_blocks;

    SolveContext solve_context = {};
    solve_context.timer = &timer;
    solve_context.world = &world;
    solve_context.contacts = &contacts;
    solve_context.body_stage = {&world, motions, contacts.bodies.data, states, substep_time};
    solve_context.joint_context = &joint_context;
    solve_context.inv_substep_time = inv_substep_time;
    solve_context.substeps = substeps;
    solve_context.push_passes = solver_settings.push_passes;
    solve_context.relax_passes = solver_settings.relax_passes;
    solve_context.warm_starting = warm_start_ratio > 0.0f;

    stage_runner::Block *body_blocks = pool.blocks + pool.count;
    const uint32_t body_block_count = pool.add_even_blocks(active_body_count, MIN_BODIES_PER_BLOCK);
    solve_context.read_motions = pool.add_stage(STAGE_READ_MOTIONS, body_blocks, body_block_count);
    solve_context.integrate_velocities = pool.add_stage(STAGE_INTEGRATE_VELOCITIES, body_blocks, body_block_count);
    solve_context.integrate_positions = pool.add_stage(STAGE_INTEGRATE_POSITIONS, body_blocks, body_block_count);

    stage_runner::Block *joint_blocks = pool.blocks + pool.count;
    const uint32_t joint_block_count = pool.add_even_blocks(awake_joints.length, MIN_JOINTS_PER_BLOCK);
    solve_context.prepare_joint_rows = pool.add_stage(STAGE_PREPARE_JOINT_ROWS, joint_blocks, joint_block_count);

    stage_runner::Block *batch_blocks = pool.blocks + pool.count;
    const uint32_t batch_block_count = pool.add_even_blocks(batch_count, MIN_BATCHES_PER_BLOCK);
    solve_context.fill_batches = pool.add_stage(STAGE_FILL_BATCHES, batch_blocks, batch_block_count);
    solve_context.store_impulses = pool.add_stage(STAGE_STORE_IMPULSES, batch_blocks, batch_block_count);

    solve_context.joint_refs = temp_allocator::allocate_span<Constraints::JointRef>(world.temp_allocator, awake_joints.length);
    uint32_t joint_offset = 0;
    for (uint32_t group = 0; group < GROUP_COUNT; group++) {
        const uint32_t colour = constraint_graph::colour_of_group(group);
        const uint32_t count = world.islands.graph.colours[colour].joints.length;
        solve_context.joint_offsets[colour] = joint_offset;
        add_group_stages(pool, solve_context, contacts, group, joint_offset, count);
        joint_offset += count;
    }
    TUMBLE_ASSERT(joint_offset == awake_joints.length);

    const uint32_t solver_workers = pool.max_stage_blocks < worker_count ? pool.max_stage_blocks : worker_count;
    stage_runner::Runner runner;
    stage_runner::init(runner, pool.stages, execute_solve_block, run_solve_stages, &solve_context, solver_workers);
    stage_runner::execute(runner, world);
    temp_allocator::free_span(world.temp_allocator, solve_context.joint_refs);
    temp_allocator::free_span(world.temp_allocator, blocks);

    constraints::append_joint_events(world.constraints, awake_joints, world.events.joints);

    contact_solver::release(contacts, world.temp_allocator);
    timer.finish(world.profile.restitution_store);
    islands::finish_split(split_tasks);
    task_dispatch::join(world, tree_task);
    islands::begin_finish(world.islands);
    temp_allocator::free(world.temp_allocator, motions, active_body_count);
    finish_positions(world, states);
    timer.finish(world.profile.finish_positions);

    ccd::find_contacts(world);
    timer.finish(world.profile.ccd_find);
    ccd::resolve_contacts(world);
    timer.finish(world.profile.ccd_sort_resolve);

    finish_ccd(world);
    timer.finish(world.profile.ccd_finish);
    islands::sleep_islands(world);
    timer.finish(world.profile.sleep_islands);
}

void step(World &world, float delta_time) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    __atomic_store_n(&world.stepping, true, __ATOMIC_RELAXED);
    auto clock_ns = world.settings.clock_ns;
    const uint64_t start = clock_ns ? clock_ns() : 0;
    StepTimer timer{clock_ns, start};
    if (clock_ns || world.profile.total) world.profile = {};
    step_begin(world, delta_time);
    timer.finish(world.profile.begin);
    if (delta_time > 0.0f) {
        update_pairs(world, timer);
        auto rebuild = broadphase::next_rebuild(world.broadphase, world.bodies);
        void *tree_task = nullptr;
        if (rebuild.tree) {
            tree_task = task_dispatch::submit(world, [](void *context) {
                static_cast<broadphase::Rebuild *>(context)->run();
            }, &rebuild);
        }
        uint32_t first_woken = bodies::awake_count(world.bodies);
        collide(world);
        timer.finish(world.profile.collide);
        update_contact_states(world, first_woken);
        timer.finish(world.profile.contact_states_islands);
        solve(world, timer, tree_task);
    }
    if (clock_ns) world.profile.total = clock_ns() - start;
    __atomic_store_n(&world.stepping, false, __ATOMIC_RELAXED);
}

}  // namespace update

TUMBLE_NAMESPACE_END
