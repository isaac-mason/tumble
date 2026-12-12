#include "tumble/physics/update.h"

#include "tumble/math/aabox.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/transform.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body_step.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/collision/narrowphase.h"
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
    float linear_damping;
    float angular_damping;
    float max_linear_velocity;
    float max_angular_velocity;
    uint32_t allowed_degrees_of_freedom;
    bool accelerates;
    bool torqued;
};

/** the awake bodies' stages of the solve over a range of them, a body at a time on whichever worker holds it */
struct BodyStage {
    World *world;
    BodyMotion *motions;
    BodyState *states;
    float substep_time;
};

constexpr uint32_t COLLIDE_MIN_RANGE = 64;

static void read_motion_range(uint32_t begin, uint32_t end, uint32_t, void *context) {
    const BodyStage &stage = *static_cast<const BodyStage *>(context);
    const World &world = *stage.world;
    BodyMotion *motions = stage.motions;
    const float substep_time = stage.substep_time;
    const float gravity_enabled = world.settings.gravity_enabled ? 1.0f : 0.0f;
    const Vec3f gravity = world.settings.gravity;
    const collections::Array<BodySim> &sims = bodies::awake_sims(world.bodies);
    for (uint32_t i = begin; i < end; i++) {
        stage.states[i].position = vec3f::zero();
        stage.states[i].rotation = quatf::identity();
        const BodySim &sim = sims[i];
        const RigidBody *body = world.bodies.pool[sim.body_index];
        const MotionProperties &mp = sim.motion;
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
        // gravity applies no torque, so most bodies have none and skip it; the vector form rotates t into inertia space and
        // back without building the world inverse inertia
        motion.torqued = mp.torque.x != 0.0f || mp.torque.y != 0.0f || mp.torque.z != 0.0f;
        if (motion.torqued) {
            motion.angular_acceleration = motion_properties::multiply_world_space_inverse_inertia_by_vector(mp, sim.quaternion, vec3f::load(mp.torque));
        }
    }
}

/** integrates forces into velocities (a = F/m + g, v += a dt), applies damping and the velocity clamps and the dof masks */
static void acceleration_integration_range(uint32_t begin, uint32_t end, uint32_t, void *context) {
    const BodyStage &stage = *static_cast<const BodyStage *>(context);
    const BodyMotion *motions = stage.motions;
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

    // a step of no time only brings the broadphase up to date, as jolt's: no collision, no events, the contacts and the
    // queued removals kept for the next step and the forces added for it left to it
    if (delta_time <= 0.0f) {
        broadphase::optimize(world.broadphase, world.bodies);
        return;
    }

    // the contact removals queued by body removal since the last step
    contacts::flush_pending_contact_removed(world.contacts, world.events);

    ccd::clear(world.ccd, world.bodies, world.temp_allocator);
    temp_allocator::grow(world.temp_allocator);

    // the step before's solver rows
    world.contact_constraints.rows.length = 0;

    // a contact is fresh this step iff its last_processed_frame matches
    world.contacts.frame_stamp++;

    // dirty-gated balanced rebuild, one tree per step (round-robin)
    broadphase::optimize(world.broadphase, world.bodies);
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
    if (world.delta_time <= 0.0f) return;
    const float distance = world.settings.narrowphase.speculative_contact_distance;
    pairs::discover_pairs(world, distance);
    timer.finish(world.profile.pair_discovery);
    pairs::add_found_pairs(world.pairs, world.contacts, world.bodies, world.constraints);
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
    settings.collision_tolerance = narrowphase_settings.collision_tolerance;
    settings.collide_only_with_active_edges = narrowphase_settings.collide_only_with_active_edges;
    settings.max_separation_distance = body_a.sensor || body_b.sensor ? 0.0f : narrowphase_settings.speculative_contact_distance;
    fn(context, settings, body_a.shape, sub_shape::builder(), transform_a, body_b.shape, sub_shape::builder(), transform_b);

    pair::finish(context);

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
    for (uint32_t i = 0; i < contact.manifold_count; i++) {
        if (contacts::manifolds_of(world.contacts, contact)[i].point_count > 0) {
            any_constraints_created |= contact_constraints::add_contact_constraint_from_cache(
                output.contacts, world.contacts, world.bodies, ordered_a, ordered_b, contact_index, i,
                reversed ? cache.rotation_b : cache.rotation_a, reversed ? cache.rotation_a : cache.rotation_b, world.events);
        }
    }

    return true;
}

static PairEvent make_pair_event(const RigidBody &more_active, const RigidBody &less_active, int32_t contact_index) {
    const bool swap = more_active.motion_type > less_active.motion_type ||
                      (more_active.motion_type == less_active.motion_type && less_active.id < more_active.id);
    const RigidBody &a = swap ? less_active : more_active;
    const RigidBody &b = swap ? more_active : less_active;
    return {a.index, b.index, a.id, b.id, a.user_data, b.user_data, contact_index};
}

static bool wakes_a_body(const RigidBody &body_a, const RigidBody &body_b) {
    return (body_a.motion_type == MotionType::DYNAMIC && bodies::is_sleeping(body_a)) ||
           (body_b.motion_type == MotionType::DYNAMIC && bodies::is_sleeping(body_b));
}

static bool rejects_pair(const World &world, const RigidBody &body_a, const RigidBody &body_b, int32_t contact_index) {
    ContactListener *listener = world.events.listener;
    if (listener == nullptr || listener->on_body_pair_validate == nullptr) return false;
    return !listener->on_body_pair_validate(*listener, make_pair_event(body_a, body_b, contact_index));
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
    contact.collided_frame = world.contacts.frame_stamp;

    // body a has the higher motion type (dynamic trumps kinematic), so the collision runs in the space of a moving body,
    // which avoids accuracy problems testing a very large static object against a small dynamic one; the lower id
    // first when the motion types are the same
    if (body_a->motion_type < body_b->motion_type || (body_a->motion_type == body_b->motion_type && body_b->id < body_a->id)) {
        RigidBody *temp = body_a;
        body_a = body_b;
        body_b = temp;
    }

    // a convex pair with no contacts whose shapes cannot reach each other has nothing to collide
    {
        const BodySim &sim_a = bodies::sim(world.bodies, *body_a);
        const BodySim &sim_b = bodies::sim(world.bodies, *body_b);
        if (contact.manifold_count == 0 && sim_a.convex_reach >= 0.0f && sim_b.convex_reach >= 0.0f &&
            shapes::pair_fn(body_a->shape->type, body_b->shape->type) == convex::collide_pair_convex_vs_convex) {
            const float speculative_distance = body_a->sensor || body_b->sensor ? 0.0f : world.settings.narrowphase.speculative_contact_distance;
            const float reach = sim_a.convex_reach + sim_b.convex_reach + speculative_distance;
            if (vec3f::squared_length(vec3f::subtract(sim_b.position, sim_a.position)) > reach * reach) return false;
        }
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

    // the cache keeps the relative pose of the last fresh narrowphase, refreshed only when the narrowphase ran: a hit
    // carries the old pose forward so the threshold measures the total drift since then, not since the last step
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

/** whether the contact between two dynamic bodies made constraints this step when it made none last step, or none when it did */
static bool changes_touching(const Contacts &contacts, int32_t contact_index, const RigidBody &body_a, const RigidBody &body_b, bool constrained) {
    return body_a.island.island != islands::NONE && body_b.island.island != islands::NONE &&
           (contacts.contact_islands[(uint32_t)contact_index].island != islands::NONE) != constrained;
}

/** `source`'s elements after `destination`'s, leaving `source` empty */
template <typename T>
static void concatenate(collections::Array<T> &destination, collections::Array<T> &source) {
    if (destination.length == 0) {
        destination.swap(source);
    } else {
        destination.reserve(destination.length + source.length);
        for (uint32_t i = 0; i < source.length; i++) destination.push(source[i]);
    }
    source.length = 0;
}

static void concatenate_outputs(World &world, CollideOutput &output) {
    concatenate(world.contact_constraints.rows, output.contacts.rows);
    concatenate(world.events.contact_begins, output.contacts.contact_begins);
    concatenate(world.pairs.wake_contacts, output.wake_contacts);
    concatenate(world.pairs.touch_changes, output.touch_changes);
    concatenate(world.events.contact_ends, output.contact_ends);
}

/**
 * the pairs [begin, end) of the sweep's emitted collided on one worker: it writes the pairs' contacts and its own output,
 * and its listener callbacks come in pair order within the range, ranges running at once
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
        if (rejects_pair(world, *body_a, *body_b, contact_index)) {
            output.rejected_contacts.push(contact_index);
            continue;
        }
        const bool constrained = collide_contact(output, world, scratch, contact_index, body_a, body_b);
        if (constrained && wakes_a_body(*body_a, *body_b)) output.wake_contacts.push(contact_index);
        if (changes_touching(world.contacts, contact_index, *body_a, *body_b, constrained)) {
            output.touch_changes.push((contact_index << 1) | (constrained ? 1 : 0));
        }
    }
}

/** every pair the sweep emitted collided; a contact that made constraints against a sleeping dynamic body is recorded to wake it */
[[gnu::noinline]] static void collide(World &world) {
    if (world.delta_time <= 0.0f) return;
    world.pairs.wake_contacts.length = 0;
    world.pairs.touch_changes.length = 0;
    const uint32_t pair_count = world.pairs.colliding_pairs.length;
    if (world.workers.length > 1) contacts::reserve_for_pairs(world.contacts, pair_count);
    auto outputs = parallel_for_outputs(world.collide_outputs, world, pair_count, COLLIDE_MIN_RANGE,
        [&](CollideOutput &out, uint32_t begin, uint32_t end, uint32_t worker) {
            collide_pairs(out, world, world.workers[worker].narrowphase, begin, end);
        });
    for (uint32_t b = 0; b < outputs.length; b++) concatenate_outputs(world, outputs[b]);
    for (uint32_t b = 0; b < outputs.length; b++) {
        auto &rejected = outputs[b].rejected_contacts;
        for (uint32_t i = 0; i < rejected.length; i++) remove_rejected_pair(world, world.events.contact_ends, rejected[i]);
        rejected.length = 0;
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
 * the bodies woken since `read` bring the contacts they slept with into the step: each that holds manifolds and did not
 * collide this step is built into constraints from them, which wakes the sleeping dynamic body on its other side in turn.
 * `read` ends past the last body woken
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
            if (rejects_pair(world, body_a, body_b, contact_index)) {
                remove_rejected_pair(world, output.contact_ends, contact_index);
                continue;
            }
            const bool constrained = collide_contact(output, world, scratch, contact_index, &body_a, &body_b);
            if (constrained) wake_dynamic_bodies(world, body_a, body_b);
            if (changes_touching(world.contacts, contact_index, body_a, body_b, constrained)) set_touching(world, contact_index, constrained);
        }
    }
    concatenate_outputs(world, output);
}

/**
 * wakes the sleeping body of each contact that made constraints against one, in the order the collide made them, links
 * and unlinks the islands of the contacts that began or stopped making constraints, then brings in the contacts the woken
 * bodies slept with. `first_woken` is the awake count before any body woke
 */
[[gnu::noinline]] static void update_contact_states(World &world, uint32_t &first_woken) {
    if (world.delta_time <= 0.0f) return;
    const collections::Array<int32_t> &wake_contacts = world.pairs.wake_contacts;
    for (uint32_t i = 0; i < wake_contacts.length; i++) {
        const Contacts::Contact &contact = world.contacts.contacts[(uint32_t)wake_contacts[i]];
        wake_dynamic_bodies(world, *world.bodies.pool[(uint32_t)contact.body_index[0]], *world.bodies.pool[(uint32_t)contact.body_index[1]]);
    }
    const collections::Array<int32_t> &touch_changes = world.pairs.touch_changes;
    for (uint32_t i = 0; i < touch_changes.length; i++) set_touching(world, touch_changes[i] >> 1, (touch_changes[i] & 1) != 0);
    add_woken_contacts(world, world.workers[0], first_woken);
}

/** integrates velocities into each body's motion this step, which finish_positions moves it by */
static void integrate_positions_range(uint32_t begin, uint32_t end, uint32_t, void *context) {
    const BodyStage &stage = *static_cast<const BodyStage *>(context);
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

static constexpr uint32_t FINISH_MIN_RANGE = 256;

static void finish_range(FinishOutput &out, World &world, const BodyState *states, uint32_t begin, uint32_t end) {
    collections::Array<BodySim> &sims = bodies::awake_sims(world.bodies);
    for (uint32_t i = begin; i < end; i++) {
        BodySim &sim = sims[i];
        RigidBody *body = world.bodies.pool[sim.body_index];
        const Vec3f displacement = states[i].position;
        const Quatf rotated = quatf::normalize(quatf::multiply(states[i].rotation, sim.quaternion));

        if (sim.motion.motion_quality == MotionQuality::LINEAR_CAST && body->motion_type == MotionType::DYNAMIC && !body->sensor) {
            const float inner_radius = shapes::get_shape_inner_radius(body->shape);
            const float threshold = world.settings.ccd.linear_cast_threshold * inner_radius;
            if (vec3f::squared_length(displacement) > threshold * threshold) {
                CCDMove move;
                ccd::reset_ccd_body(move.body);
                move.body.body_index = body->index;
                move.body.hit_body_index = ~0u;
                move.body.delta_position = displacement;
                move.body.fraction = 1.0f;
                move.body.fraction_plus_slop = 1.0f;
                move.body.linear_cast_threshold_sq = threshold * threshold;
                move.body.max_penetration =
                    scalar::min(world.settings.ccd.max_penetration, world.settings.ccd.linear_cast_max_penetration * inner_radius);
                move.rotated = rotated;
                out.ccd_moves.push(move);
                out.moves.push({body->index, true});
                continue;
            }
        }

        sim.quaternion = rotated;
        bodies::refresh_world_inverse_inertia(*body, sim);
        rigid_body_step::add_position_step(sim, displacement);
        rigid_body_step::derive_transform(*body, sim);
        if (broadphase::escapes(world.broadphase, body, sim)) out.moves.push({body->index, false});
        islands::finish_body(out, world.islands, body, sim, world.settings, world.delta_time);
    }
}

static void apply_finish(World &world, FinishOutput &out) {
    uint32_t next_ccd_move = 0;
    for (uint32_t i = 0; i < out.moves.length; i++) {
        RigidBody *body = world.bodies.pool[out.moves[i].body_index];
        BodySim &sim = bodies::sim(world.bodies, *body);
        if (!out.moves[i].ccd) {
            broadphase::move_escaped(world.broadphase, body, sim);
            pairs::mark_moved(world.pairs, *body);
            continue;
        }
        const CCDMove &move = out.ccd_moves[next_ccd_move++];
        world.ccd.ccd_bodies.data[world.ccd.ccd_bodies.length++] = move.body;
        sim.ccd_body_index = (int32_t)(world.ccd.ccd_bodies.length - 1);

        const Vec3f offset = vec3f::transform_quat(body->shape->center_of_mass, move.rotated);
        bodies::set_transform(world, *body, vec3f::subtract(sim.center_of_mass_position, offset), move.rotated, false);
    }
    out.moves.length = 0;
    out.ccd_moves.length = 0;
    islands::merge_finish(world.islands, out);
}

/**
 * moves each active body by its motion this step. a dynamic linear cast body moving further than its threshold only
 * rotates here and becomes a ccd body; the ccd resolution moves it
 */
[[gnu::noinline]] static void finish_positions(World &world, const BodyState *states) {
    auto outputs = parallel_for_outputs(world.finish_outputs, world, bodies::awake_count(world.bodies), FINISH_MIN_RANGE,
        [&](FinishOutput &out, uint32_t begin, uint32_t end, uint32_t) { finish_range(out, world, states, begin, end); });
    for (uint32_t b = 0; b < outputs.length; b++) apply_finish(world, outputs[b]);
    broadphase::refit(world.broadphase);
}

static void colour_joints(World &world, ContactSolver &contacts, collections::Span<ConstraintId> joint_ids, collections::Span<uint32_t> joint_groups,
                          collections::Span<Constraints::JointRef> joints_by_group, uint32_t (&group_joint_start)[contact_solver::GRAPH_GROUP_COUNT + 1]) {
    for (uint32_t i = 0; i < joint_ids.length; i++) {
        const ConstraintBase &joint = *constraints::get(world.constraints, joint_ids[i]);
        joint_groups[i] = contact_solver::colour_group(contacts, joint.body_a, joint.body_b);
        group_joint_start[joint_groups[i] + 1]++;
    }
    for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) group_joint_start[group + 1] += group_joint_start[group];
    uint32_t fill[contact_solver::GRAPH_GROUP_COUNT];
    for (uint32_t group = 0; group < contact_solver::GRAPH_GROUP_COUNT; group++) fill[group] = group_joint_start[group];
    for (uint32_t i = 0; i < joint_ids.length; i++) {
        const ConstraintId id = joint_ids[i];
        joints_by_group[fill[joint_groups[i]]++] = {constraints::get(world.constraints, id), constraint_id::type(id)};
    }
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

constexpr uint32_t BLOCKS_PER_WORKER = 4;
constexpr uint32_t MIN_WORK_PER_WORKER = 128;
constexpr uint32_t MIN_BODIES_PER_BLOCK = 64;
constexpr uint32_t MIN_JOINTS_PER_BLOCK = 8;
constexpr uint32_t MIN_BATCHES_PER_BLOCK = 4;
constexpr uint32_t MIN_PREPARE_BATCHES_PER_BLOCK = 8;
constexpr uint32_t GROUP_COUNT = contact_solver::GRAPH_GROUP_COUNT;
constexpr uint32_t STAGE_CAPACITY = 4 * GROUP_COUNT + 8;

/** a solve's stages and what its blocks read, which the workers share */
struct SolveContext {
    StepTimer *timer;
    World *world;
    ContactSolver *contacts;
    BodyStage body_stage;
    const JointContext *joint_context;
    const Constraints::JointRef *joints;
    const uint32_t *group_joint_start;
    float inv_substep_time;
    bool warm_start_contacts;

    uint32_t substeps;
    uint32_t push_passes;
    uint32_t relax_passes;
    uint32_t restitution_passes;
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
    uint32_t largest_stage;

    stage_runner::Block *add_block(uint32_t first, uint32_t end, uint32_t joint_first, uint32_t joint_end) {
        stage_runner::Block &block = blocks[count++];
        block = {first, end, joint_first, joint_end, 0};
        return &block;
    }

    uint32_t add_stage(uint32_t kind, stage_runner::Block *first_block, uint32_t block_count) {
        stages[stage_count] = {kind, first_block, block_count};
        if (block_count > largest_stage) largest_stage = block_count;
        return stage_count++;
    }

    uint32_t block_size(uint32_t items, uint32_t min_items) const {
        return items <= min_items * max_blocks ? min_items : (items + max_blocks - 1) / max_blocks;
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
    const collections::Span<const Constraints::JointRef> joints = {solve.joints + block.joint_first, block.joint_end - block.joint_first};
    switch (kind) {
        case STAGE_READ_MOTIONS: read_motion_range(block.first, block.end, 0, &solve.body_stage); break;
        case STAGE_PREPARE_JOINT_ROWS:
            for (uint32_t i = block.first; i < block.end; i++) {
                constraints::prepare_joint_rows(world.bodies, *solve.joints[i].base, solve.joints[i].type, *solve.joint_context);
            }
            break;
        case STAGE_FILL_BATCHES: contact_solver::fill_batches(contacts, block.first, block.end); break;
        case STAGE_INTEGRATE_VELOCITIES: acceleration_integration_range(block.first, block.end, 0, &solve.body_stage); break;
        case STAGE_WARM_START:
            constraints::warm_start_joints(joints, *solve.joint_context);
            if (solve.warm_start_contacts) contact_solver::warm_start(contacts, block.first, block.end);
            break;
        case STAGE_PUSH:
            constraints::solve_joints(joints, *solve.joint_context, true);
            contact_solver::push(contacts, block.first, block.end, solve.inv_substep_time, settings.contact_push_max_velocity);
            break;
        case STAGE_INTEGRATE_POSITIONS: integrate_positions_range(block.first, block.end, 0, &solve.body_stage); break;
        case STAGE_RELAX:
            constraints::solve_joints(joints, *solve.joint_context, false);
            contact_solver::relax(contacts, block.first, block.end, solve.inv_substep_time);
            break;
        case STAGE_RESTITUTION:
            contact_solver::apply_restitution(contacts, block.first, block.end, solve.inv_substep_time, settings.min_velocity_for_restitution);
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
    for (uint32_t pass = 0; pass < solve.restitution_passes; pass++) {
        for (uint32_t i = 0; i < solve.restitution_count; i++) stage_runner::run(runner, solve.restitution[i]);
    }
    stage_runner::run(runner, solve.store_impulses);
}

/** a group's blocks: its batches and joints as one block when it is the overflow group or small, else the batches in blocks that keep a contact's batches together, then the joints in blocks */
static void add_group_stages(BlockPool &pool, SolveContext &solve, const ContactSolver &contacts, uint32_t group, uint32_t joint_first, uint32_t joint_end) {
    const uint32_t batch_first = contacts.group_batch_start[group];
    const uint32_t batch_end = contacts.group_batch_start[group + 1];
    const uint32_t batch_count = batch_end - batch_first;
    const uint32_t joint_count = joint_end - joint_first;
    if (batch_count + joint_count == 0) return;

    stage_runner::Block *first_block = pool.blocks + pool.count;
    uint32_t contact_blocks = 0;
    if (group == 0 || pool.max_blocks == 1 || (batch_count <= MIN_BATCHES_PER_BLOCK && joint_count <= MIN_JOINTS_PER_BLOCK)) {
        pool.add_block(batch_first, batch_end, joint_first, joint_end);
        contact_blocks = batch_count > 0 ? 1 : 0;
    } else {
        const uint32_t batch_size = pool.block_size(batch_count, MIN_BATCHES_PER_BLOCK);
        for (uint32_t first = batch_first; first < batch_end;) {
            uint32_t end = first + batch_size < batch_end ? first + batch_size : batch_end;
            while (end < batch_end && contacts.batches[end].contact_index[0] == contacts.batches[end - 1].contact_index[0]) end++;
            pool.add_block(first, end, 0, 0);
            contact_blocks++;
            first = end;
        }
        const uint32_t joint_size = pool.block_size(joint_count, MIN_JOINTS_PER_BLOCK);
        for (uint32_t first = joint_first; first < joint_end; first += joint_size) {
            pool.add_block(batch_end, batch_end, first, first + joint_size < joint_end ? first + joint_size : joint_end);
        }
    }
    const uint32_t block_count = (uint32_t)(pool.blocks + pool.count - first_block);
    const uint32_t index = solve.group_count++;
    solve.warm_start[index] = pool.add_stage(STAGE_WARM_START, first_block, block_count);
    solve.push[index] = pool.add_stage(STAGE_PUSH, first_block, block_count);
    solve.relax[index] = pool.add_stage(STAGE_RELAX, first_block, block_count);
    if (contact_blocks > 0) solve.restitution[solve.restitution_count++] = pool.add_stage(STAGE_RESTITUTION, first_block, contact_blocks);
}

[[gnu::noinline]] static void solve(World &world, StepTimer &timer) {
    const float delta_time = world.delta_time;
    if (delta_time <= 0.0f) return;

    const WorldSettings::Solver &solver_settings = world.settings.solver;
    const float warm_start_ratio = solver_settings.warm_starting ? 1.0f : 0.0f;
    world.previous_time_step = delta_time;

    const uint32_t substeps = solver_settings.substeps > 0 ? solver_settings.substeps : 1;
    const float substep_time = delta_time / (float)substeps;
    const float inv_substep_time = 1.0f / substep_time;
    world.constraints.inv_substep_time = inv_substep_time;

    if (bodies::awake_count(world.bodies) == 0) return;

    void *split_task = islands::enqueue_split(world);
    JointContext joint_context = {nullptr, bodies::awake_count(world.bodies), substep_time, inv_substep_time,
                                  solver_settings.warm_starting};

    world.ccd.ccd_body_capacity = bodies::awake_count(world.bodies);
    world.ccd.ccd_bodies = {temp_allocator::allocate<CCD::Body>(world.temp_allocator, world.ccd.ccd_body_capacity), 0};

    const uint32_t active_body_count = bodies::awake_count(world.bodies);
    BodyState *states = contact_solver::reserve_states(world.bodies);
    BodyMotion *motions = temp_allocator::allocate<BodyMotion>(world.temp_allocator, active_body_count);

    const collections::Array<ConstraintId> &awake_joints = world.bodies.sets.sets[solver_set::AWAKE].joints;
    const uint32_t total_joints = awake_joints.length;

    collections::Span<ConstraintId> joint_ids = temp_allocator::allocate_span<ConstraintId>(world.temp_allocator, total_joints);
    uint32_t enabled_joints = 0;
    for (uint32_t i = 0; i < total_joints; i++) {
        ConstraintBase &joint = *constraints::get(world.constraints, awake_joints[i]);
        if (!joint.enabled) continue;
        joint_ids[enabled_joints++] = joint.id;
        constraints::prepare_joint_bodies(world.bodies, joint, joint_context);
    }
    joint_ids.length = enabled_joints;

    const float contact_hertz = scalar::min(solver_settings.contact_hertz, 0.125f * inv_substep_time);
    const Softness contact_softness = softness::make(contact_hertz, solver_settings.contact_damping_ratio, substep_time);
    const Softness static_softness = softness::make(2.0f * contact_hertz, 0.5f * solver_settings.contact_damping_ratio, substep_time);

    joint_context.states = states;

    collections::Span<uint32_t> joint_groups = temp_allocator::allocate_span<uint32_t>(world.temp_allocator, enabled_joints);
    collections::Span<Constraints::JointRef> joints_by_group = temp_allocator::allocate_span<Constraints::JointRef>(world.temp_allocator, enabled_joints);
    ContactSolver contacts = {};
    uint32_t group_joint_start[contact_solver::GRAPH_GROUP_COUNT + 1] = {};
    contact_solver::begin_colouring(contacts, world.temp_allocator, world.bodies);
    colour_joints(world, contacts, joint_ids, joint_groups, joints_by_group, group_joint_start);
    contact_solver::prepare(contacts, world, warm_start_ratio, contact_softness, static_softness, world.settings.narrowphase.speculative_contact_distance);

    const WorldSettings::Tasks &tasks = world.settings.tasks;
    const bool threaded = world.workers.length > 1 && tasks.enqueue_task != nullptr && tasks.finish_task != nullptr;
    const uint32_t batch_count = contacts.batches.length;
    const uint32_t work = batch_count + 2 * enabled_joints + active_body_count / 16;
    const uint32_t workers_with_work = work / MIN_WORK_PER_WORKER > 0 ? work / MIN_WORK_PER_WORKER : 1;
    const uint32_t worker_count = threaded ? (world.workers.length < workers_with_work ? world.workers.length : workers_with_work) : 1;
    const uint32_t max_blocks = worker_count > 1 ? BLOCKS_PER_WORKER * worker_count : 1;
    const uint32_t block_capacity = (3 + 2 * GROUP_COUNT) * max_blocks + GROUP_COUNT + 4;
    collections::Span<stage_runner::Block> blocks = temp_allocator::allocate_span<stage_runner::Block>(world.temp_allocator, block_capacity);

    BlockPool pool = {};
    pool.blocks = blocks.data;
    pool.max_blocks = max_blocks;

    SolveContext solve_context = {};
    solve_context.timer = &timer;
    solve_context.world = &world;
    solve_context.contacts = &contacts;
    solve_context.body_stage = {&world, motions, states, substep_time};
    solve_context.joint_context = &joint_context;
    solve_context.joints = joints_by_group.data;
    solve_context.group_joint_start = group_joint_start;
    solve_context.inv_substep_time = inv_substep_time;
    solve_context.substeps = substeps;
    solve_context.push_passes = solver_settings.push_passes;
    solve_context.relax_passes = solver_settings.relax_passes;
    solve_context.restitution_passes = solver_settings.restitution_passes;
    solve_context.warm_starting = warm_start_ratio > 0.0f;

    stage_runner::Block *body_blocks = pool.blocks + pool.count;
    const uint32_t body_block_count = pool.add_even_blocks(active_body_count, MIN_BODIES_PER_BLOCK);
    solve_context.read_motions = pool.add_stage(STAGE_READ_MOTIONS, body_blocks, body_block_count);
    solve_context.integrate_velocities = pool.add_stage(STAGE_INTEGRATE_VELOCITIES, body_blocks, body_block_count);
    solve_context.integrate_positions = pool.add_stage(STAGE_INTEGRATE_POSITIONS, body_blocks, body_block_count);

    stage_runner::Block *joint_blocks = pool.blocks + pool.count;
    const uint32_t joint_block_count = pool.add_even_blocks(enabled_joints, MIN_JOINTS_PER_BLOCK);
    solve_context.prepare_joint_rows = pool.add_stage(STAGE_PREPARE_JOINT_ROWS, joint_blocks, joint_block_count);

    stage_runner::Block *batch_blocks = pool.blocks + pool.count;
    const uint32_t batch_block_count = pool.add_even_blocks(batch_count, MIN_PREPARE_BATCHES_PER_BLOCK);
    solve_context.fill_batches = pool.add_stage(STAGE_FILL_BATCHES, batch_blocks, batch_block_count);
    solve_context.store_impulses = pool.add_stage(STAGE_STORE_IMPULSES, batch_blocks, batch_block_count);

    for (uint32_t group = 0; group < GROUP_COUNT; group++) {
        add_group_stages(pool, solve_context, contacts, group, group_joint_start[group], group_joint_start[group + 1]);
    }

    stage_runner::Runner runner;
    stage_runner::init(runner, pool.stages, execute_solve_block, run_solve_stages, &solve_context, worker_count);
    const uint32_t helpers = (pool.largest_stage < worker_count ? pool.largest_stage : worker_count) - 1;
    if (helpers == 0) {
        run_solve_stages(&solve_context, runner);
    } else {
        stage_runner::execute(runner, helpers, tasks.enqueue_task, tasks.finish_task, tasks.user_task_context);
    }
    temp_allocator::free_span(world.temp_allocator, blocks);

    constraints::append_joint_events(world.constraints, joint_ids, world.events.joints);

    contact_solver::release(contacts, world.temp_allocator);
    temp_allocator::free_span(world.temp_allocator, joints_by_group);
    temp_allocator::free_span(world.temp_allocator, joint_groups);
    temp_allocator::free(world.temp_allocator, joint_ids.data, total_joints);
    timer.finish(world.profile.restitution_store);
    if (split_task) tasks.finish_task(split_task, tasks.user_task_context);
    islands::begin_finish(world.islands);
    finish_positions(world, states);
    temp_allocator::free(world.temp_allocator, motions, active_body_count);
    timer.finish(world.profile.finish_positions);

    ccd::find_contacts(world, delta_time);
    timer.finish(world.profile.ccd_find);
    ccd::sort_bodies(world.ccd, world.temp_allocator);
    ccd::resolve_contacts(world);
    timer.finish(world.profile.ccd_sort_resolve);

    FinishOutput &tail = world.finish_outputs.serial;
    for (uint32_t i = 0; i < world.ccd.ccd_bodies.length; i++) {
        RigidBody *body = world.bodies.pool[world.ccd.ccd_bodies[i].body_index];
        BodySim &sim = bodies::sim(world.bodies, *body);
        rigid_body_step::derive_transform(*body, sim);
        if (broadphase::update_body(world.broadphase, body, sim)) pairs::mark_moved(world.pairs, *body);
        islands::finish_body(tail, world.islands, body, sim, world.settings, delta_time);
    }
    islands::merge_finish(world.islands, tail);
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
    update_pairs(world, timer);
    uint32_t first_woken = bodies::awake_count(world.bodies);
    collide(world);
    timer.finish(world.profile.collide);
    update_contact_states(world, first_woken);
    timer.finish(world.profile.contact_states_islands);
    solve(world, timer);
    if (clock_ns) world.profile.total = clock_ns() - start;
    __atomic_store_n(&world.stepping, false, __ATOMIC_RELAXED);
}

}  // namespace update

TUMBLE_NAMESPACE_END
