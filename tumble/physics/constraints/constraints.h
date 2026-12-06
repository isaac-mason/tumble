#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/constraints/constraint_id.h"
#include "tumble/physics/constraints/constraint_part/softness.h"
#include "tumble/physics/constraints/joint_solver.h"
#include "tumble/physics/events.h"
#include "tumble/physics/island_links.h"
#include "tumble/util/assert.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct World;

// a world's user constraints, a pool per type; every record starts with the base

enum class ConstraintSpace : uint32_t {
    /** points given in world space */
    WORLD = 0,
    /** points given relative to each body */
    LOCAL = 1,
};

/** the fields every constraint record begins with: `struct PointConstraint { ConstraintBase base; ... }` */
struct ConstraintBase {
#ifdef TUMBLE_DEBUG
    const World *owner = nullptr;
#endif
    /** in the pool's free list, so skipped */
    bool pooled;
    bool enabled;
    /** its bodies may collide with each other; while off, no pair is made between them */
    bool collide_connected;
    ConstraintId id;
    uint32_t index;
    uint32_t sequence;
    /** the solver set holding it (solver_set::NONE for a joint between bodies none of which is dynamic) and its place in that set's joints */
    uint32_t set_index;
    uint32_t local_index;
    /** its island, in the list of joints of the island of its dynamic body; none when no body is dynamic */
    IslandLinks island;
    /** the place in Constraints::list, which orders the solve at equal priority, as jolt's constraint index; ~0u when not in it */
    uint32_t list_index;
    uint64_t user_data;
    uint32_t body_index_a;
    uint32_t body_index_b;
    float constraint_hertz;
    float constraint_damping_ratio;
    float force_threshold;
    float torque_threshold;
    /** reached a threshold in this step's solve, so its joint event is due */
    bool threshold_reached;
    Softness softness;
    JointBody body_a;
    JointBody body_b;
    float inv_mass_a;
    float inv_mass_b;
    Mat4f inv_inertia_a;
    Mat4f inv_inertia_b;
    bool fixed_rotation;
};

namespace constraints {

inline ConstraintBase make_constraint_base() {
    ConstraintBase base = {};
    base.pooled = true;
    base.enabled = true;
    base.id = constraint_id::INVALID_CONSTRAINT_ID;
    base.index = ~0u;
    base.sequence = ~0u;
    base.set_index = ~0u;
    base.list_index = ~0u;
    base.body_index_a = ~0u;
    base.body_index_b = ~0u;
    base.constraint_hertz = 60.0f;
    base.constraint_damping_ratio = 2.0f;
    base.force_threshold = scalar::FLOAT_MAX;
    base.torque_threshold = scalar::FLOAT_MAX;
    return base;
}

/** what every type's settings carry over to the base on create */
template <typename Settings>
void apply_settings(ConstraintBase &base, const Settings &settings) {
    TUMBLE_ASSERT(settings.constraint_hertz >= 0.0f && settings.constraint_hertz <= scalar::FLOAT_MAX);
    TUMBLE_ASSERT(settings.constraint_damping_ratio >= 0.0f && settings.constraint_damping_ratio <= scalar::FLOAT_MAX);
    TUMBLE_ASSERT(settings.force_threshold >= 0.0f && settings.torque_threshold >= 0.0f);
    base.constraint_hertz = settings.constraint_hertz;
    base.constraint_damping_ratio = settings.constraint_damping_ratio;
    base.force_threshold = settings.force_threshold;
    base.torque_threshold = settings.torque_threshold;
    base.user_data = settings.user_data;
    base.collide_connected = settings.collide_connected;
}

}  // namespace constraints

struct Constraints {
#ifdef TUMBLE_DEBUG
    const World *owner = nullptr;
#endif
      // namespace constraints

    /** a joint's record and type, resolved once for the passes that visit it many times a step */
    struct JointRef {
        ConstraintBase *base;
        ConstraintType type;
    };

    /** one type's records, `stride` bytes each, with a free list; constraints.cpp sets the stride from the type */
    struct Pool {
        ConstraintType type;
        uint32_t stride;
        collections::Array<uint8_t> storage;
        collections::Array<uint32_t> free_indices;
        /** records in storage, live and free */
        uint32_t count;
    };


    /** indexed by ConstraintType; a pool with stride 0 has never been used */
    Pool pools[constraint_id::CONSTRAINT_TYPE_COUNT];
    /** every live constraint, in creation order but for removal moving the last into the gap, as jolt's constraint manager */
    collections::Array<ConstraintId> list;
    /** the last step's substeps per second, which turns a substep impulse into a force; 0 before the first step */
    float inv_substep_time;
};

namespace constraints {

inline ConstraintBase *base_at(Constraints::Pool &pool, uint32_t index) {
    return reinterpret_cast<ConstraintBase *>(pool.storage.data + index * pool.stride);
}

inline const ConstraintBase *base_at(const Constraints::Pool &pool, uint32_t index) {
    return reinterpret_cast<const ConstraintBase *>(pool.storage.data + index * pool.stride);
}

/** the sequence for a constraint taking the record: the record's last sequence plus one, so an id its last constraint had stops naming the new one */
inline uint32_t next_sequence(const Constraints::Pool &pool, uint32_t index) {
    return (base_at(pool, index)->sequence + 1) & constraint_id::SEQUENCE_MASK;
}

}
namespace constraints {

Constraints create();

/** the type's pool, its stride set on first use */
Constraints::Pool &ensure_pool(Constraints &constraints, ConstraintType type);
/** a free record index of the pool, reusing a freed one or appending one whose sequence is 0; ~0u (Error::QUOTA) when the pool holds MAX_CONSTRAINT_INDEX + 1 records */
uint32_t allocate_index(Constraints::Pool &pool);
/** the constraint at the end of the world's list, in creation order */
void add_to_list(Constraints &constraints, ConstraintBase &constraint);
/** takes the constraint out of the list, the last one moving into its place */
void remove_from_list(Constraints &constraints, ConstraintBase &constraint);
/** the record of the id, or null when its sequence no longer matches */
ConstraintBase *get(Constraints &constraints, ConstraintId id);
const ConstraintBase *get(const Constraints &constraints, ConstraintId id);

/**
 * a new constraint's id on both bodies and at the end of the list; without collide_connected, the pair between the
 * bodies and its contacts are dropped
 */
void link(World &world, ConstraintBase &constraint, RigidBody &body_a, RigidBody &body_b);
/**
 * a disabled constraint holds nothing and is in no island, so its bodies may sleep apart; enabled again it joins their
 * islands and wakes a sleeping body, as on create. false when the id names no constraint
 */
bool set_enabled(World &world, ConstraintId id, bool enabled);
/** frees a constraint of any type and unlinks it from both bodies; false when the id names no constraint */
bool remove(World &world, ConstraintId id);
/** frees every constraint of the body, out of its islands */
void destroy_body_constraints(World &world, RigidBody &body);

/** by the order they were created */
void sort_constraint_ids(const Constraints &constraints, collections::Span<ConstraintId> ids);

void prepare_joints(Constraints &constraints, Bodies &bodies, collections::Span<const ConstraintId> ids, const JointContext &context);
void prepare_joint(Bodies &bodies, ConstraintBase &base, const JointContext &context);
/** prepare_joint in two parts: the bodies the joint's rows are between, which colouring needs, then the rows, which read nothing of other joints */
void prepare_joint_bodies(Bodies &bodies, ConstraintBase &base, const JointContext &context);
void prepare_joint_rows(Bodies &bodies, ConstraintBase &base, ConstraintType type, const JointContext &context);
void warm_start_joints(Constraints &constraints, collections::Span<const ConstraintId> ids, const JointContext &context);
void warm_start_joints(collections::Span<const Constraints::JointRef> joints, const JointContext &context);
/** with use_bias, marks threshold_reached on each joint whose reaction reaches its force or torque threshold */
void solve_joints(Constraints &constraints, collections::Span<const ConstraintId> ids, const JointContext &context, bool use_bias);
void solve_joints(collections::Span<const Constraints::JointRef> joints, const JointContext &context, bool use_bias);
/** a joint event for each of the ids whose threshold this step's solve reached, in the order of the ids */
void append_joint_events(const Constraints &constraints, collections::Span<const ConstraintId> ids, collections::Array<JointEvent> &events);

/** world space, N, on body b, as of the last step; zero for an id naming no constraint */
Vec3f get_constraint_force(const Constraints &constraints, ConstraintId id);
/** world space, N m, on body b, the torque of the force about the anchor aside; zero for an id naming no constraint */
Vec3f get_constraint_torque(const Constraints &constraints, ConstraintId id);

// false, or 0 read, for an id naming no constraint

/** the stiffness the constraint holds with, hertz, and its damping ratio, each at least 0 */
bool set_constraint_tuning(Constraints &constraints, ConstraintId id, float hertz, float damping_ratio);
bool get_constraint_tuning(const Constraints &constraints, ConstraintId id, float &out_hertz, float &out_damping_ratio);
/** N, at least 0: a joint event each step the constraint force reaches it, so 0 reports each step it is awake */
bool set_force_threshold(Constraints &constraints, ConstraintId id, float threshold);
float get_force_threshold(const Constraints &constraints, ConstraintId id);
/** N m, at least 0 */
bool set_torque_threshold(Constraints &constraints, ConstraintId id, float threshold);
float get_torque_threshold(const Constraints &constraints, ConstraintId id);
/**
 * whether the constraint's bodies collide with each other. turned off, the pair between them and its contacts are
 * dropped; turned on, the pair is found again by the next step unless another constraint between them is off
 */
bool set_collide_connected(World &world, ConstraintId id, bool collide_connected);
bool get_collide_connected(const Constraints &constraints, ConstraintId id);
/** whether a constraint between the bodies has collide_connected off, walking the body with fewer constraints */
bool keeps_apart(const Constraints &constraints, const RigidBody &body_a, const RigidBody &body_b);
/** false when a constraint between the bodies has collide_connected off */
inline bool should_bodies_collide(const Constraints &constraints, const RigidBody &body_a, const RigidBody &body_b) {
    return body_a.constraint_ids.length == 0 || body_b.constraint_ids.length == 0 || !keeps_apart(constraints, body_a, body_b);
}
bool set_user_data(Constraints &constraints, ConstraintId id, uint64_t user_data);
uint64_t get_user_data(const Constraints &constraints, ConstraintId id);

/** the body's shape centre of mass moved by delta_com in its local space: each of its constraints moves its point on the body to match */
void notify_shape_changed(Constraints &constraints, const RigidBody &body, Vec3f delta_com);

/** swap-removes the id from the body's list */
void remove_constraint_id_from_body(RigidBody &body, ConstraintId id);

}  // namespace constraints

TUMBLE_NAMESPACE_END
