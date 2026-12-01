#include "tumble/physics/constraints/constraints.h"

#include "tumble/util/error.h"
#include "tumble/physics/body/motion_type.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/broadphase/broadphase.h"
#include "tumble/physics/constraints/cone_constraint.h"
#include "tumble/physics/constraints/distance_constraint.h"
#include "tumble/physics/constraints/fixed_constraint.h"
#include "tumble/physics/constraints/hinge_constraint.h"
#include "tumble/physics/constraints/point_constraint.h"
#include "tumble/physics/constraints/six_dof_constraint.h"
#include "tumble/physics/constraints/slider_constraint.h"
#include "tumble/physics/constraints/swing_twist_constraint.h"
#include "tumble/physics/pairs.h"
#include "tumble/physics/world.h"
#include "tumble/util/assert.h"
#include "tumble/util/mem.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace constraints {

template <typename T>
static constexpr uint32_t record_stride() {
    return (uint32_t)((sizeof(T) + alignof(T) - 1) & ~(alignof(T) - 1));
}

template <typename T>
static T &record_at(Constraints::Pool &pool, uint32_t index) {
    return *reinterpret_cast<T *>(base_at(pool, index));
}

template <typename T>
static const T &record_at(const Constraints::Pool &pool, uint32_t index) {
    return *reinterpret_cast<const T *>(base_at(pool, index));
}

template <typename T>
static T &record_of(ConstraintBase &base) {
    return reinterpret_cast<T &>(base);
}

template <typename T>
static const T &record_of(const ConstraintBase &base) {
    return reinterpret_cast<const T &>(base);
}

static bool is_body_live(const Bodies &bodies, uint32_t index) {
    return index < bodies.pool.length && bodies.pool[index] != nullptr && bodies.sequences[index] != bodies::SLOT_FREE;
}

Constraints create() {
    Constraints constraints = {};
    for (uint32_t type = 0; type < constraint_id::CONSTRAINT_TYPE_COUNT; type++) {
        constraints.pools[(uint32_t)type].type = (ConstraintType)type;
    }
    return constraints;
}

void add_to_list(Constraints &constraints, ConstraintBase &constraint) {
    constraints.list.push(constraint.id);
    constraint.list_index = constraints.list.length - 1;
}

void remove_from_list(Constraints &constraints, ConstraintBase &constraint) {
    const uint32_t list_index = constraint.list_index;
    if (list_index == ~0u) return;
    const uint32_t last_index = constraints.list.length - 1;
    if (list_index != last_index) {
        const ConstraintId last_id = constraints.list[last_index];
        constraints.list[list_index] = last_id;
        get(constraints, last_id)->list_index = list_index;
    }
    constraints.list.length = last_index;
    constraint.list_index = ~0u;
}

Constraints::Pool &ensure_pool(Constraints &constraints, ConstraintType type) {
    TUMBLE_ASSERT((uint32_t)type < constraint_id::CONSTRAINT_TYPE_COUNT);
    Constraints::Pool &pool = constraints.pools[(uint32_t)type];
    if (pool.stride != 0) return pool;
    pool.type = type;
    switch (type) {
        case ConstraintType::POINT:
            pool.stride = record_stride<PointConstraint>();
            break;
        case ConstraintType::DISTANCE:
            pool.stride = record_stride<DistanceConstraint>();
            break;
        case ConstraintType::FIXED:
            pool.stride = record_stride<FixedConstraint>();
            break;
        case ConstraintType::CONE:
            pool.stride = record_stride<ConeConstraint>();
            break;
        case ConstraintType::HINGE:
            pool.stride = record_stride<HingeConstraint>();
            break;
        case ConstraintType::SLIDER:
            pool.stride = record_stride<SliderConstraint>();
            break;
        case ConstraintType::SWING_TWIST:
            pool.stride = record_stride<SwingTwistConstraint>();
            break;
        case ConstraintType::SIX_DOF:
            pool.stride = record_stride<SixDOFConstraint>();
            break;
        // there are no user constraint types
        default:
            TUMBLE_ASSERT(false);
            break;
    }
    return pool;
}

ConstraintBase *get(Constraints &constraints, ConstraintId id) {
    const ConstraintType type = constraint_id::type(id);
    if ((uint32_t)type >= constraint_id::CONSTRAINT_TYPE_COUNT) return nullptr;
    Constraints::Pool &pool = constraints.pools[(uint32_t)type];
    const uint32_t index = constraint_id::index(id);
    if (pool.stride == 0 || index >= pool.count) return nullptr;
    ConstraintBase *constraint = base_at(pool, index);
    if (constraint->pooled || constraint->sequence != constraint_id::sequence(id)) return nullptr;
    return constraint;
}

const ConstraintBase *get(const Constraints &constraints, ConstraintId id) { return get(const_cast<Constraints &>(constraints), id); }

/** unlinks a live constraint from both bodies and the list, and frees its record */
static void free_constraint(Constraints &constraints, Bodies &bodies, ConstraintBase &constraint) {
    const uint32_t a = constraint.body_index_a;
    const uint32_t b = constraint.body_index_b;
    if (is_body_live(bodies, a)) remove_constraint_id_from_body(*bodies.pool[a], constraint.id);
    if (a != b && is_body_live(bodies, b)) remove_constraint_id_from_body(*bodies.pool[b], constraint.id);
    remove_from_list(constraints, constraint);
    constraints.pools[(uint32_t)constraint_id::type(constraint.id)].free_indices.push(constraint.index);
    constraint.pooled = true;
}

static void drop_pair(World &world, RigidBody &body_a, RigidBody &body_b) {
    pairs::remove_pair(world.pairs, world.contacts, world.bodies, body_a, body_b, world.events);
}

static void find_pair_again(World &world, uint32_t body_index_a, uint32_t body_index_b) {
    if (body_index_a == body_index_b || !is_body_live(world.bodies, body_index_a) || !is_body_live(world.bodies, body_index_b)) return;
    RigidBody &body_a = *world.bodies.pool[body_index_a];
    RigidBody &body_b = *world.bodies.pool[body_index_b];
    RigidBody &marked = body_a.broadphase_node != -1 ? body_a : body_b;
    broadphase::mark_body_moved(world.broadphase, &marked);
    pairs::mark_moved(world.pairs, marked);
}

void link(World &world, ConstraintBase &constraint, RigidBody &body_a, RigidBody &body_b) {
    if (!constraint.collide_connected && &body_a != &body_b) drop_pair(world, body_a, body_b);
    body_a.constraint_ids.push(constraint.id);
    if (&body_a != &body_b) body_b.constraint_ids.push(constraint.id);
    add_to_list(world.constraints, constraint);
}

bool remove(World &world, ConstraintId id) {
    ConstraintBase *constraint = get(world.constraints, id);
    if (constraint == nullptr) return false;
    const bool kept_apart = !constraint->collide_connected;
    const uint32_t body_index_a = constraint->body_index_a;
    const uint32_t body_index_b = constraint->body_index_b;
    free_constraint(world.constraints, world.bodies, *constraint);
    if (kept_apart) find_pair_again(world, body_index_a, body_index_b);
    return true;
}

bool keeps_apart(const Constraints &constraints, const RigidBody &body_a, const RigidBody &body_b) {
    const bool walk_a = body_a.constraint_ids.length <= body_b.constraint_ids.length;
    const collections::Array<ConstraintId> &ids = walk_a ? body_a.constraint_ids : body_b.constraint_ids;
    const uint32_t other = walk_a ? body_b.index : body_a.index;
    for (uint32_t i = 0; i < ids.length; i++) {
        const ConstraintId id = ids[i];
        const ConstraintBase &base = *base_at(constraints.pools[(uint32_t)constraint_id::type(id)], constraint_id::index(id));
        if (!base.collide_connected && (base.body_index_a == other || base.body_index_b == other)) return true;
    }
    return false;
}

bool set_collide_connected(World &world, ConstraintId id, bool collide_connected) {
    ConstraintBase *base = get(world.constraints, id);
    if (base == nullptr) return false;
    if (base->collide_connected == collide_connected) return true;
    base->collide_connected = collide_connected;
    if (collide_connected) {
        find_pair_again(world, base->body_index_a, base->body_index_b);
    } else if (base->body_index_a != base->body_index_b) {
        drop_pair(world, *world.bodies.pool[base->body_index_a], *world.bodies.pool[base->body_index_b]);
    }
    return true;
}

bool get_collide_connected(const Constraints &constraints, ConstraintId id) {
    const ConstraintBase *base = get(constraints, id);
    return base != nullptr && base->collide_connected;
}

void destroy_body_constraints(Constraints &constraints, Bodies &bodies, RigidBody &body) {
    // backwards, since removing swap-removes from this body's list
    for (uint32_t i = body.constraint_ids.length; i-- > 0;) {
        if (i >= body.constraint_ids.length) continue;
        ConstraintBase *constraint = get(constraints, body.constraint_ids[i]);
        if (constraint != nullptr) free_constraint(constraints, bodies, *constraint);
    }
    body.constraint_ids.length = 0;
}

void notify_shape_changed(Constraints &constraints, const RigidBody &body, Vec3f delta_com) {
    for (uint32_t i = 0; i < body.constraint_ids.length; i++) {
        const ConstraintId id = body.constraint_ids[i];
        Constraints::Pool &pool = constraints.pools[(uint32_t)constraint_id::type(id)];
        const uint32_t index = constraint_id::index(id);
        switch (constraint_id::type(id)) {
            case ConstraintType::POINT:
                point_constraint::notify_shape_changed(record_at<PointConstraint>(pool, index), body.id, delta_com);
                break;
            case ConstraintType::DISTANCE:
                distance_constraint::notify_shape_changed(record_at<DistanceConstraint>(pool, index), body.id, delta_com);
                break;
            case ConstraintType::FIXED:
                fixed_constraint::notify_shape_changed(record_at<FixedConstraint>(pool, index), body.id, delta_com);
                break;
            case ConstraintType::CONE:
                cone_constraint::notify_shape_changed(record_at<ConeConstraint>(pool, index), body.id, delta_com);
                break;
            case ConstraintType::HINGE:
                hinge_constraint::notify_shape_changed(record_at<HingeConstraint>(pool, index), body.id, delta_com);
                break;
            case ConstraintType::SLIDER:
                slider_constraint::notify_shape_changed(record_at<SliderConstraint>(pool, index), body.id, delta_com);
                break;
            case ConstraintType::SWING_TWIST:
                swing_twist_constraint::notify_shape_changed(record_at<SwingTwistConstraint>(pool, index), body.id,
                                                             delta_com);
                break;
            case ConstraintType::SIX_DOF:
                six_dof_constraint::notify_shape_changed(record_at<SixDOFConstraint>(pool, index), body.id, delta_com);
                break;
            default:
                TUMBLE_ASSERT(false);
                break;
        }
    }
}

void get_constraint_iteration_overrides(Constraints::IterationOverrides &out, const Constraints &constraints, ConstraintId id) {
    out.velocity = 0;
    out.position = 0;
    const ConstraintType type = constraint_id::type(id);
    if ((uint32_t)type >= constraint_id::CONSTRAINT_TYPE_COUNT) return;
    const Constraints::Pool &pool = constraints.pools[(uint32_t)type];
    if (pool.stride == 0) return;
    const uint32_t index = constraint_id::index(id);
    TUMBLE_ASSERT(index < pool.count);
    switch (type) {
        case ConstraintType::POINT:
            point_constraint::get_iteration_overrides(out, record_at<PointConstraint>(pool, index));
            break;
        case ConstraintType::DISTANCE:
            distance_constraint::get_iteration_overrides(out, record_at<DistanceConstraint>(pool, index));
            break;
        case ConstraintType::FIXED:
            fixed_constraint::get_iteration_overrides(out, record_at<FixedConstraint>(pool, index));
            break;
        case ConstraintType::CONE:
            cone_constraint::get_iteration_overrides(out, record_at<ConeConstraint>(pool, index));
            break;
        case ConstraintType::HINGE:
            hinge_constraint::get_iteration_overrides(out, record_at<HingeConstraint>(pool, index));
            break;
        case ConstraintType::SLIDER:
            slider_constraint::get_iteration_overrides(out, record_at<SliderConstraint>(pool, index));
            break;
        case ConstraintType::SWING_TWIST:
            swing_twist_constraint::get_iteration_overrides(out, record_at<SwingTwistConstraint>(pool, index));
            break;
        case ConstraintType::SIX_DOF:
            six_dof_constraint::get_iteration_overrides(out, record_at<SixDOFConstraint>(pool, index));
            break;
        default:
            break;
    }
}

static uint32_t list_index_of(const Constraints &constraints, ConstraintId id) {
    const Constraints::Pool &pool = constraints.pools[(uint32_t)constraint_id::type(id)];
    return base_at(pool, constraint_id::index(id))->list_index;
}

void sort_constraint_ids(const Constraints &constraints, collections::Span<ConstraintId> ids) {
    // an island's constraint list is short
    sort::insertion_sort(ids.data, ids.data + ids.length, [&](ConstraintId a, ConstraintId b) { return list_index_of(constraints, a) < list_index_of(constraints, b); });
}

void update_sleeping(Constraints &constraints, const Bodies &bodies) {
    for (uint32_t type = 0; type < constraint_id::CONSTRAINT_TYPE_COUNT; type++) {
        Constraints::Pool &pool = constraints.pools[(uint32_t)type];
        for (uint32_t i = 0; i < pool.count; i++) {
            ConstraintBase *constraint = base_at(pool, i);
            if (constraint->pooled) continue;
            const RigidBody *body_a = bodies.pool[constraint->body_index_a];
            const RigidBody *body_b = bodies.pool[constraint->body_index_b];
            // asleep unless a body is active; a static body never is
            constraint->sleeping = !rigid_body::is_active(*body_a) && !rigid_body::is_active(*body_b);
        }
    }
}

static void prepare_base(ConstraintBase &base, Bodies &bodies, const JointContext &context) {
    RigidBody &body_a = *bodies.pool[base.body_index_a];
    RigidBody &body_b = *bodies.pool[base.body_index_b];
    const float hertz = scalar::min(base.constraint_hertz, 0.25f * context.inv_substep_time);
    base.softness = softness::make(hertz, base.constraint_damping_ratio, context.substep_time);
    base.body_a = joint_solver::prepare_body(body_a, context.static_slot);
    base.body_b = joint_solver::prepare_body(body_b, context.static_slot);
    base.inv_mass_a = joint_solver::inv_mass(body_a);
    base.inv_mass_b = joint_solver::inv_mass(body_b);
    base.inv_inertia_a = joint_solver::inv_inertia(body_a, context.step_stamp);
    base.inv_inertia_b = joint_solver::inv_inertia(body_b, context.step_stamp);
    base.fixed_rotation = !joint_solver::can_rotate(mat4f::add(base.inv_inertia_a, base.inv_inertia_b));
    base.threshold_reached = false;
}

template <typename Each>
static void each_joint(Constraints &constraints, collections::Span<const ConstraintId> ids, Each &&each) {
    for (uint32_t i = 0; i < ids.length; i++) {
        const ConstraintType type = constraint_id::type(ids[i]);
        if ((uint32_t)type >= constraint_id::CONSTRAINT_TYPE_COUNT) continue;
        Constraints::Pool &pool = constraints.pools[(uint32_t)type];
        if (pool.stride == 0) continue;
        each(type, pool, constraint_id::index(ids[i]));
    }
}

static void prepare_joint(ConstraintType type, ConstraintBase &base, Bodies &bodies, const JointContext &context) {
    prepare_base(base, bodies, context);
    switch (type) {
        case ConstraintType::HINGE:
            hinge_constraint::prepare(record_of<HingeConstraint>(base), bodies, context);
            break;
        case ConstraintType::SLIDER:
            slider_constraint::prepare(record_of<SliderConstraint>(base), bodies, context);
            break;
        case ConstraintType::POINT:
            point_constraint::prepare(record_of<PointConstraint>(base), bodies, context);
            break;
        case ConstraintType::FIXED:
            fixed_constraint::prepare(record_of<FixedConstraint>(base), bodies, context);
            break;
        case ConstraintType::DISTANCE:
            distance_constraint::prepare(record_of<DistanceConstraint>(base), bodies, context);
            break;
        case ConstraintType::CONE:
            cone_constraint::prepare(record_of<ConeConstraint>(base), bodies, context);
            break;
        case ConstraintType::SWING_TWIST:
            swing_twist_constraint::prepare(record_of<SwingTwistConstraint>(base), bodies, context);
            break;
        case ConstraintType::SIX_DOF:
            six_dof_constraint::prepare(record_of<SixDOFConstraint>(base), bodies, context);
            break;
        default:
            break;
    }
}

void prepare_joint(Bodies &bodies, ConstraintBase &base, const JointContext &context) { prepare_joint(constraint_id::type(base.id), base, bodies, context); }

void prepare_joints(Constraints &constraints, Bodies &bodies, collections::Span<const ConstraintId> ids, const JointContext &context) {
    each_joint(constraints, ids, [&](ConstraintType type, Constraints::Pool &pool, uint32_t index) { prepare_joint(type, *base_at(pool, index), bodies, context); });
}

static void warm_start_joint(ConstraintType type, ConstraintBase &base, const JointContext &context) {
    switch (type) {
        case ConstraintType::HINGE:
            hinge_constraint::warm_start(record_of<HingeConstraint>(base), context);
            break;
        case ConstraintType::SLIDER:
            slider_constraint::warm_start(record_of<SliderConstraint>(base), context);
            break;
        case ConstraintType::POINT:
            point_constraint::warm_start(record_of<PointConstraint>(base), context);
            break;
        case ConstraintType::FIXED:
            fixed_constraint::warm_start(record_of<FixedConstraint>(base), context);
            break;
        case ConstraintType::DISTANCE:
            distance_constraint::warm_start(record_of<DistanceConstraint>(base), context);
            break;
        case ConstraintType::CONE:
            cone_constraint::warm_start(record_of<ConeConstraint>(base), context);
            break;
        case ConstraintType::SWING_TWIST:
            swing_twist_constraint::warm_start(record_of<SwingTwistConstraint>(base), context);
            break;
        case ConstraintType::SIX_DOF:
            six_dof_constraint::warm_start(record_of<SixDOFConstraint>(base), context);
            break;
        default:
            break;
    }
}

void warm_start_joints(Constraints &constraints, collections::Span<const ConstraintId> ids, const JointContext &context) {
    each_joint(constraints, ids, [&](ConstraintType type, Constraints::Pool &pool, uint32_t index) { warm_start_joint(type, *base_at(pool, index), context); });
}

void warm_start_joints(collections::Span<const Constraints::JointRef> joints, const JointContext &context) {
    for (uint32_t i = 0; i < joints.length; i++) warm_start_joint(joints[i].type, *joints[i].base, context);
}

struct ReactionImpulse {
    Vec3f linear;
    Vec3f angular;
};

static ReactionImpulse reaction_impulse(ConstraintType type, const ConstraintBase &base) {
    switch (type) {
        case ConstraintType::HINGE: {
            const HingeConstraint &constraint = record_of<HingeConstraint>(base);
            return {hinge_constraint::get_linear_impulse(constraint), hinge_constraint::get_angular_impulse(constraint)};
        }
        case ConstraintType::SLIDER: {
            const SliderConstraint &constraint = record_of<SliderConstraint>(base);
            return {slider_constraint::get_linear_impulse(constraint), slider_constraint::get_angular_impulse(constraint)};
        }
        case ConstraintType::POINT: {
            const PointConstraint &constraint = record_of<PointConstraint>(base);
            return {point_constraint::get_linear_impulse(constraint), point_constraint::get_angular_impulse(constraint)};
        }
        case ConstraintType::FIXED: {
            const FixedConstraint &constraint = record_of<FixedConstraint>(base);
            return {fixed_constraint::get_linear_impulse(constraint), fixed_constraint::get_angular_impulse(constraint)};
        }
        case ConstraintType::DISTANCE: {
            const DistanceConstraint &constraint = record_of<DistanceConstraint>(base);
            return {distance_constraint::get_linear_impulse(constraint), distance_constraint::get_angular_impulse(constraint)};
        }
        case ConstraintType::CONE: {
            const ConeConstraint &constraint = record_of<ConeConstraint>(base);
            return {cone_constraint::get_linear_impulse(constraint), cone_constraint::get_angular_impulse(constraint)};
        }
        case ConstraintType::SWING_TWIST: {
            const SwingTwistConstraint &constraint = record_of<SwingTwistConstraint>(base);
            return {swing_twist_constraint::get_linear_impulse(constraint), swing_twist_constraint::get_angular_impulse(constraint)};
        }
        case ConstraintType::SIX_DOF: {
            const SixDOFConstraint &constraint = record_of<SixDOFConstraint>(base);
            return {six_dof_constraint::get_linear_impulse(constraint), six_dof_constraint::get_angular_impulse(constraint)};
        }
        default:
            return {vec3f::zero(), vec3f::zero()};
    }
}

static void check_thresholds(ConstraintBase &base, ConstraintType type, float inv_substep_time) {
    if (base.threshold_reached || (base.force_threshold == scalar::FLOAT_MAX && base.torque_threshold == scalar::FLOAT_MAX)) return;
    const ReactionImpulse impulse = reaction_impulse(type, base);
    const float force = vec3f::length(impulse.linear) * inv_substep_time;
    const float torque = vec3f::length(impulse.angular) * inv_substep_time;
    base.threshold_reached = force >= base.force_threshold || torque >= base.torque_threshold;
}

static void solve_joint(ConstraintType type, ConstraintBase &base, const JointContext &context, bool use_bias) {
    switch (type) {
        case ConstraintType::HINGE:
            hinge_constraint::solve(record_of<HingeConstraint>(base), context, use_bias);
            break;
        case ConstraintType::SLIDER:
            slider_constraint::solve(record_of<SliderConstraint>(base), context, use_bias);
            break;
        case ConstraintType::POINT:
            point_constraint::solve(record_of<PointConstraint>(base), context, use_bias);
            break;
        case ConstraintType::FIXED:
            fixed_constraint::solve(record_of<FixedConstraint>(base), context, use_bias);
            break;
        case ConstraintType::DISTANCE:
            distance_constraint::solve(record_of<DistanceConstraint>(base), context, use_bias);
            break;
        case ConstraintType::CONE:
            cone_constraint::solve(record_of<ConeConstraint>(base), context, use_bias);
            break;
        case ConstraintType::SWING_TWIST:
            swing_twist_constraint::solve(record_of<SwingTwistConstraint>(base), context, use_bias);
            break;
        case ConstraintType::SIX_DOF:
            six_dof_constraint::solve(record_of<SixDOFConstraint>(base), context, use_bias);
            break;
        default:
            break;
    }
    if (use_bias) check_thresholds(base, type, context.inv_substep_time);
}

void solve_joints(Constraints &constraints, collections::Span<const ConstraintId> ids, const JointContext &context, bool use_bias) {
    each_joint(constraints, ids, [&](ConstraintType type, Constraints::Pool &pool, uint32_t index) { solve_joint(type, *base_at(pool, index), context, use_bias); });
}

void solve_joints(collections::Span<const Constraints::JointRef> joints, const JointContext &context, bool use_bias) {
    for (uint32_t i = 0; i < joints.length; i++) solve_joint(joints[i].type, *joints[i].base, context, use_bias);
}

void append_joint_events(const Constraints &constraints, collections::Span<const ConstraintId> ids, collections::Array<JointEvent> &events) {
    for (uint32_t i = 0; i < ids.length; i++) {
        const ConstraintBase *base = get(constraints, ids[i]);
        if (base != nullptr && base->threshold_reached) events.push({base->id, base->user_data});
    }
}

static ReactionImpulse reaction_impulse_of(const Constraints &constraints, ConstraintId id) {
    if (get(constraints, id) == nullptr) return {vec3f::zero(), vec3f::zero()};
    const ConstraintType type = constraint_id::type(id);
    return reaction_impulse(type, *base_at(constraints.pools[(uint32_t)type], constraint_id::index(id)));
}

Vec3f get_constraint_force(const Constraints &constraints, ConstraintId id) {
    return vec3f::scale(reaction_impulse_of(constraints, id).linear, constraints.inv_substep_time);
}

Vec3f get_constraint_torque(const Constraints &constraints, ConstraintId id) {
    return vec3f::scale(reaction_impulse_of(constraints, id).angular, constraints.inv_substep_time);
}

bool set_constraint_tuning(Constraints &constraints, ConstraintId id, float hertz, float damping_ratio) {
    TUMBLE_ASSERT(hertz >= 0.0f && hertz <= scalar::FLOAT_MAX);
    TUMBLE_ASSERT(damping_ratio >= 0.0f && damping_ratio <= scalar::FLOAT_MAX);
    ConstraintBase *base = get(constraints, id);
    if (base == nullptr) return false;
    base->constraint_hertz = hertz;
    base->constraint_damping_ratio = damping_ratio;
    return true;
}

bool get_constraint_tuning(const Constraints &constraints, ConstraintId id, float &out_hertz, float &out_damping_ratio) {
    const ConstraintBase *base = get(constraints, id);
    out_hertz = base == nullptr ? 0.0f : base->constraint_hertz;
    out_damping_ratio = base == nullptr ? 0.0f : base->constraint_damping_ratio;
    return base != nullptr;
}

bool set_force_threshold(Constraints &constraints, ConstraintId id, float threshold) {
    TUMBLE_ASSERT(threshold >= 0.0f);
    ConstraintBase *base = get(constraints, id);
    if (base == nullptr) return false;
    base->force_threshold = threshold;
    return true;
}

float get_force_threshold(const Constraints &constraints, ConstraintId id) {
    const ConstraintBase *base = get(constraints, id);
    return base == nullptr ? 0.0f : base->force_threshold;
}

bool set_torque_threshold(Constraints &constraints, ConstraintId id, float threshold) {
    TUMBLE_ASSERT(threshold >= 0.0f);
    ConstraintBase *base = get(constraints, id);
    if (base == nullptr) return false;
    base->torque_threshold = threshold;
    return true;
}

float get_torque_threshold(const Constraints &constraints, ConstraintId id) {
    const ConstraintBase *base = get(constraints, id);
    return base == nullptr ? 0.0f : base->torque_threshold;
}

bool set_user_data(Constraints &constraints, ConstraintId id, uint64_t user_data) {
    ConstraintBase *base = get(constraints, id);
    if (base == nullptr) return false;
    base->user_data = user_data;
    return true;
}

uint64_t get_user_data(const Constraints &constraints, ConstraintId id) {
    const ConstraintBase *base = get(constraints, id);
    return base == nullptr ? 0 : base->user_data;
}

void remove_constraint_id_from_body(RigidBody &body, ConstraintId id) {
    for (uint32_t i = 0; i < body.constraint_ids.length; i++) {
        if (body.constraint_ids[i] == id) {
            body.constraint_ids.swap_remove(i);
            return;
        }
    }
}

uint32_t allocate_index(Constraints::Pool &pool) {
    if (pool.free_indices.length > 0) return pool.free_indices.data[--pool.free_indices.length];
    // grow only as far as the id has index bits for
    if (pool.count > constraint_id::MAX_CONSTRAINT_INDEX) {
        util::set_error(Error::QUOTA);
        return ~0u;
    }
    const uint32_t bytes = (pool.count + 1) * pool.stride;
    if (bytes > pool.storage.capacity) {
        const uint32_t doubled = pool.storage.capacity * 2;
        pool.storage.reserve(doubled > bytes ? doubled : bytes);
    }
    pool.storage.length = bytes;
    base_at(pool, pool.count)->sequence = 0;
    return pool.count++;
}

}  // namespace constraints

TUMBLE_NAMESPACE_END
