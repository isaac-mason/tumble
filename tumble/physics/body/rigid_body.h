#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/quatf.h"
#include "tumble/math/scalar.h"
#include "tumble/math/types.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/body/body_sim.h"
#include "tumble/physics/body/dof.h"
#include "tumble/physics/body/mass_properties.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/motion_type.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/body/solver_set.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/constraints/combine_material.h"
#include "tumble/physics/constraints/constraint_id.h"
#include "tumble/physics/filter.h"
#include "tumble/physics/island_links.h"
#include "tumble/physics/layers.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/util/assert.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct World;

struct RigidBodySettings {
    /** null makes a body with an empty shape */
    Shape *shape = nullptr;

    uint32_t object_layer;

    MotionType motion_type;

    /** the user's own value for the body, reported back with it in events */
    uint64_t user_data = 0;

    Vec3f position = vec3f::zero();

    Quatf quaternion = quatf::identity();

    MotionQuality motion_quality = MotionQuality::DISCRETE;

    /** a dof:: mask: dof::DOF_ALL, or the axes it may move and turn about */
    uint32_t allowed_degrees_of_freedom = dof::DOF_ALL;

    /** scales gravity */
    float gravity_factor = 1.0f;
    float linear_damping = 0.05f;
    float angular_damping = 0.05f;
    float max_linear_velocity = 500.0f;
    float max_angular_velocity = 0.25f * scalar::PI * 60.0f;


    float friction = 0.2f;
    float restitution = 0.0f;

    MaterialCombineMode friction_combine_mode = MaterialCombineMode::GEOMETRIC_MEAN;
    MaterialCombineMode restitution_combine_mode = MaterialCombineMode::MAX;

    /** the groups it is in */
    uint32_t collision_groups = 0xffffffffu;
    /** the groups it collides with */
    uint32_t collision_mask = 0xffffffffu;

    /** see RigidBody::use_manifold_reduction */
    bool use_manifold_reduction = true;

    bool allow_sleeping = true;

    bool sensor = false;

    /** a kinematic body that also collides with static and kinematic bodies */
    bool collide_kinematic_vs_non_dynamic = false;

    /** begin and end events for the manifolds this body is a side of, in world::contact_begin_events and world::contact_end_events */
    bool observes_contacts = false;

    /** the mass alone, negative for none: the inertia from the shape scaled to it. ignored with mass_properties_override */
    float mass = -1.0f;

    /**
     * mass and inertia, null for none: for shapes they cannot be derived from, such as triangle meshes, or custom values.
     * copied, not referenced; wins over mass
     */
    const MassProperties *mass_properties_override = nullptr;
};

// a body in a world: everything that changes it takes the world, which keeps the broadphase, the pairs and the
// constraints in step with it

struct RigidBody {
    enum class MassPropertiesOverride : uint32_t {
        /** both from the shape's density */
        CALCULATE_MASS_AND_INERTIA = 0,
        /** the mass given, the inertia from the shape scaled to it */
        CALCULATE_INERTIA = 1,
        /** both given */
        MASS_AND_INERTIA_PROVIDED = 2,
    };

    /** INVALID_BODY_ID once removed, so a record answers only to the id of the body it holds */
    BodyId id;

    /** the id's index: the slot in Bodies::pool */
    uint32_t index;

    /** the id's sequence */
    uint32_t sequence;

    uint64_t user_data;

    /** held; set by set_shape */
    Ref<Shape> shape;

    /**
     * the centre of mass its shape had when the body last took it, so set_shape with the same shape after the shape
     * changed in place keeps the constraints' anchors where they were on the body
     */
    Vec3f shape_center_of_mass;

    MotionType motion_type;

    /** set by set_friction */
    float friction;

    /** set by set_restitution */
    float restitution;

    /** set by set_friction_combine_mode */
    MaterialCombineMode friction_combine_mode;

    /** set by set_restitution_combine_mode */
    MaterialCombineMode restitution_combine_mode;

    /** the groups it is in */
    uint32_t collision_groups;

    /** the groups it collides with */
    uint32_t collision_mask;

    /**
     * contacts of different sub shapes (a mesh's triangles, a compound's children) with similar normals merge. off when
     * exactly which sub shapes touch matters, at a cost. The listener gets one representative subshape pair and
     * one friction/sensor decision per manifold. With reduction off, each discrete hit supplies one manifold;
     * a producer must give independently tracked manifolds distinct subshape pairs.
     */
    bool use_manifold_reduction;

    /** detects collisions without responding to them */
    bool sensor;

    /** a kinematic body that also collides with static and kinematic bodies */
    bool collide_kinematic_vs_non_dynamic;

    /** begin and end events for the manifolds this body is a side of */
    bool observes_contacts;

    /** read only: shapes::caches_pairs of its shape, worked out as the shape is set */
    bool caches_pairs;


    uint32_t object_layer;

    /** -1 if none */
    int32_t broadphase_layer;

    /** its place in the broadphase tree (a node and child), -1 if none */
    int32_t broadphase_node;

    /** in the broadphase move set, awaiting pair discovery */
    bool in_move_set;
    /** the sleep test or a continuous collision kept this body awake during finish */
    bool keep_awake;

    /** the head of its list of persistent pairs, a contacts::edge_key; -1 for none */
    int32_t head_pair_key;
    uint32_t pair_count;

    /** the island of a dynamic body, in the list of bodies of its island; none for any other */
    IslandLinks island;
    /** its place in the island being split, while that runs */
    uint32_t island_scratch;

    /** the solver set holding its sim: solver_set::STATIC or AWAKE, or a sleeping set */
    uint32_t set_index;

    /** its place in that set's sims, and in its states when the set is the awake one */
    uint32_t local_index;

    /** as given or from the shape; the body's sim holds what the step takes of it */
    MassProperties mass_properties;

    MassPropertiesOverride mass_properties_override;

    /** the constraints that reference it, removed with it */
    collections::Array<ConstraintId> constraint_ids;
};

namespace bodies {

/** the body's sim in its solver set; invalidated by anything that moves a body between sets or removes one */
inline BodySim &sim(Bodies &bodies, const RigidBody &body) { return bodies.sets.sets[body.set_index].sims[body.local_index]; }
inline const BodySim &sim(const Bodies &bodies, const RigidBody &body) { return bodies.sets.sets[body.set_index].sims[body.local_index]; }

/** the state of an awake body, as sim */
inline BodyState &state(Bodies &bodies, const RigidBody &body) {
    TUMBLE_ASSERT(body.set_index == solver_set::AWAKE);
    return bodies.sets.sets[solver_set::AWAKE].states[body.local_index];
}
inline const BodyState &state(const Bodies &bodies, const RigidBody &body) {
    TUMBLE_ASSERT(body.set_index == solver_set::AWAKE);
    return bodies.sets.sets[solver_set::AWAKE].states[body.local_index];
}

/** the awake solver set's sims: the bodies the step simulates */
inline collections::Array<BodySim> &awake_sims(Bodies &bodies) { return bodies.sets.sets[solver_set::AWAKE].sims; }
inline const collections::Array<BodySim> &awake_sims(const Bodies &bodies) { return bodies.sets.sets[solver_set::AWAKE].sims; }

/** how many bodies the awake set holds */
inline uint32_t awake_count(const Bodies &bodies) { return bodies.sets.sets[solver_set::AWAKE].sims.length; }

/** the body at a place in the awake set */
inline RigidBody &awake_body(const Bodies &bodies, uint32_t local_index) {
    return *bodies.pool[bodies.sets.sets[solver_set::AWAKE].sims[local_index].body_index];
}

/** in the awake set: a dynamic or kinematic body the step simulates */
inline bool is_active(const RigidBody &body) { return body.set_index == solver_set::AWAKE; }

/** its place in the awake set, sleep::INACTIVE_BODY_INDEX for a body not in it, which orders after every awake body */
inline uint32_t active_index(const RigidBody &body) { return is_active(body) ? body.local_index : sleep::INACTIVE_BODY_INDEX; }

/** a dynamic or kinematic body in a sleeping set, out of the simulation until something wakes it */
inline bool is_sleeping(const RigidBody &body) { return body.set_index >= solver_set::FIRST_SLEEPING && body.set_index != solver_set::NONE; }

/** the velocity of a body: its state's when awake, otherwise none */
inline Vec3f linear_velocity(const Bodies &bodies, const RigidBody &body) {
    return is_active(body) ? state(bodies, body).linear_velocity : vec3f::zero();
}
inline Vec3f angular_velocity(const Bodies &bodies, const RigidBody &body) {
    return is_active(body) ? state(bodies, body).angular_velocity : vec3f::zero();
}

/** world space; zero for a body that is not dynamic */
Mat4f get_inverse_inertia(const Bodies &bodies, const RigidBody &body);

/** stores the world space inverse inertia a dynamic body's solver reads, from its quaternion and local inertia; no other body has one */
void refresh_world_inverse_inertia(const RigidBody &body, BodySim &sim);

/** from the transform and the shape */
void update_center_of_mass_position(const RigidBody &body, BodySim &sim);

/** from the transform and the shape */
void update_aabb(const RigidBody &body, BodySim &sim);

void clear_forces(BodySim &sim);

/** of a point relative to the centre of mass; zero for a static body */
Vec3f get_velocity_at_point_com(const Bodies &bodies, const RigidBody &body, Vec3f point_relative_to_com);

/** world space */
Vec3f get_world_space_surface_normal(const RigidBody &body, const BodySim &sim, SubShapeId sub_shape_id, Vec3f world_position);

bool share_constraint(const RigidBody &body_a, const RigidBody &body_b);

/** the transform set, the broadphase and pairs told, and the body woken when asked */
void set_transform(World &world, RigidBody &body, Vec3f position, Quatf quaternion, bool wake);

}  // namespace bodies

/** one manifold the body touches, from its side */
struct BodyContactData {
    BodyId other_body_id;
    SubShapeId sub_shape_id;
    SubShapeId other_sub_shape_id;
    /** unit, world space, from the body to the other */
    Vec3f normal;
    /** the deepest point's, negative for a gap within the speculative distance */
    float penetration;
    uint32_t num_points;
    /** on the body, world space */
    Vec3f points[manifold::MAX_CONTACT_POINTS];
};

// every function here takes the id of a body: an id that does not resolve asserts, and a getter then gives zero

namespace rigid_body {

/**
 * a new body in the world: its mass, centre of mass and aabb from its shape, in the broadphase, on the active list
 * unless static, and found by the next find_pairs. INVALID_BODY_ID (Error::QUOTA) when the pool is full
 */
BodyId create(World &world, const RigidBodySettings &settings);

/**
 * out of the world: its constraints destroyed, its pairs and contacts dropped (their removal events come with the next
 * step), out of the broadphase, its id no longer resolving. false if it was already removed
 */
bool remove(World &world, BodyId body_id);

/** whether the id names a body in the world */
bool is_valid(const World &world, BodyId body_id);

/** on the active list: a dynamic or kinematic body the step simulates */
bool is_active(const World &world, BodyId body_id);

/** a dynamic or kinematic body off the active list, out of the simulation until something activates it */
bool is_sleeping(const World &world, BodyId body_id);

/** at the shape's origin, world space */
Vec3f get_position(const World &world, BodyId body_id);

Quatf get_quaternion(const World &world, BodyId body_id);

/** world space */
Vec3f get_center_of_mass_position(const World &world, BodyId body_id);

Vec3f get_linear_velocity(const World &world, BodyId body_id);

Vec3f get_angular_velocity(const World &world, BodyId body_id);

/** world space */
AABox get_aabb(const World &world, BodyId body_id);

MotionType get_motion_type(const World &world, BodyId body_id);

uint64_t get_user_data(const World &world, BodyId body_id);

void set_user_data(World &world, BodyId body_id, uint64_t user_data);

/** the body's own, held by it */
Shape *get_shape(const World &world, BodyId body_id);

uint32_t get_object_layer(const World &world, BodyId body_id);

float get_friction(const World &world, BodyId body_id);

float get_restitution(const World &world, BodyId body_id);

MaterialCombineMode get_friction_combine_mode(const World &world, BodyId body_id);

MaterialCombineMode get_restitution_combine_mode(const World &world, BodyId body_id);

uint32_t get_collision_groups(const World &world, BodyId body_id);

uint32_t get_collision_mask(const World &world, BodyId body_id);

float get_gravity_factor(const World &world, BodyId body_id);

void set_gravity_factor(World &world, BodyId body_id, float gravity_factor);

/** replaces the mass and inertia the body was created with; they stay as given when its shape changes */
void set_mass_properties(World &world, BodyId body_id, const MassProperties &mass_properties);

/** a dof mask of the translation and rotation axes the solver may move the body along */
void set_allowed_degrees_of_freedom(World &world, BodyId body_id, uint32_t allowed_degrees_of_freedom);

void set_collide_kinematic_vs_non_dynamic(World &world, BodyId body_id, bool collide);

uint32_t get_allowed_degrees_of_freedom(const World &world, BodyId body_id);

bool is_sensor(const World &world, BodyId body_id);

bool uses_manifold_reduction(const World &world, BodyId body_id);

bool collides_kinematic_vs_non_dynamic(const World &world, BodyId body_id);

bool observes_contacts(const World &world, BodyId body_id);

/**
 * the manifolds the body touches now, up to `capacity` of them in `out`, and how many are written: one for each pair of
 * sub shapes in contact, as of the last step, the points as the bodies have since moved when the step recycled them. a
 * sleeping body keeps its manifolds
 */
uint32_t get_contact_data(BodyContactData *out, uint32_t capacity, const World &world, BodyId body_id);

/** zero for a body that is not dynamic */
float get_inverse_mass(const World &world, BodyId body_id);

float get_mass(const World &world, BodyId body_id);

MassProperties get_mass_properties(const World &world, BodyId body_id);

/** world space; zero for a body that is not dynamic */
Mat4f get_inverse_inertia(const World &world, BodyId body_id);

/** the body's own frame: the diagonal of the inverse inertia tensor */
Vec3f get_inverse_inertia_diagonal(const World &world, BodyId body_id);

/** how many constraints reference the body */
uint32_t get_constraint_count(const World &world, BodyId body_id);

/**
 * the body takes the shape: its mass, centre of mass and bounds from it, its cached contacts dropped and its constraints'
 * anchors kept where they were on it. a new shape is swapped in; the body's own shape again refreshes the body after the
 * shape changed in place (its type's update)
 */
void set_shape(World &world, BodyId body_id, Shape *shape, bool wake);

void set_position(World &world, BodyId body_id, Vec3f position, bool wake);

void set_quaternion(World &world, BodyId body_id, Quatf quaternion, bool wake);

void set_transform(World &world, BodyId body_id, Vec3f position, Quatf quaternion, bool wake);

/** the body moves to the layer's broadphase layer, and finds its pairs again */
void set_object_layer(World &world, BodyId body_id, uint32_t object_layer);

/** the active list follows; `wake` wakes one not becoming static, and one becoming static stops */
void set_motion_type(World &world, BodyId body_id, MotionType motion_type, bool wake);

/** the body's contacts take it from the next step */
void set_friction(World &world, BodyId body_id, float friction);

/** the body's contacts take it from the next step */
void set_restitution(World &world, BodyId body_id, float restitution);

/** the body's contacts take it from the next step */
void set_friction_combine_mode(World &world, BodyId body_id, MaterialCombineMode mode);

/** the body's contacts take it from the next step */
void set_restitution_combine_mode(World &world, BodyId body_id, MaterialCombineMode mode);

/** at the centre of mass, integrated over the next step; dynamic bodies only */
void add_force(World &world, BodyId body_id, Vec3f force, bool wake);

/** integrated over the next step; dynamic bodies only */
void add_torque(World &world, BodyId body_id, Vec3f torque, bool wake);

/** the force, and the torque r x f about the centre of mass; dynamic bodies only */
void add_force_at_position(World &world, BodyId body_id, Vec3f force, Vec3f world_position, bool wake);

/** at the centre of mass, dv = impulse / mass; dynamic bodies only, always wakes */
void add_impulse(World &world, BodyId body_id, Vec3f impulse);

/** dynamic bodies only, always wakes */
void add_impulse_at_position(World &world, BodyId body_id, Vec3f impulse, Vec3f world_position);

/** dw = I^-1 impulse; dynamic bodies only, always wakes */
void add_angular_impulse(World &world, BodyId body_id, Vec3f impulse);

/** always wakes */
void set_linear_velocity(World &world, BodyId body_id, Vec3f velocity);

/** always wakes */
void add_linear_velocity(World &world, BodyId body_id, Vec3f velocity_delta);

/** always wakes */
void set_angular_velocity(World &world, BodyId body_id, Vec3f velocity);

/** always wakes */
void add_angular_velocity(World &world, BodyId body_id, Vec3f velocity_delta);

/** the velocities that bring a kinematic body to the target in `delta_time`, and the body woken so the next step moves it */
void move_kinematic(World &world, BodyId body_id, Vec3f target_position, Quatf target_quaternion, float delta_time);

/** world space */
Vec3f get_world_space_surface_normal(const World &world, BodyId body_id, SubShapeId sub_shape_id, Vec3f world_position);

/** the material id of the part of the body's shape a sub shape id names, as a hit or a contact gives it; -1 for none */
int32_t get_material(const World &world, BodyId body_id, SubShapeId sub_shape_id);

GetLeafShapeResult create_get_leaf_shape_result();

/** the leaf the sub shape id's path leads to */
void get_leaf_shape(GetLeafShapeResult &out, const Shape *root_shape, SubShapeId sub_shape_id);

GetSubShapeTransformedShapeResult create_get_sub_shape_transformed_shape_result();

/** the shape the sub shape id's path leads to, transformed from the given pose */
void get_sub_shape_transformed_shape(GetSubShapeTransformedShapeResult &out, const Shape *root_shape,
                                     SubShapeId sub_shape_id, Vec3f position, Quatf rotation,
                                     Vec3f scale);

/** of a point relative to the centre of mass; zero for a static body */
Vec3f get_velocity_at_point_com(const World &world, BodyId body_id, Vec3f point_relative_to_com);

/** of a world space point; zero for a static body */
Vec3f get_velocity_at_point(const World &world, BodyId body_id, Vec3f world_point);

bool bodies_share_constraint(const World &world, BodyId body_id_a, BodyId body_id_b);

/**
 * a dynamic body and the bodies of its island out of the simulation until something wakes them. nothing happens to a
 * body whose island has a joint to a kinematic body
 */
void sleep(World &world, BodyId body_id);

/** the body and the bodies of its island back in the simulation */
void wake(World &world, BodyId body_id);

}  // namespace rigid_body

namespace filter {

/** the layers that collide with the body's object layer, and its groups and mask */
void set_from_body(Filter &filter, const World &world, BodyId body_id);

}  // namespace filter

TUMBLE_NAMESPACE_END
