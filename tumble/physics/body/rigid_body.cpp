#include "tumble/physics/body/rigid_body.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/broadphase/broadphase.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/pairs.h"
#include "tumble/physics/shapes/capsule.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/empty.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/physics/world.h"
#include "tumble/util/assert.h"
#include "tumble/util/object.h"

TUMBLE_NAMESPACE_BEGIN

/** the one empty shape every shapeless or removed body of the pool holds, made on first use and freed with the pool */
static Shape *shared_empty_shape(Bodies &bodies) {
    if (bodies.pooled_body_shape == nullptr) bodies.pooled_body_shape = empty::create();
    return bodies.pooled_body_shape;
}

static void make_rigid_body(RigidBody *body) {
    body->id = body_id::INVALID_BODY_ID;
    body->user_data = 0;
    body->position = vec3f::zero();
    body->quaternion = quatf::identity();
    body->center_of_mass_position = vec3f::zero();
    body->mass_properties = mass_properties::create();
    body->mass_properties_override = RigidBody::MassPropertiesOverride::CALCULATE_MASS_AND_INERTIA;
    body->motion_properties = motion_properties::create();
    body->friction = 0.0f;
    body->restitution = 0.0f;
    body->friction_combine_mode = MaterialCombineMode::AVERAGE;
    body->restitution_combine_mode = MaterialCombineMode::AVERAGE;
    body->collision_groups = 0;
    body->collision_mask = 0;
    body->use_manifold_reduction = true;
    body->motion_type = MotionType::STATIC;
    body->sensor = false;
    body->enhanced_internal_edge_removal = false;
    body->collide_kinematic_vs_non_dynamic = false;
    body->observes_contacts = false;
    body->shape = nullptr;
    body->aabb = aabox::empty();
    body->object_layer = 0;
    body->broadphase_layer = -1;
    body->broadphase_node = -1;
    body->in_move_set = false;
    body->head_pair_key = -1;
    body->pair_count = 0;
    body->pair_discovery_stamp = 0;
    body->island_index = -1;
    body->active_index = sleep::INACTIVE_BODY_INDEX;
    body->ccd_body_index = -1;
}

/** initializes a body with the given settings */
static void set_rigid_body(RigidBody *body, Bodies &bodies, const RigidBodySettings &o) {
    body->user_data = o.user_data;

    body->position = o.position;
    body->quaternion = o.quaternion;
    body->center_of_mass_position = vec3f::zero();

    // handle mass properties with three-tier precedence:
    // 1. mass_properties_override (full control)
    // 2. mass (calculate and scale inertia)
    // 3. auto-calculate from shape (default)
    if (o.mass_properties_override != nullptr) {
        // full override - use provided mass and inertia as-is
        mass_properties::copy(body->mass_properties, *o.mass_properties_override);
        body->mass_properties_override = RigidBody::MassPropertiesOverride::MASS_AND_INERTIA_PROVIDED;
    } else if (o.mass >= 0.0f) {
        // mass-only override - will calculate inertia from shape and scale it
        // this is deferred to update_body_shape(), which has the shape
        body->mass_properties.mass = o.mass;
        body->mass_properties_override = RigidBody::MassPropertiesOverride::CALCULATE_INERTIA;
    } else {
        // auto-calculate from shape
        mass_properties::reset(body->mass_properties);
        body->mass_properties_override = RigidBody::MassPropertiesOverride::CALCULATE_MASS_AND_INERTIA;
    }

    MotionProperties &mp = body->motion_properties;

    // reset velocities and accumulators (important for pooled bodies)
    mp.linear_velocity = vec3f::zero();
    mp.angular_velocity = vec3f::zero();
    mp.force = {0.0f, 0.0f, 0.0f};
    mp.torque = {0.0f, 0.0f, 0.0f};

    // reset mass state and memos a previous body in this slot may have left behind.
    // update_shape only sets mass for non-static bodies, so statics rely on this
    mp.inv_mass = 0.0f;
    mp.inv_inertia_diagonal = vec3f::zero();
    mp.inertia_rotation = quatf::identity();
    mp.sleep_test_timer = 0.0f;
    mp.world_inverse_inertia_stamp = motion_properties::STEP_STAMP_NONE;

    mp.gravity_factor = o.gravity_factor;
    mp.linear_damping = o.linear_damping;
    mp.angular_damping = o.angular_damping;
    mp.max_linear_velocity = o.max_linear_velocity;
    mp.max_angular_velocity = o.max_angular_velocity;
    mp.allowed_degrees_of_freedom = o.allowed_degrees_of_freedom;
    mp.allow_sleeping = o.allow_sleeping;
    mp.motion_quality = o.motion_quality;

    body->friction = o.friction;
    body->restitution = o.restitution;

    body->friction_combine_mode = o.friction_combine_mode;
    body->restitution_combine_mode = o.restitution_combine_mode;

    body->collision_groups = o.collision_groups;
    body->collision_mask = o.collision_mask;

    body->use_manifold_reduction = o.use_manifold_reduction;

    body->motion_type = o.motion_type;

    body->sensor = o.sensor;
    body->enhanced_internal_edge_removal = o.enhanced_internal_edge_removal;
    body->collide_kinematic_vs_non_dynamic = o.collide_kinematic_vs_non_dynamic;
    body->observes_contacts = o.observes_contacts;

    // a body with no shape holds the pool's shared empty shape, as a removed body does (nothing per body to free)
    body->shape = o.shape != nullptr ? o.shape : shared_empty_shape(bodies);

    body->aabb = aabox::empty();

    body->object_layer = o.object_layer;
    body->broadphase_layer = -1;
    body->broadphase_node = -1;
    body->in_move_set = false;

    body->active_index = sleep::INACTIVE_BODY_INDEX;

    body->head_pair_key = -1;
    body->pair_count = 0;
    body->pair_discovery_stamp = 0;
    body->island_index = -1;
    body->ccd_body_index = -1;

    body->constraint_ids.length = 0;
}

static void update_body_shape(RigidBody *body);

/** the bounds published: the broadphase moves the body's leaf when it left its fat bounds, and the pairs look again */
static void notify_bounds_changed(World &world, RigidBody *body) {
    if (broadphase::update_body(world.broadphase, body)) pairs::mark_moved(world.pairs, *body);
}

static RigidBody *create_in_pool(Bodies &bodies, const RigidBodySettings &settings) {

    // claim a slot: the last freed one, or a new one at the end
    const BodyId id = bodies::add_slot(bodies);
    if (id == body_id::INVALID_BODY_ID) return nullptr;
    const uint32_t index = body_id::index(id);

    // reuse the body a freed slot kept, or make one
    RigidBody *body = bodies.pool[index];
    if (body == nullptr) {
        body = util::create<RigidBody>();
        make_rigid_body(body);
        bodies.pool[index] = body;
    }

    // set body id, index, sequence
    body->id = id;
    body->index = index;
    body->sequence = body_id::sequence(id);

    // initialize rigid body with settings
    set_rigid_body(body, bodies, settings);

    // update shape-related properties
    update_body_shape(body);

    // a dynamic or kinematic body starts active, its sleep test spheres set from where it is
    sleep::wake(bodies, body);

    return body;
}

namespace bodies {

Mat4f get_inverse_inertia(RigidBody &body) {
    if (body.motion_type != MotionType::DYNAMIC) return mat4f::zero();
    return motion_properties::get_world_inverse_inertia(body.motion_properties, body.quaternion, motion_properties::STEP_STAMP_NONE);
}

void update_center_of_mass_position(RigidBody &body) {
    // the shape-local center of mass, rotated to world space and translated to the body's position
    const Vec3f rotated = vec3f::transform_quat(body.shape->center_of_mass, body.quaternion);
    body.center_of_mass_position = vec3f::add(rotated, body.position);
}

void update_aabb(RigidBody &body) {
    const AABox shape_aabb = body.shape->aabb;

    // empty input -> empty output (preserve the sentinel rather than producing a bogus transformed
    // box from negative extents)
    if (aabox::is_empty(shape_aabb)) {
        body.aabb = aabox::empty();
        return;
    }

    if (body.shape->type == ShapeType::SPHERE) {
        const Vec3f radius = vec3f::splat(static_cast<const SphereShape *>(body.shape.get())->radius);
        body.aabb = aabox::make(vec3f::subtract(body.position, radius), vec3f::add(body.position, radius));
        return;
    }
    if (body.shape->type == ShapeType::CAPSULE) {
        const CapsuleShape *capsule = static_cast<const CapsuleShape *>(body.shape.get());
        const Vec3f half_segment = vec3f::transform_quat(vec3f::make(0.0f, capsule->half_height_of_cylinder, 0.0f), body.quaternion);
        const Vec3f top = vec3f::add(body.position, half_segment);
        const Vec3f bottom = vec3f::subtract(body.position, half_segment);
        const Vec3f radius = vec3f::splat(capsule->radius);
        body.aabb = aabox::make(vec3f::subtract(vec3f::min(top, bottom), radius), vec3f::add(vec3f::max(top, bottom), radius));
        return;
    }

    // centre and half-extents through the body's rotation and translation: the transformed extent of an axis is the sum
    // of the absolute contributions of each source axis
    const Mat4f transform = mat4f::from_rotation_translation(body.quaternion, body.position);
    const Mat4f absolute_rotation = {{v4f::abs(transform.c[0]), v4f::abs(transform.c[1]), v4f::abs(transform.c[2]), transform.c[3]}};
    const Vec3f center = mat4f::multiply_vec3(transform, aabox::center(shape_aabb));
    const Vec3f extents = mat4f::multiply3x3_vec(absolute_rotation, aabox::extents(shape_aabb));
    body.aabb = aabox::make(vec3f::subtract(center, extents), vec3f::add(center, extents));
}

void clear_forces(RigidBody &body) {
    body.motion_properties.force = {0.0f, 0.0f, 0.0f};
    body.motion_properties.torque = {0.0f, 0.0f, 0.0f};
}

Vec3f get_world_space_surface_normal(const RigidBody &body, SubShapeId sub_shape_id, Vec3f world_position) {
    // transform world position to local space (relative to shape origin)
    const Quatf rotation = body.quaternion;
    const Vec3f local_position = vec3f::transform_quat(vec3f::subtract(world_position, body.position), quatf::conjugate(rotation));

    // get normal in local space
    const Vec3f normal = shapes::get_shape_surface_normal(body.shape, local_position, sub_shape_id);

    // transform normal to world space (rotation only, no translation)
    return vec3f::transform_quat(normal, rotation);
}

Vec3f get_velocity_at_point_com(const RigidBody &body, Vec3f point_relative_to_com) {
    if (body.motion_type != MotionType::STATIC) {
        const MotionProperties &mp = body.motion_properties;

        // v_point = v_linear + w x r
        return vec3f::add(mp.linear_velocity, vec3f::cross(mp.angular_velocity, point_relative_to_com));
    }

    return vec3f::zero();
}

bool share_constraint(const RigidBody &body_a, const RigidBody &body_b) {
    // fast path: if either has no constraints, they can't be connected
    if (body_a.constraint_ids.length == 0 || body_b.constraint_ids.length == 0) {
        return false;
    }

    // iterate the shorter list and check if any id exists in the longer list
    const bool a_shorter = body_a.constraint_ids.length <= body_b.constraint_ids.length;
    const collections::Array<ConstraintId> &shorter = a_shorter ? body_a.constraint_ids : body_b.constraint_ids;
    const collections::Array<ConstraintId> &longer = a_shorter ? body_b.constraint_ids : body_a.constraint_ids;

    for (uint32_t i = 0; i < shorter.length; i++) {
        for (uint32_t j = 0; j < longer.length; j++) {
            if (shorter[i] == longer[j]) return true;
        }
    }
    return false;
}

void set_transform(World &world, RigidBody &body, Vec3f position, Quatf quaternion, bool wake) {
    body.position = position;
    body.quaternion = quaternion;
    body.motion_properties.world_inverse_inertia_stamp = motion_properties::STEP_STAMP_NONE;
    update_center_of_mass_position(body);
    update_aabb(body);
    notify_bounds_changed(world, &body);
    if (wake) sleep::wake(world.bodies, &body);
}

}  // namespace bodies

static thread_local PolytopeScratch g_reach_scratch;

static void update_body_shape(RigidBody *body) {
    body->caches_pairs = shapes::caches_pairs(body->shape);
    ConvexGeometry geometry;
    body->convex_reach = convex::get_convex_geometry(geometry, body->shape, vec3f::splat(1.0f), g_reach_scratch) ? geometry.reach : -1.0f;
    const AABox local_bounds = body->shape->aabb;
    const Vec3f centre_of_mass = body->shape->center_of_mass;
    body->max_extent = aabox::is_empty(local_bounds) ? vec3f::zero()
                                                     : vec3f::max(vec3f::abs(vec3f::subtract(local_bounds.min, centre_of_mass)),
                                                                  vec3f::abs(vec3f::subtract(local_bounds.max, centre_of_mass)));

    // handle mass properties based on mode
    if (body->mass_properties_override == RigidBody::MassPropertiesOverride::CALCULATE_MASS_AND_INERTIA) {
        // auto-calculate from shape
        shapes::compute_mass_properties(body->mass_properties, body->shape);
    } else if (body->mass_properties_override == RigidBody::MassPropertiesOverride::CALCULATE_INERTIA) {
        // mass-only override: calculate inertia from shape and scale to match mass
        const float override_mass = body->mass_properties.mass;

        // calculate mass properties from shape
        MassProperties shape_mass_properties = mass_properties::create();
        shapes::compute_mass_properties(shape_mass_properties, body->shape);

        // copy to body and scale to the override mass
        mass_properties::copy(body->mass_properties, shape_mass_properties);
        mass_properties::scale_to_mass(body->mass_properties, override_mass);
    }
    // else: MASS_AND_INERTIA_PROVIDED - use as-is, already set in set_rigid_body

    // only initialize motion properties for dynamic/kinematic bodies
    if (body->motion_type != MotionType::STATIC) {
        motion_properties::set_mass_properties(body->motion_properties, body->motion_properties.allowed_degrees_of_freedom,
                                               body->mass_properties);
    }

    // recompute world-space center of mass after shape changes
    bodies::update_center_of_mass_position(*body);

    // recompute world-space aabb after shape changes
    bodies::update_aabb(*body);

    body->shape_center_of_mass = body->shape->center_of_mass;
}

namespace rigid_body {

static RigidBody *resolve(const World &world, BodyId body_id) {
    RigidBody *body = bodies::get(world.bodies, body_id);
    TUMBLE_ASSERT(body != nullptr);
    return body;
}

bool is_valid(const World &world, BodyId body_id) { return bodies::is_valid(world.bodies, body_id); }

BodyId create(World &world, const RigidBodySettings &settings) {
    TUMBLE_ASSERT(settings.object_layer < world.settings.layers.object_layers);
    RigidBody *body = create_in_pool(world.bodies, settings);
    if (body == nullptr) return body_id::INVALID_BODY_ID;
    // a new body is a move: it finds its overlaps, and a static one added beside dynamic ones is paired with them
    pairs::mark_moved(world.pairs, *body);
    broadphase::add_body(world.broadphase, world.bodies, body, world.settings.layers);
    return body->id;
}

bool remove(World &world, BodyId body_id) {
    Bodies &bodies = world.bodies;
    RigidBody *body = bodies::get(bodies, body_id);
    if (body == nullptr) return false;

    sleep::sleep(bodies, body);
    constraints::destroy_body_constraints(world.constraints, bodies, *body);
    pairs::purge_body_pairs(world.pairs, world.contacts, bodies, *body, world.events);
    broadphase::remove_body(world.broadphase, body);

    // release references to user owned objects
    body->user_data = 0;
    body->shape = shared_empty_shape(bodies);

    bodies::remove_slot(bodies, body->id);
    body->id = body_id::INVALID_BODY_ID;
    return true;
}

bool is_active(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? bodies::is_active(*body) : false;
}

bool is_sleeping(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? bodies::is_sleeping(*body) : false;
}

Vec3f get_position(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->position : vec3f::zero();
}

Quatf get_quaternion(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->quaternion : quatf::identity();
}

Vec3f get_center_of_mass_position(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->center_of_mass_position : vec3f::zero();
}

Vec3f get_linear_velocity(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->motion_properties.linear_velocity : vec3f::zero();
}

Vec3f get_angular_velocity(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->motion_properties.angular_velocity : vec3f::zero();
}

AABox get_aabb(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->aabb : aabox::empty();
}

MotionType get_motion_type(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->motion_type : MotionType::STATIC;
}

uint64_t get_user_data(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->user_data : 0;
}

Shape * get_shape(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->shape.get() : nullptr;
}

uint32_t get_object_layer(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->object_layer : 0;
}

float get_friction(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->friction : 0.0f;
}

float get_restitution(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->restitution : 0.0f;
}

MaterialCombineMode get_friction_combine_mode(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->friction_combine_mode : MaterialCombineMode::AVERAGE;
}

MaterialCombineMode get_restitution_combine_mode(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->restitution_combine_mode : MaterialCombineMode::AVERAGE;
}

uint32_t get_collision_groups(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->collision_groups : 0;
}

uint32_t get_collision_mask(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->collision_mask : 0;
}

float get_gravity_factor(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->motion_properties.gravity_factor : 0.0f;
}

uint32_t get_allowed_degrees_of_freedom(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->motion_properties.allowed_degrees_of_freedom : 0;
}

bool is_sensor(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->sensor : false;
}

bool uses_manifold_reduction(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->use_manifold_reduction : false;
}

bool has_enhanced_internal_edge_removal(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->enhanced_internal_edge_removal : false;
}

bool collides_kinematic_vs_non_dynamic(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->collide_kinematic_vs_non_dynamic : false;
}

bool observes_contacts(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->observes_contacts : false;
}

float get_inverse_mass(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? (body->motion_type == MotionType::DYNAMIC ? body->motion_properties.inv_mass : 0.0f) : 0.0f;
}

float get_mass(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->mass_properties.mass : 0.0f;
}

MassProperties get_mass_properties(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->mass_properties : mass_properties::create();
}

Vec3f get_inverse_inertia_diagonal(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->motion_properties.inv_inertia_diagonal : vec3f::zero();
}

uint32_t get_constraint_count(const World &world, BodyId body_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? body->constraint_ids.length : 0;
}

Mat4f get_inverse_inertia(const World &world, BodyId body_id) {
    RigidBody *body = resolve(world, body_id);
    return body != nullptr ? bodies::get_inverse_inertia(*body) : mat4f::zero();
}

void set_user_data(World &world, BodyId body_id, uint64_t user_data) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    body->user_data = user_data;
}

void set_gravity_factor(World &world, BodyId body_id, float gravity_factor) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    body->motion_properties.gravity_factor = gravity_factor;
}

void set_mass_properties(World &world, BodyId body_id, const MassProperties &mass_properties) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    mass_properties::copy(body->mass_properties, mass_properties);
    body->mass_properties_override = RigidBody::MassPropertiesOverride::MASS_AND_INERTIA_PROVIDED;
    if (body->motion_type == MotionType::STATIC) return;
    motion_properties::set_mass_properties(body->motion_properties, body->motion_properties.allowed_degrees_of_freedom, body->mass_properties);
    body->motion_properties.world_inverse_inertia_stamp = motion_properties::STEP_STAMP_NONE;
}

void set_allowed_degrees_of_freedom(World &world, BodyId body_id, uint32_t allowed_degrees_of_freedom) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    if (body->motion_type == MotionType::STATIC) {
        body->motion_properties.allowed_degrees_of_freedom = allowed_degrees_of_freedom;
        return;
    }
    motion_properties::set_mass_properties(body->motion_properties, allowed_degrees_of_freedom, body->mass_properties);
    body->motion_properties.world_inverse_inertia_stamp = motion_properties::STEP_STAMP_NONE;
}

void set_collide_kinematic_vs_non_dynamic(World &world, BodyId body_id, bool collide) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    body->collide_kinematic_vs_non_dynamic = collide;
}

int32_t get_material(const World &world, BodyId body_id, SubShapeId sub_shape_id) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? shapes::get_shape_material(body->shape, sub_shape_id) : -1;
}

Vec3f get_world_space_surface_normal(const World &world, BodyId body_id, SubShapeId sub_shape_id, Vec3f world_position) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? bodies::get_world_space_surface_normal(*body, sub_shape_id, world_position) : vec3f::zero();
}

Vec3f get_velocity_at_point_com(const World &world, BodyId body_id, Vec3f point_relative_to_com) {
    const RigidBody *body = resolve(world, body_id);
    return body != nullptr ? bodies::get_velocity_at_point_com(*body, point_relative_to_com) : vec3f::zero();
}

Vec3f get_velocity_at_point(const World &world, BodyId body_id, Vec3f world_point) {
    const RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return vec3f::zero();
    return bodies::get_velocity_at_point_com(*body, vec3f::subtract(world_point, body->center_of_mass_position));
}

void sleep(World &world, BodyId body_id) {
    RigidBody *body = resolve(world, body_id);
    if (body != nullptr) sleep::sleep(world.bodies, body);
}

void wake(World &world, BodyId body_id) {
    RigidBody *body = resolve(world, body_id);
    if (body != nullptr) sleep::wake(world.bodies, body);
}

bool bodies_share_constraint(const World &world, BodyId body_id_a, BodyId body_id_b) {
    const RigidBody *body_a = resolve(world, body_id_a);
    const RigidBody *body_b = resolve(world, body_id_b);
    return body_a != nullptr && body_b != nullptr && bodies::share_constraint(*body_a, *body_b);
}

void set_shape(World &world, BodyId body_id, Shape *shape, bool wake) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    // from the body, not the shape, which after a change in place already has its new centre of mass
    const Vec3f previous_center_of_mass = body->shape_center_of_mass;
    body->shape = shape;
    update_body_shape(body);
    // the pair cache would rebuild last step's contacts, made with the old shape
    pairs::invalidate_body_cache(world.pairs, *body);
    // The same leaf and feature numbers can name different geometry after an edit.
    for (int32_t edge = body->head_pair_key; edge != pairs::INVALID_PAIR_KEY;) {
        const int32_t record = pairs::get_pair_edge_record(edge);
        for (int32_t index = world.pairs.first_contact[record]; index != contacts::INVALID_CONTACT_KEY;) {
            Contacts::Contact &contact = world.contacts.contacts[index];
            contact.has_solved = false;
            index = contact.next_in_pair;
        }
        edge = world.pairs.records[record].edges[pairs::get_pair_edge_side(edge)].next;
    }
    constraints::notify_shape_changed(world.constraints, *body, vec3f::subtract(body->shape->center_of_mass, previous_center_of_mass));
    notify_bounds_changed(world, body);
    if (wake) sleep::wake(world.bodies, body);
}

void set_position(World &world, BodyId body_id, Vec3f position, bool wake) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    body->position = position;
    bodies::update_center_of_mass_position(*body);
    bodies::update_aabb(*body);
    notify_bounds_changed(world, body);
    if (wake) sleep::wake(world.bodies, body);
}

void set_quaternion(World &world, BodyId body_id, Quatf quaternion, bool wake) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    body->quaternion = quaternion;
    body->motion_properties.world_inverse_inertia_stamp = motion_properties::STEP_STAMP_NONE;
    bodies::update_center_of_mass_position(*body);
    bodies::update_aabb(*body);
    notify_bounds_changed(world, body);
    if (wake) sleep::wake(world.bodies, body);
}

void set_transform(World &world, BodyId body_id, Vec3f position, Quatf quaternion, bool wake) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    bodies::set_transform(world, *body, position, quaternion, wake);
}

void set_object_layer(World &world, BodyId body_id, uint32_t object_layer) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    TUMBLE_ASSERT(object_layer < world.settings.layers.object_layers);
    body->object_layer = object_layer;
    // a layer change is a move: the body finds its overlaps in the new layer's tree
    pairs::mark_moved(world.pairs, *body);
    broadphase::reinsert_body(world.broadphase, world.bodies, body, world.settings.layers);
}

void set_friction(World &world, BodyId body_id, float friction) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    body->friction = friction;
    pairs::invalidate_recycling(world.pairs, *body);
}

void set_restitution(World &world, BodyId body_id, float restitution) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    body->restitution = restitution;
    pairs::invalidate_recycling(world.pairs, *body);
}

void set_friction_combine_mode(World &world, BodyId body_id, MaterialCombineMode mode) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    body->friction_combine_mode = mode;
    pairs::invalidate_recycling(world.pairs, *body);
}

void set_restitution_combine_mode(World &world, BodyId body_id, MaterialCombineMode mode) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    body->restitution_combine_mode = mode;
    pairs::invalidate_recycling(world.pairs, *body);
}

void set_motion_type(World &world, BodyId body_id, MotionType motion_type, bool wake) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    Bodies &bodies = world.bodies;
    const MotionType old_motion_type = body->motion_type;
    if (old_motion_type == motion_type) return;

    body->motion_type = motion_type;

    // a static body is never active; one that stops being static starts active
    if (motion_type == MotionType::STATIC) {
        sleep::sleep(bodies, body);
    } else if (old_motion_type == MotionType::STATIC || wake) {
        sleep::wake(bodies, body);
    }

    // reinitialize motion properties if becoming dynamic/kinematic
    if (motion_type != MotionType::STATIC && old_motion_type == MotionType::STATIC) {
        motion_properties::set_mass_properties(body->motion_properties, body->motion_properties.allowed_degrees_of_freedom,
                                               body->mass_properties);
    }

    // a memoised world inverse inertia from the previous motion type is stale
    body->motion_properties.world_inverse_inertia_stamp = motion_properties::STEP_STAMP_NONE;
}

void add_force(World &world, BodyId body_id, Vec3f force, bool wake) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    if (body->motion_type != MotionType::DYNAMIC) return;
    motion_properties::add_force(body->motion_properties, force);
    if (wake) sleep::wake(world.bodies, body);
}

void add_torque(World &world, BodyId body_id, Vec3f torque, bool wake) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    if (body->motion_type != MotionType::DYNAMIC) return;
    motion_properties::add_torque(body->motion_properties, torque);
    if (wake) sleep::wake(world.bodies, body);
}

void add_force_at_position(World &world, BodyId body_id, Vec3f force, Vec3f world_position, bool wake) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    if (body->motion_type != MotionType::DYNAMIC) return;
    motion_properties::add_force_at_position(body->motion_properties, force, world_position,
                                             body->center_of_mass_position);
    if (wake) sleep::wake(world.bodies, body);
}

void add_impulse(World &world, BodyId body_id, Vec3f impulse) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    if (body->motion_type != MotionType::DYNAMIC) return;
    if (body->motion_properties.inv_mass <= 0.0f) return;
    motion_properties::add_impulse(body->motion_properties, impulse);
    sleep::wake(world.bodies, body);
}

void add_impulse_at_position(World &world, BodyId body_id, Vec3f impulse, Vec3f world_position) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    if (body->motion_type != MotionType::DYNAMIC) return;
    motion_properties::add_impulse_at_position(body->motion_properties, impulse, world_position,
                                               body->center_of_mass_position, body->quaternion);
    sleep::wake(world.bodies, body);
}

void add_angular_impulse(World &world, BodyId body_id, Vec3f impulse) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    if (body->motion_type != MotionType::DYNAMIC) return;
    motion_properties::add_angular_impulse(body->motion_properties, impulse, body->quaternion);
    sleep::wake(world.bodies, body);
}

void set_linear_velocity(World &world, BodyId body_id, Vec3f velocity) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    if (body->motion_type == MotionType::STATIC) return;
    motion_properties::set_linear_velocity(body->motion_properties, velocity);
    sleep::wake(world.bodies, body);
}

void add_linear_velocity(World &world, BodyId body_id, Vec3f velocity_delta) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    if (body->motion_type == MotionType::STATIC) return;
    motion_properties::add_linear_velocity(body->motion_properties, velocity_delta);
    sleep::wake(world.bodies, body);
}

void set_angular_velocity(World &world, BodyId body_id, Vec3f velocity) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    if (body->motion_type == MotionType::STATIC) return;
    motion_properties::set_angular_velocity(body->motion_properties, velocity);
    sleep::wake(world.bodies, body);
}

void add_angular_velocity(World &world, BodyId body_id, Vec3f velocity_delta) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    if (body->motion_type == MotionType::STATIC) return;
    motion_properties::add_angular_velocity(body->motion_properties, velocity_delta);
    sleep::wake(world.bodies, body);
}

void move_kinematic(World &world, BodyId body_id, Vec3f target_position, Quatf target_quaternion, float delta_time) {
    RigidBody *body = resolve(world, body_id);
    if (body == nullptr) return;
    // calculate center of mass at target situation
    const Quatf target_rotation = target_quaternion;
    const Vec3f new_com = vec3f::add(target_position, vec3f::transform_quat(body->shape->center_of_mass, target_rotation));

    // calculate delta position (from current com to new com)
    const Vec3f delta_position = vec3f::subtract(new_com, body->center_of_mass_position);

    // calculate delta rotation: delta_rotation = target_rotation * current_rotation^-1
    const Quatf delta_rotation = quatf::multiply(target_rotation, quatf::conjugate(body->quaternion));

    motion_properties::move_kinematic(body->motion_properties, delta_position, delta_rotation, delta_time);
    sleep::wake(world.bodies, body);
}

GetLeafShapeResult create_get_leaf_shape_result() { return {nullptr, sub_shape::EMPTY_SUB_SHAPE_ID}; }

void get_leaf_shape(GetLeafShapeResult &out, const Shape *root_shape, SubShapeId sub_shape_id) {
    shapes::get_leaf_shape(out, root_shape, sub_shape_id);
}

GetSubShapeTransformedShapeResult create_get_sub_shape_transformed_shape_result() {
    return {nullptr, vec3f::zero(), quatf::identity(), vec3f::zero(), sub_shape::EMPTY_SUB_SHAPE_ID};
}

void get_sub_shape_transformed_shape(GetSubShapeTransformedShapeResult &out, const Shape *root_shape,
                                     SubShapeId sub_shape_id, Vec3f position, Quatf rotation,
                                     Vec3f scale) {
    // initialize output with input transforms
    out.position = position;
    out.rotation = rotation;
    out.scale = scale;

    // delegate to shape implementation
    shapes::get_sub_shape_transformed_shape(out, root_shape, sub_shape_id);
}

}  // namespace rigid_body

namespace filter {

void set_from_body(Filter &filter, const World &world, BodyId body_id) {
    const RigidBody *body = bodies::get(world.bodies, body_id);
    TUMBLE_ASSERT(body != nullptr);
    if (body == nullptr) return;
    set_from_layer(filter, world.settings.layers, body->object_layer, body->collision_groups, body->collision_mask);
}

}  // namespace filter

TUMBLE_NAMESPACE_END
