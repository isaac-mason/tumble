#include "tumble/physics/ccd.h"

#include "tumble/math/aabox.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/scalar.h"
#include "tumble/math/transform.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/body/motion_properties.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/rigid_body_step.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/collision/cast_utils.h"
#include "tumble/physics/collision/narrowphase.h"
#include "tumble/physics/collision/linear_angular_cast.h"
#include "tumble/physics/constraints/constraint_part/contact_constraint_part.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/filter.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/parallel_for.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/physics/world.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace ccd {

void reset_ccd_body(CCD::Body &ccd_body) {
    ccd_body.body_index = ~0u;
    ccd_body.displacement = vec3f::zero();
    ccd_body.threshold_sq = 0.0f;
    ccd_body.max_penetration = 0.0f;
    ccd_body.hit_body_index = ~0u;
    ccd_body.contact_normal = vec3f::zero();
    ccd_body.contact_point = vec3f::zero();
    ccd_body.fraction = 1.0f;
    ccd_body.fraction_plus_slop = 1.0f;
    ccd_body.contact_settings = ContactSettings();
}

void clear(CCD &ccd, Bodies &bodies, TempAllocator &temp) {
    // only bodies in the ccd records can hold a ccd index. reused slots start at -1.
    for (uint32_t i = 0; i < ccd.ccd_bodies.length; i++) {
        const RigidBody &body = *bodies.pool[ccd.ccd_bodies[i].body_index];
        if (body.set_index != solver_set::NONE) bodies::sim(bodies, body).ccd_body_index = -1;
    }
    if (ccd.paths.length) {
        temp_allocator::free_span(temp, ccd.results);
        temp_allocator::free_span(temp, ccd.paths);
        ccd.results = {};
        ccd.paths = {};
    }
    temp_allocator::free_span(temp, ccd.ccd_bodies);
    ccd.ccd_bodies = {};
}

struct CCDCandidate {
    const RigidBody *body;
    float fraction;
};

constexpr uint32_t CANDIDATE_LOOKAHEAD = 8;

struct CCDSweep {
    const World *world;
    CCD::Body *cast;
    const RigidBody *body_a;
    const RigidBody *body_b;
    const BodySim *sim_a;
    const uint8_t *layers;
    bool pair_validated;
    Vec3f target_displacement;
    CastShapeSettings cast_settings;
    CastShapeHit hit;
    CCD::Result *result;
    uint32_t ordinal;
    CCDCandidate candidates[CANDIDATE_LOOKAHEAD];
    uint32_t candidate_count;
};

static void collect_hit(WorkerContext &worker, CCDSweep &sweep, uint32_t index) {
    const CastShapeHit &hit = sweep.hit;
    ContactManifold &m = worker.narrowphase.ccd_manifold;
    m.base_offset = bodies::sim(sweep.world->bodies, *sweep.body_a).center_of_mass_position;
    manifold::manifold_between_two_faces(m, hit.point_a, hit.point_b, hit.penetration_axis, sweep.world->settings.ccd.manifold_tolerance,
                                         hit.face_a, hit.face_b);
    CCDHit candidate = {};
    candidate.ccd_index = index;
    candidate.sub_shape_id_a = hit.sub_shape_id_a;
    candidate.sub_shape_id_b = hit.sub_shape_id_b;
    candidate.penetration = hit.penetration_depth;
    candidate.num_points = m.num_contact_points < manifold::MAX_CONTACT_POINTS ? m.num_contact_points : manifold::MAX_CONTACT_POINTS;
    for (uint32_t i = 0; i < candidate.num_points; i++) {
        vec3f::store(candidate.points_a[i], manifold::get_world_space_contact_point_on_a(m, i));
        vec3f::store(candidate.points_b[i], manifold::get_world_space_contact_point_on_b(m, i));
    }
    sweep.cast->contact_point = hit.point_b;
    if (m.num_contact_points > 1) {
        Vec3f sum = vec3f::zero();
        for (uint32_t j = 0; j < m.num_contact_points; j++) sum = vec3f::add(sum, m.relative_contact_points_on_b[j]);
        sweep.cast->contact_point = vec3f::add(m.base_offset, vec3f::scale(sum, 1.0f / (float)m.num_contact_points));
    }
    worker.ccd_hits.push(candidate);
}

static bool validate_hit(CastShapeCollector &collector, CCDSweep &sweep, const CastShapeHit &hit, Vec3f normal) {
    const World &world = *sweep.world;
    ContactListener *listener = world.events.listener;
    if (!listener) return true;
    if (!sweep.pair_validated && listener->on_body_pair_validate) {
        if (contacts::rejects_cast_pair(world.contacts, *listener, *sweep.body_a, *sweep.body_b)) {
            cast_shape::force_early_out(collector);
            return false;
        }
        sweep.pair_validated = true;
    }
    if (!listener->on_contact_validate) return true;
    const bool swap = sweep.body_a->id > sweep.body_b->id;
    const RigidBody &a = swap ? *sweep.body_b : *sweep.body_a;
    const RigidBody &b = swap ? *sweep.body_a : *sweep.body_b;
    const SubShapeId sub_a = swap ? hit.sub_shape_id_b : hit.sub_shape_id_a;
    const SubShapeId sub_b = swap ? hit.sub_shape_id_a : hit.sub_shape_id_b;
    Float3 point_a, point_b;
    vec3f::store(point_a, swap ? hit.point_b : hit.point_a);
    vec3f::store(point_b, swap ? hit.point_a : hit.point_b);
    const ContactEvent event = contact_constraints::make_contact_event(contacts::INVALID_CONTACT_KEY, a, b, sub_a, sub_b,
        shapes::get_shape_material(a.shape, sub_a), shapes::get_shape_material(b.shape, sub_b),
        swap ? vec3f::negate(normal) : normal, hit.penetration_depth, 1, &point_a, &point_b);
    return listener->on_contact_validate(*listener, event);
}

static bool precedes_hit(const CCDSweep &sweep, const CastShapeHit &hit, float fraction_plus_slop, uint32_t ordinal) {
    const CCD::Body &cast = *sweep.cast;
    if (fraction_plus_slop != cast.fraction_plus_slop) return fraction_plus_slop < cast.fraction_plus_slop;
    if (cast.hit_body_index == ~0u) return false;
    const BodyId previous = sweep.world->bodies.pool[cast.hit_body_index]->id;
    if (sweep.body_b->id != previous) return sweep.body_b->id < previous;
    if (hit.sub_shape_id_a != sweep.hit.sub_shape_id_a) return hit.sub_shape_id_a < sweep.hit.sub_shape_id_a;
    if (hit.sub_shape_id_b != sweep.hit.sub_shape_id_b) return hit.sub_shape_id_b < sweep.hit.sub_shape_id_b;
    return ordinal < sweep.ordinal;
}

static float exclusive_fraction_limit(float fraction) {
    return __builtin_bit_cast(float, __builtin_bit_cast(uint32_t, fraction) + 1u);
}

template <bool MIXED>
static bool store_hit(CastShapeCollector &collector, CCDSweep &sweep, const CastShapeHit &hit, Vec3f normal,
                      float adjusted, uint32_t ordinal, bool linear) {
    if (!precedes_hit(sweep, hit, adjusted, ordinal) || !validate_hit(collector, sweep, hit, normal)) return false;
    CCD::Body &cast = *sweep.cast;
    cast.hit_body_index = sweep.body_b->index;
    cast.fraction = hit.fraction;
    cast.fraction_plus_slop = adjusted;
    cast.contact_normal = normal;
    sweep.ordinal = ordinal;
    if constexpr (MIXED) sweep.result->linear = linear;
    collector.early_out_fraction = exclusive_fraction_limit(adjusted);
    cast_shape::copy_hit(sweep.hit, hit);
    return true;
}

void add_toi_hit(CastShapeCollector &collector, const CastShapeHit &hit, uint32_t ordinal) {
    auto &sweep = *static_cast<CCDSweep *>(collector.context);
    store_hit<true>(collector, sweep, hit, hit.penetration_axis, hit.fraction, ordinal, false);
}

template <bool MIXED>
static void ccd_add_hit(CastShapeCollector &collector, const CastShapeHit &hit) {
    CCDSweep &sweep = *static_cast<CCDSweep *>(collector.context);
    CCD::Body &cast = *sweep.cast;
    const float fraction = hit.fraction;
    if (fraction > cast.fraction_plus_slop) return;
    const Vec3f normal = vec3f::normalize_or_zero(hit.penetration_axis);
    const float denominator = vec3f::dot(normal, cast.displacement);
    if (denominator <= cast.max_penetration) return;
    const float fraction_plus_slop = fraction + cast.max_penetration / denominator;
    if (!store_hit<MIXED>(collector, sweep, hit, normal, fraction_plus_slop, 0, true)) return;
    const Vec3f body_b_motion = vec3f::scale(sweep.target_displacement, fraction);
    if (vec3f::squared_length(body_b_motion) > 1.0e-12f) {
        sweep.hit.point_a = vec3f::add(sweep.hit.point_a, body_b_motion);
        sweep.hit.point_b = vec3f::add(sweep.hit.point_b, body_b_motion);
        for (uint32_t i = 0; i < sweep.hit.face_a.num_vertices; i++) sweep.hit.face_a.vertices[i] = vec3f::add(sweep.hit.face_a.vertices[i], body_b_motion);
        for (uint32_t i = 0; i < sweep.hit.face_b.num_vertices; i++) sweep.hit.face_b.vertices[i] = vec3f::add(sweep.hit.face_b.vertices[i], body_b_motion);
    }
}

static Vec3f body_motion(const World &world, const RigidBody &body, const BodySim &sim) {
    if (body.motion_type == MotionType::DYNAMIC && sim.motion.motion_quality == MotionQuality::LINEAR_CAST)
        return vec3f::scale(bodies::linear_velocity(world.bodies, body), world.delta_time);
    return vec3f::zero();
}

static Transform post_turn(const Shape *shape, const toi::Sweep &path) {
    return transform::make(vec3f::subtract(path.center, vec3f::transform_quat(shape->center_of_mass, path.end)), path.end);
}

template <bool MIXED>
static CastShapeCollector make_collector(CCDSweep &sweep, const RigidBody *body_b) {
    sweep.body_b = body_b;
    sweep.pair_validated = false;
    CastShapeCollector collector = cast_shape::create_collector(CollectorKind::CUSTOM);
    collector.body_id_b = body_b->id;
    collector.custom_add_hit = ccd_add_hit<MIXED>;
    collector.context = &sweep;
    collector.early_out_fraction = scalar::min(1.0f, exclusive_fraction_limit(sweep.cast->fraction_plus_slop));
    return collector;
}

static void visit_swept_pair(CCDSweep &sweep, const RigidBody &body_b, const BodySim &sim_b, const CCD::Path &a) {
    const World &world = *sweep.world;
    const RigidBody &body_a = *sweep.body_a;
    const CCD::Path fixed{{sim_b.center_of_mass_position, {}, sim_b.quaternion, sim_b.quaternion}, sim_b.aabb, false};
    const auto &b = sim_b.ccd_body_index < 0 ? fixed : world.ccd.paths[(uint32_t)sim_b.ccd_body_index];
    if (!aabox::intersects(a.bounds, b.bounds)) return;
    CastShapeCollector collector = make_collector<true>(sweep, &body_b);
    if (linear_angular_cast::visit_pair(collector, *sweep.result, sweep.cast_settings, world.settings.ccd.manifold_tolerance,
                               body_a.shape, a, body_b.shape, b)) return;
    sweep.result->fallback++;
    if (!shapes::cast_fn(body_a.shape->type, body_b.shape->type)) {
        sweep.result->missing_handler++;
        return;
    }
    sweep.target_displacement = b.sweep.displacement;
    const Vec3f direction = vec3f::subtract(a.sweep.displacement, sweep.target_displacement);
    if (vec3f::squared_length(direction) < sweep.cast->threshold_sq) return;
    sweep.cast_settings.active_edge_movement_direction = direction;
    narrowphase::cast_shape_vs_shape(collector, sweep.cast_settings, body_a.shape, sub_shape::builder(), post_turn(body_a.shape, a.sweep),
                                     direction, body_b.shape, sub_shape::builder(), post_turn(body_b.shape, b.sweep));
}

template <bool MIXED>
static void visit_ccd_body(BodyVisitor *visitor, const RigidBody *body_b) {
    CCDSweep &sweep = *static_cast<CCDSweep *>(visitor->context);
    const World &world = *sweep.world;
    const RigidBody &body_a = *sweep.body_a;

    if (sweep.layers[body_b->object_layer] != 1 || body_b->sensor) return;
    if (!filter::should_pair_collide(body_a.collision_groups, body_a.collision_mask, body_b->collision_groups, body_b->collision_mask)) return;
    const BodySim &sim_b = bodies::sim(world.bodies, *body_b);
    if (sim_b.ccd_body_index >= 0 && body_a.id > body_b->id) return;
    if (!constraints::should_bodies_collide(world.constraints, body_a, *body_b)) return;

    if constexpr (MIXED) {
        const auto &a = world.ccd.paths[(uint32_t)sweep.sim_a->ccd_body_index];
        if (a.swept && !aabox::intersects(a.bounds, sim_b.aabb)) return;
        if (a.swept || (sim_b.ccd_body_index >= 0 && world.ccd.paths[(uint32_t)sim_b.ccd_body_index].swept)) {
            visit_swept_pair(sweep, *body_b, sim_b, a);
            return;
        }
    }

    sweep.target_displacement = body_motion(world, *body_b, sim_b);
    const Vec3f direction = vec3f::subtract(sweep.cast->displacement, sweep.target_displacement);
    if (vec3f::squared_length(direction) < sweep.cast->threshold_sq) return;
    const BodySim &sim_a = *sweep.sim_a;
    const Vec3f extent = vec3f::scale(aabox::size(sim_a.aabb), 0.5f);
    const AABox expanded = aabox::expand_by_extents(sim_b.aabb, extent);
    const Rayf ray = {aabox::center(sim_a.aabb), direction, 1.0f};
    if (cast_utils::ray_distance_to_box3(ray, expanded) > sweep.cast->fraction_plus_slop) return;

    CastShapeCollector collector = make_collector<MIXED>(sweep, body_b);
    sweep.cast_settings.active_edge_movement_direction = direction;

    narrowphase::cast_shape_vs_shape(collector, sweep.cast_settings, body_a.shape, sub_shape::builder(), transform::make(sim_a.position, sim_a.quaternion),
                                     direction, body_b->shape, sub_shape::builder(), transform::make(sim_b.position, sim_b.quaternion));

    if (!MIXED && body_b->motion_type == MotionType::STATIC && !cast_shape::should_early_out(collector)) {
        visitor->early_out_fraction = collector.early_out_fraction;
    }
}

static void prefetch_sim(const World &world, const RigidBody &body) {
    const BodySim *sim = &bodies::sim(world.bodies, body);
    __builtin_prefetch(sim);
    __builtin_prefetch(&sim->aabb);
    __builtin_prefetch(&sim->motion);
}

template <bool MIXED>
static void visit_candidate(BodyVisitor *visitor, const CCDCandidate &candidate) {
    if (candidate.fraction < visitor->early_out_fraction) visit_ccd_body<MIXED>(visitor, candidate.body);
}

template <bool MIXED>
static void add_candidate(BodyVisitor *visitor, const RigidBody *body) {
    CCDSweep &sweep = *static_cast<CCDSweep *>(visitor->context);
    if (body == sweep.body_a) return;
    __builtin_prefetch(body);
    __builtin_prefetch(&body->object_layer);
    __builtin_prefetch(&body->set_index);
    const uint32_t count = sweep.candidate_count++;
    CCDCandidate &slot = sweep.candidates[count % CANDIDATE_LOOKAHEAD];
    if (count >= CANDIDATE_LOOKAHEAD) visit_candidate<MIXED>(visitor, slot);
    if (count >= CANDIDATE_LOOKAHEAD / 2) prefetch_sim(*sweep.world, *sweep.candidates[(count - CANDIDATE_LOOKAHEAD / 2) % CANDIDATE_LOOKAHEAD].body);
    slot = {body, visitor->fraction};
}

template <bool MIXED>
static void visit_remaining_candidates(BodyVisitor &visitor, CCDSweep &sweep) {
    const uint32_t count = sweep.candidate_count;
    for (uint32_t i = count < CANDIDATE_LOOKAHEAD ? 0 : count - CANDIDATE_LOOKAHEAD; i < count; i++) {
        visit_candidate<MIXED>(&visitor, sweep.candidates[i % CANDIDATE_LOOKAHEAD]);
    }
    sweep.candidate_count = 0;
}

static void report_hit(World &world, const CCDHit &hit) {
    CCD::Body &cast = world.ccd.ccd_bodies[hit.ccd_index];
    RigidBody &body_a = *world.bodies.pool[cast.body_index];
    RigidBody &body_b = *world.bodies.pool[cast.hit_body_index];
    const bool swap = body_a.id > body_b.id;
    RigidBody &a = swap ? body_b : body_a;
    RigidBody &b = swap ? body_a : body_b;
    int32_t index = contacts::find_contact(world.contacts, a, b);
    if (index == contacts::INVALID_CONTACT_KEY) index = contacts::create_contact(world.contacts, a, b);
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)index];
    const SubShapeId sub_a = swap ? hit.sub_shape_id_b : hit.sub_shape_id_a;
    const SubShapeId sub_b = swap ? hit.sub_shape_id_a : hit.sub_shape_id_b;
    Manifold *record = contacts::find_manifold(world.contacts, contact, sub_a, sub_b);
    if (!record) record = contacts::add_manifold(world.contacts, contact, sub_a, sub_b);
    record->last_processed_frame = world.contacts.frame_stamp;
    const int32_t material_a = shapes::get_shape_material(a.shape, sub_a);
    const int32_t material_b = shapes::get_shape_material(b.shape, sub_b);
    ContactSettings &settings = cast.contact_settings;
    contact_constraints::combine_materials(settings, world.contact_constraints, a, material_a, b, material_b);
    contact_constraints::report_manifold(world.events.contact_begins, world.events, *record, settings, index, a, b, material_a, material_b,
                                         swap ? vec3f::negate(cast.contact_normal) : cast.contact_normal, hit.penetration, hit.num_points,
                                         swap ? hit.points_b : hit.points_a, swap ? hit.points_a : hit.points_b, false);
    if (settings.is_sensor) {
        cast.fraction_plus_slop = 1.0f;
        cast.hit_body_index = ~0u;
        return;
    }
    if (swap) {
        const float inv_mass_scale = settings.inv_mass_scale_1;
        settings.inv_mass_scale_1 = settings.inv_mass_scale_2;
        settings.inv_mass_scale_2 = inv_mass_scale;
        const float inv_inertia_scale = settings.inv_inertia_scale_1;
        settings.inv_inertia_scale_1 = settings.inv_inertia_scale_2;
        settings.inv_inertia_scale_2 = inv_inertia_scale;
    }
}

static constexpr uint32_t CCD_MIN_RANGE = 4;
static constexpr uint32_t CCD_BLOCKS_PER_WORKER = 32;

template <bool MIXED>
static void find_ccd_range(HitRange &range, World &world, uint32_t begin, uint32_t end, uint32_t worker_index) {
    WorkerContext &worker = world.workers[worker_index];
    range.worker = worker_index;
    range.begin = worker.ccd_hits.length;
    const Layers &layers = world.settings.layers;
    const Broadphase &broadphase = world.broadphase;
    const uint32_t trees = broadphase.trees.length;

    CCDSweep sweep = {};
    sweep.world = &world;
    sweep.cast_settings = cast_shape::default_settings();
    sweep.cast_settings.collect_faces = true;
    sweep.cast_settings.return_deepest_point = true;
    sweep.cast_settings.collide_with_backfaces_convex = false;
    sweep.cast_settings.collide_with_backfaces_triangles = false;
    sweep.cast_settings.collide_only_with_active_edges = world.settings.narrowphase.collide_only_with_active_edges;

    for (uint32_t i = begin; i < end; i++) {
        CCD::Body &cast = world.ccd.ccd_bodies[i];
        const RigidBody &body_a = *world.bodies.pool[cast.body_index];
        const BodySim &sim_a = bodies::sim(world.bodies, body_a);
        sweep.cast = &cast;
        sweep.body_a = &body_a;
        sweep.sim_a = &sim_a;
        sweep.layers = layers.object_layer_pairs.data + body_a.object_layer * layers.object_layers;
        if constexpr (MIXED) sweep.result = &world.ccd.results[i];

        BodyVisitor visitor = body_visitor::create(add_candidate<MIXED>, &sweep);
        visitor.early_out_fraction = 1.0f;
        const uint8_t *broadphase_layers = layers.object_vs_broadphase.data + body_a.object_layer * layers.broadphase_layers;
        const segment::Ray4 ray = segment::make4(segment::make(aabox::center(sim_a.aabb), cast.displacement), aabox::extents(sim_a.aabb).v);
        for (uint32_t t = 0; t < trees; t++) {
            const QuadTree &tree = broadphase.trees[t];
            if (tree.num_bodies == 0 || broadphase_layers[broadphase::tree_layer(broadphase, t)] != 1) continue;
            if (MIXED && world.ccd.paths[i].swept) {
                quad_tree::overlap_leaves(world.bodies, tree, world.ccd.paths[i].bounds, visitor);
            } else {
                quad_tree::cast_leaves(world.bodies, tree, ray, visitor);
            }
        }
        visit_remaining_candidates<MIXED>(visitor, sweep);
        if (cast.hit_body_index != ~0u) collect_hit(worker, sweep, i);
    }
    range.end = worker.ccd_hits.length;
}

template <bool MIXED>
static void find_all(World &world) {
    const uint32_t count = world.ccd.ccd_bodies.length;
    if (!count) return;
    const auto ranges = parallel_for_outputs<CCD_BLOCKS_PER_WORKER>(world.ccd_outputs, world, count, CCD_MIN_RANGE,
        [&](HitRange &range, uint32_t begin, uint32_t end, uint32_t worker) { find_ccd_range<MIXED>(range, world, begin, end, worker); });
    for (uint32_t r = 0; r < ranges.length; r++) {
        const HitRange &range = ranges[r];
        const auto &hits = world.workers[range.worker].ccd_hits;
        for (uint32_t i = range.begin; i < range.end; i++) report_hit(world, hits[i]);
    }
    for (uint32_t w = 0; w < world.workers.length; w++) world.workers[w].ccd_hits.length = 0;
}

[[gnu::noinline]] void find_contacts(World &world) {
    if (world.ccd.paths.length) find_all<true>(world);
    else find_all<false>(world);
}

/** the world inverse inertia of a dynamic body at its rotation, scaled by a contact's inverse inertia scale */
static Mat4f scaled_inverse_inertia(const BodySim &sim, Quatf rotation, float scale) {
    const Mat4f inverse_inertia = motion_properties::get_inverse_inertia_for_rotation(sim.motion, mat4f::from_quat(rotation));
    return scale == 1.0f ? inverse_inertia : mat4f::multiply_scalar(inverse_inertia, scale);
}

/**
 * the impulse of a ccd contact on its dynamic body a: one velocity iteration of a normal part and, within the friction
 * cone, a friction part
 */
template <MotionType TYPE_B, bool MIXED>
static void resolve_ccd_contact(World &world, const CCD::Body &ccd_body, RigidBody &body_a, RigidBody &body_b) {
    constexpr MotionType TYPE_A = MotionType::DYNAMIC;
    Bodies &bodies = world.bodies;
    const BodySim &sim_a = bodies::sim(bodies, body_a);
    const BodySim &sim_b = bodies::sim(bodies, body_b);

    const Vec3f contact_point = ccd_body.contact_point;
    const Vec3f contact_normal = ccd_body.contact_normal;
    const Vec3f center_a = vec3f::scale_and_add(sim_a.center_of_mass_position, ccd_body.displacement, ccd_body.fraction);
    Vec3f center_b = sim_b.center_of_mass_position;
    Quatf rotation_a = sim_a.quaternion, rotation_b = sim_b.quaternion;
    if constexpr (MIXED) {
        const uint32_t index = (uint32_t)sim_a.ccd_body_index;
        const bool linear = world.ccd.results[index].linear;
        const auto &a = world.ccd.paths[index];
        if (a.swept) rotation_a = linear ? a.sweep.end : toi::rotation_at(a.sweep, ccd_body.fraction);
        if (sim_b.ccd_body_index >= 0) {
            const auto &b = world.ccd.paths[(uint32_t)sim_b.ccd_body_index];
            if (!linear || a.swept || b.swept) center_b = vec3f::scale_and_add(b.sweep.center, b.sweep.displacement, ccd_body.fraction);
            if (b.swept) rotation_b = linear ? b.sweep.end : toi::rotation_at(b.sweep, ccd_body.fraction);
        }
    }
    const Vec3f r1_plus_u = vec3f::subtract(contact_point, center_a);
    const Vec3f r2 = vec3f::subtract(contact_point, center_b);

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
    const Mat4f inv_inertia_a = scaled_inverse_inertia(sim_a, rotation_a, settings.inv_inertia_scale_1);
    float inv_mass_b = 0.0f;
    Mat4f inv_inertia_b = mat4f::zero();
    if constexpr (TYPE_B == MotionType::DYNAMIC) {
        inv_mass_b = settings.inv_mass_scale_2 * sim_b.motion.inv_mass;
        inv_inertia_b = scaled_inverse_inertia(sim_b, rotation_b, settings.inv_inertia_scale_2);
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

template <bool MIXED>
static void apply_ccd(World &world, const CCD::Body &ccd_body, RigidBody &body_a, RigidBody &body_b) {
    if (body_b.motion_type == MotionType::DYNAMIC) {
        sleep::wake(world, &body_b);
        body_b.keep_awake = true;
        world.islands.list[body_b.island.island].awake_stamp = world.islands.stamp;
    }
    switch (body_b.motion_type) {
        case MotionType::STATIC: resolve_ccd_contact<MotionType::STATIC, MIXED>(world, ccd_body, body_a, body_b); break;
        case MotionType::KINEMATIC: resolve_ccd_contact<MotionType::KINEMATIC, MIXED>(world, ccd_body, body_a, body_b); break;
        case MotionType::DYNAMIC: resolve_ccd_contact<MotionType::DYNAMIC, MIXED>(world, ccd_body, body_a, body_b); break;
    }
}

struct CastReference {
    uint64_t key;
    CCD::Body *cast;
};

template <bool MIXED>
static void resolve_all(World &world) {
    const auto casts = world.ccd.ccd_bodies;
    if (!casts.length) return;
    TempAllocator &temp = world.temp_allocator;
    auto order = temp_allocator::allocate_span<CastReference>(temp, casts.length);
    auto scratch = temp_allocator::allocate_span<CastReference>(temp, casts.length);
    for (uint32_t i = 0; i < casts.length; i++) {
        CCD::Body &cast = casts[i];
        const uint64_t time = __builtin_bit_cast(uint32_t, cast.fraction_plus_slop);
        order[i] = {(time << 32) | world.bodies.pool[cast.body_index]->id, &cast};
    }
    const CastReference *sorted = sort::radix_sort_by(order.data, scratch.data, casts.length, [](const CastReference &ref) { return ref.key; });
    for (uint32_t i = 0; i < casts.length; i++) {
        const CCD::Body &cast = *sorted[i].cast;
        RigidBody &a = *world.bodies.pool[cast.body_index];
        if (cast.hit_body_index != ~0u) {
            RigidBody &b = *world.bodies.pool[cast.hit_body_index];
            const int32_t index = bodies::sim(world.bodies, b).ccd_body_index;
            CCD::Body *other = index >= 0 ? &casts[(uint32_t)index] : nullptr;
            if (other && other->fraction > cast.fraction) {
                other->hit_body_index = ~0u;
                other->fraction_plus_slop = cast.fraction;
                if constexpr (MIXED) world.ccd.results[(uint32_t)index].linear = world.ccd.results[(uint32_t)bodies::sim(world.bodies, a).ccd_body_index].linear;
            }
            if (!other || other->fraction >= cast.fraction) apply_ccd<MIXED>(world, cast, a, b);
        }
        BodySim &sim = bodies::sim(world.bodies, a);
        rigid_body_step::add_position_step(sim, vec3f::scale(cast.displacement, cast.fraction_plus_slop));
        if constexpr (MIXED) {
            const uint32_t index = (uint32_t)sim.ccd_body_index;
            const auto &path = world.ccd.paths[index];
            if (path.swept) {
                contacts::invalidate_recycling(world.contacts, a);
                sim.quaternion = world.ccd.results[index].linear ? path.sweep.end : toi::rotation_at(path.sweep, cast.fraction_plus_slop);
                bodies::refresh_world_inverse_inertia(a, sim);
                if (cast.fraction_plus_slop < 1.0f) {
                    a.keep_awake = true;
                    world.islands.list[a.island.island].awake_stamp = world.islands.stamp;
                }
            }
        }
    }
    temp_allocator::free_span(temp, scratch);
    temp_allocator::free_span(temp, order);
}

[[gnu::noinline]] void resolve_contacts(World &world) {
    if (world.ccd.paths.length) resolve_all<true>(world);
    else resolve_all<false>(world);
}

}  // namespace ccd

TUMBLE_NAMESPACE_END
