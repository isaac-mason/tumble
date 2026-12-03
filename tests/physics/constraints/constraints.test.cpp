#include "tumble/util/error.h"
#include "tumble/math/scalar.h"
#include "tumble/physics/constraints/cone_constraint.h"
#include "physics/constraints/constraint_test_scene.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/constraints/distance_constraint.h"
#include "tumble/physics/constraints/fixed_constraint.h"
#include "tumble/physics/constraints/hinge_constraint.h"
#include "tumble/physics/constraints/point_constraint.h"
#include "tumble/physics/update.h"
#include "test.h"


static bool has_id(const ConstraintScene &scene, BodyId body, ConstraintId id) {
    for (uint32_t i = 0; i < bodies::get(scene.world->bodies, body)->constraint_ids.length; i++) {
        if (bodies::get(scene.world->bodies, body)->constraint_ids[i] == id) return true;
    }
    return false;
}

void test_constraints_pools(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    for (uint32_t type = 0; type < constraint_id::CONSTRAINT_TYPE_COUNT; type++) {
        const Constraints::Pool &pool = scene.world->constraints.pools[type];
        CHECK(ctx, pool.type == (ConstraintType)type && pool.stride == 0 && pool.count == 0);
    }

    // each type's stride holds its record, which starts with the base
    Constraints::Pool &points = constraints::ensure_pool(scene.world->constraints, ConstraintType::POINT);
    CHECK(ctx, points.stride >= sizeof(PointConstraint) && points.stride % 8 == 0);
    CHECK(ctx, constraints::ensure_pool(scene.world->constraints, ConstraintType::DISTANCE).stride >=
                   sizeof(DistanceConstraint));
    CHECK(ctx, constraints::ensure_pool(scene.world->constraints, ConstraintType::FIXED).stride >= sizeof(FixedConstraint));
    CHECK(ctx, constraints::ensure_pool(scene.world->constraints, ConstraintType::CONE).stride >= sizeof(ConeConstraint));
    CHECK(ctx, &constraints::ensure_pool(scene.world->constraints, ConstraintType::POINT) == &points);

    // records of different types in one world; growing a pool keeps earlier records intact
    BodyId a = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_body(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    ConstraintId ids[20];
    for (uint32_t i = 0; i < 20; i++) {
        ids[i] = point_constraint::create(*scene.world, a, b, {});
    }
    const ConstraintId fixed = fixed_constraint::create(*scene.world, a, b, {});
    CHECK(ctx, points.count == 20 && scene.world->constraints.pools[(uint32_t)ConstraintType::FIXED].count == 1);
    bool intact = true;
    for (uint32_t i = 0; i < 20; i++) {
        const ConstraintBase *base = constraints::get(scene.world->constraints, ids[i]);
        intact = intact && base != nullptr && base->index == i && base->id == ids[i];
    }
    CHECK(ctx, intact);
    CHECK(ctx, constraint_id::index(fixed) == 0 && constraints::get(scene.world->constraints, fixed)->id == fixed);
    CHECK(ctx, bodies::get(scene.world->bodies, a)->constraint_ids.length == 21 && bodies::get(scene.world->bodies, b)->constraint_ids.length == 21);

    // an unknown index, a pool never used, a wrong sequence: nothing
    CHECK(ctx, constraints::get(scene.world->constraints, constraint_id::ser(20, ConstraintType::POINT, 20)) == nullptr);
    CHECK(ctx, constraints::get(scene.world->constraints, constraint_id::ser(0, ConstraintType::HINGE, 0)) == nullptr);
    CHECK(ctx, constraints::get(scene.world->constraints, constraint_id::ser(3, ConstraintType::POINT, 4)) == nullptr);
    release_constraint_scene(scene);
}

void test_constraints_pool_caps_at_the_id_index_range(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId a = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_body(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    const ConstraintId live = point_constraint::create(*scene.world, a, b, {});
    Constraints::Pool &points = scene.world->constraints.pools[(uint32_t)ConstraintType::POINT];
    // a pool already holding every index the id has room for: the next record is refused, not wrapped onto index 0
    const uint32_t count = points.count;
    points.count = constraint_id::MAX_CONSTRAINT_INDEX + 1;
    util::error_clear();
    CHECK(ctx, constraints::allocate_index(points) == ~0u);
    CHECK(ctx, util::error() == Error::QUOTA);
    util::error_clear();
    CHECK(ctx, point_constraint::create(*scene.world, a, b, {}) == constraint_id::INVALID_CONSTRAINT_ID);
    CHECK(ctx, util::error() == Error::QUOTA);
    util::error_clear();
    points.count = count;
    CHECK(ctx, constraints::get(scene.world->constraints, live) != nullptr && bodies::get(scene.world->bodies, a)->constraint_ids.length == 1);
    release_constraint_scene(scene);
}

void test_constraints_remove_by_id(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId a = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_body(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    BodyId c = add_body(scene, MotionType::DYNAMIC, {2.0f, 0.0f, 0.0f});
    const ConstraintId ab = distance_constraint::create(*scene.world, a, b, {});
    const ConstraintId bc = cone_constraint::create(*scene.world, b, c, {});
    // a body constrained to itself is tracked once
    const ConstraintId aa = point_constraint::create(*scene.world, a, a, {});
    CHECK(ctx, bodies::get(scene.world->bodies, a)->constraint_ids.length == 2 && bodies::get(scene.world->bodies, b)->constraint_ids.length == 2 && bodies::get(scene.world->bodies, c)->constraint_ids.length == 1);

    CHECK(ctx, constraints::remove(*scene.world, ab));
    CHECK(ctx, constraints::get(scene.world->constraints, ab) == nullptr);
    CHECK(ctx, !has_id(scene, a, ab) && !has_id(scene, b, ab) && has_id(scene, b, bc) && has_id(scene, a, aa));
    CHECK(ctx, scene.world->constraints.pools[(uint32_t)ConstraintType::DISTANCE].free_indices.length == 1);
    // removing again is a no-op
    CHECK(ctx, !constraints::remove(*scene.world, ab));
    CHECK(ctx, scene.world->constraints.pools[(uint32_t)ConstraintType::DISTANCE].free_indices.length == 1);

    CHECK(ctx, constraints::remove(*scene.world, aa));
    CHECK(ctx, bodies::get(scene.world->bodies, a)->constraint_ids.length == 0);

    // the slot comes back with a fresh sequence
    const ConstraintId again = distance_constraint::create(*scene.world, a, c, {});
    CHECK(ctx, constraint_id::index(again) == constraint_id::index(ab) && again != ab);
    CHECK(ctx, constraints::get(scene.world->constraints, ab) == nullptr && constraints::get(scene.world->constraints, again) != nullptr);
    release_constraint_scene(scene);
}

void test_constraints_sequence_per_slot(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId a = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_body(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    const ConstraintId kept = point_constraint::create(*scene.world, a, b, {});
    ConstraintId churned = point_constraint::create(*scene.world, a, b, {});
    const uint32_t churned_index = constraint_id::index(churned);
    CHECK(ctx, constraint_id::sequence(kept) == 1 && constraint_id::sequence(churned) == 1);

    // a slot taken again bumps its own sequence, wrapping at 8 bits; the other slot's id is untouched
    bool bumped = true;
    for (uint32_t round = 0; round < constraint_id::MAX_SEQUENCE + 1; round++) {
        const ConstraintId stale = churned;
        constraints::remove(*scene.world, stale);
        churned = point_constraint::create(*scene.world, a, b, {});
        bumped = bumped && constraint_id::index(churned) == churned_index &&
                 constraint_id::sequence(churned) == ((constraint_id::sequence(stale) + 1) & constraint_id::SEQUENCE_MASK) &&
                 constraints::get(scene.world->constraints, stale) == nullptr && constraints::get(scene.world->constraints, churned) != nullptr;
    }
    CHECK(ctx, bumped);
    CHECK(ctx, constraint_id::sequence(churned) == 1);
    CHECK(ctx, constraints::get(scene.world->constraints, kept) != nullptr && constraint_id::sequence(kept) == 1);

    // a fresh slot starts at 1 whatever the pool's other slots have been through, as does another type's pool
    const ConstraintId fresh = point_constraint::create(*scene.world, a, b, {});
    CHECK(ctx, constraint_id::index(fresh) == 2 && constraint_id::sequence(fresh) == 1);
    const ConstraintId other_type = fixed_constraint::create(*scene.world, a, b, {});
    CHECK(ctx, constraint_id::index(other_type) == 0 && constraint_id::sequence(other_type) == 1);
    release_constraint_scene(scene);
}

void test_constraints_destroy_body_constraints(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId hub = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId spokes[3];
    ConstraintId ids[3];
    for (uint32_t i = 0; i < 3; i++) {
        spokes[i] = add_body(scene, MotionType::DYNAMIC, {(float)i + 1.0f, 0.0f, 0.0f});
        ids[i] = point_constraint::create(*scene.world, hub, spokes[i], {});
    }
    const ConstraintId between = fixed_constraint::create(*scene.world, spokes[0], spokes[1], {});

    constraints::destroy_body_constraints(*scene.world, *bodies::get(scene.world->bodies, hub));
    CHECK(ctx, bodies::get(scene.world->bodies, hub)->constraint_ids.length == 0);
    for (uint32_t i = 0; i < 3; i++) {
        CHECK(ctx, constraints::get(scene.world->constraints, ids[i]) == nullptr);
        CHECK(ctx, !has_id(scene, spokes[i], ids[i]));
    }
    // a constraint between two other bodies is untouched
    CHECK(ctx, constraints::get(scene.world->constraints, between) != nullptr);
    CHECK(ctx, bodies::get(scene.world->bodies, spokes[0])->constraint_ids.length == 1 && bodies::get(scene.world->bodies, spokes[1])->constraint_ids.length == 1 && bodies::get(scene.world->bodies, spokes[2])->constraint_ids.length == 0);
    release_constraint_scene(scene);
}

void test_constraints_sort(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId a = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_body(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    const ConstraintId p0 = point_constraint::create(*scene.world, a, b, {});
    const ConstraintId p1 = point_constraint::create(*scene.world, a, b, {});
    const ConstraintId d0 = distance_constraint::create(*scene.world, a, b, {});
    const ConstraintId f0 = fixed_constraint::create(*scene.world, a, b, {});
    const ConstraintId c0 = cone_constraint::create(*scene.world, a, b, {});
    const ConstraintId p2 = point_constraint::create(*scene.world, a, b, {});

    CHECK(ctx, constraints::get(scene.world->constraints, p2)->list_index == 5);

    collections::Array<ConstraintId> ids = {};
    ids.push(f0);
    ids.push(p0);
    ids.push(p2);
    ids.push(d0);
    ids.push(c0);
    ids.push(p1);
    constraints::sort_constraint_ids(scene.world->constraints, ids);
    CHECK(ctx, ids[0] == p0 && ids[1] == p1 && ids[2] == d0 && ids[3] == f0 && ids[4] == c0 && ids[5] == p2);
    ids.release();

    constraints::remove(*scene.world, p1);
    CHECK(ctx, constraints::get(scene.world->constraints, p2)->list_index == 1 && scene.world->constraints.list.length == 5 && scene.world->constraints.list[1] == p2);
    // and a body's removal takes its constraints out too
    rigid_body::remove(*scene.world, a);
    CHECK(ctx, scene.world->constraints.list.length == 0);
    release_constraint_scene(scene);
}

// an island lists its constraints in creation order whatever their types, which is the order the step solves them in
void test_constraints_island_solves_in_creation_order_across_types(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId a = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_body(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    BodyId c = add_body(scene, MotionType::DYNAMIC, {2.0f, 0.0f, 0.0f});
    const ConstraintId hinge = hinge_constraint::create(*scene.world, a, b, {.point_a = vec3f::make(0.5f, 0.0f, 0.0f), .point_b = vec3f::make(0.5f, 0.0f, 0.0f)});
    const ConstraintId point = point_constraint::create(*scene.world, b, c, {.point_a = vec3f::make(1.5f, 0.0f, 0.0f), .point_b = vec3f::make(1.5f, 0.0f, 0.0f)});
    const ConstraintId distance = distance_constraint::create(*scene.world, a, c, {});
    world::step(*scene.world, 1.0f / 60.0f);

    const SolverSet &awake = scene.world->bodies.sets.sets[solver_set::AWAKE];
    CHECK(ctx, awake.islands.length == 1);
    CHECK(ctx, awake.joints.length == 3 && awake.joints[0] == hinge && awake.joints[1] == point && awake.joints[2] == distance);
    const Island &island = scene.world->islands.list[awake.islands[0]];
    CHECK(ctx, island.bodies.count == 3 && island.joints.count == 3 && island.joints.head == hinge && island.joints.tail == distance);
    release_constraint_scene(scene);
}

// a joint sleeps and wakes with its island, between the awake set's joints and the sleeping set's
void test_constraints_sleep_and_wake_with_their_island(TestCtx &ctx) {
    ConstraintScene scene = make_constraint_scene();
    BodyId a = add_body(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_body(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    BodyId c = add_body(scene, MotionType::DYNAMIC, {5.0f, 0.0f, 0.0f});
    BodyId anchor = add_body(scene, MotionType::STATIC, {5.0f, 5.0f, 0.0f});
    const ConstraintId ab = point_constraint::create(*scene.world, a, b, {});
    const ConstraintId lone = point_constraint::create(*scene.world, anchor, c, {});
    SolverSets &sets = scene.world->bodies.sets;
    CHECK(ctx, sets.sets[solver_set::AWAKE].joints.length == 2 && sets.sets[solver_set::AWAKE].islands.length == 2);

    // the jointed bodies are one island: sleeping one sleeps both and the joint, leaving c's joint awake
    rigid_body::sleep(*scene.world, a);
    const ConstraintBase &joint = *constraints::get(scene.world->constraints, ab);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, a) && rigid_body::is_sleeping(*scene.world, b) && !rigid_body::is_sleeping(*scene.world, c));
    CHECK(ctx, joint.set_index >= solver_set::FIRST_SLEEPING && joint.set_index == bodies::get(scene.world->bodies, a)->set_index);
    CHECK(ctx, sets.sets[solver_set::AWAKE].joints.length == 1 && sets.sets[solver_set::AWAKE].joints[0] == lone);
    CHECK(ctx, sets.sets[joint.set_index].joints.length == 1 && sets.sets[joint.set_index].joints[0] == ab);

    rigid_body::wake(*scene.world, b);
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, a) && !rigid_body::is_sleeping(*scene.world, b));
    CHECK(ctx, joint.set_index == solver_set::AWAKE && sets.sets[solver_set::AWAKE].joints.length == 2);

    // a joint made to a sleeping body wakes it
    rigid_body::sleep(*scene.world, c);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, c));
    point_constraint::create(*scene.world, a, c, {});
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, c));
    CHECK(ctx, sets.sets[solver_set::AWAKE].islands.length == 1);
    release_constraint_scene(scene);
}

void test_constraints_island_solve(TestCtx &ctx) {
    // a chain of three balls hung from a static pivot by point constraints, solved through the island loops
    ConstraintScene scene = make_constraint_scene();
    BodyId pivot = add_body(scene, MotionType::STATIC, {0.0f, 10.0f, 0.0f});
    BodyId links[3];
    BodyId previous = pivot;
    for (uint32_t i = 0; i < 3; i++) {
        links[i] = add_body(scene, MotionType::DYNAMIC, {(float)i + 1.0f, 10.0f, 0.0f});
        const Vec3f joint = vec3f::make((float)i + 0.5f, 10.0f, 0.0f);
        scene.ids.push(point_constraint::create(*scene.world, previous, links[i], {.point_a = joint, .point_b = joint}));
        previous = links[i];
    }
    constraints::sort_constraint_ids(scene.world->constraints, scene.ids);

    const float dt = 1.0f / 60.0f;
    float lowest = 10.0f;
    for (int i = 0; i < 60; i++) {
        step_constraint_scene(scene, dt, vec3f::make(0.0f, -9.81f, 0.0f));
        lowest = scalar::min(lowest, vec3f::y(rigid_body::get_center_of_mass_position(*scene.world, links[2])));
    }

    // every joint holds and the chain has fallen from horizontal
    float worst = 0.0f;
    for (uint32_t i = 0; i < 3; i++) {
        const PointConstraint *joint = point_constraint::get(*scene.world, scene.ids[i]);
        BodyId body_a = scene.world->bodies.pool[joint->base.body_index_a]->id;
        BodyId body_b = scene.world->bodies.pool[joint->base.body_index_b]->id;
        worst = scalar::max(worst, vec3f::distance(world_point(scene, body_a, joint->local_space_position1),
                                                   world_point(scene, body_b, joint->local_space_position2)));
    }
    CHECK(ctx, worst < 2e-2f);
    CHECK(ctx, lowest < 8.0f);
    release_constraint_scene(scene);
}
