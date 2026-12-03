#include "tumble/physics/constraints/cone_constraint.h"
#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/constraints/distance_constraint.h"
#include "tumble/physics/constraints/fixed_constraint.h"
#include "tumble/physics/constraints/hinge_constraint.h"
#include "tumble/physics/constraints/point_constraint.h"
#include "tumble/physics/constraints/six_dof_constraint.h"
#include "tumble/physics/constraints/slider_constraint.h"
#include "tumble/physics/constraints/swing_twist_constraint.h"
#include "physics/world_test_scene.h"
#include "test.h"

template <typename Settings>
static Settings joint_settings(bool collide_connected) {
    Settings settings;
    settings.collide_connected = collide_connected;
    return settings;
}

static ConstraintId create_joint(World &world, ConstraintType type, BodyId a, BodyId b, bool collide_connected) {
    switch (type) {
        case ConstraintType::POINT:
            return point_constraint::create(world, a, b, joint_settings<PointConstraintSettings>(collide_connected));
        case ConstraintType::DISTANCE:
            return distance_constraint::create(world, a, b, joint_settings<DistanceConstraintSettings>(collide_connected));
        case ConstraintType::FIXED:
            return fixed_constraint::create(world, a, b, joint_settings<FixedConstraintSettings>(collide_connected));
        case ConstraintType::CONE:
            return cone_constraint::create(world, a, b, joint_settings<ConeConstraintSettings>(collide_connected));
        case ConstraintType::HINGE:
            return hinge_constraint::create(world, a, b, joint_settings<HingeConstraintSettings>(collide_connected));
        case ConstraintType::SLIDER:
            return slider_constraint::create(world, a, b, joint_settings<SliderConstraintSettings>(collide_connected));
        case ConstraintType::SWING_TWIST:
            return swing_twist_constraint::create(world, a, b, joint_settings<SwingTwistConstraintSettings>(collide_connected));
        case ConstraintType::SIX_DOF:
            return six_dof_constraint::create(world, a, b, joint_settings<SixDOFConstraintSettings>(collide_connected));
        default:
            return constraint_id::INVALID_CONSTRAINT_ID;
    }
}

static const ConstraintType JOINT_TYPES[] = {ConstraintType::POINT, ConstraintType::DISTANCE, ConstraintType::HINGE,
                                             ConstraintType::SLIDER, ConstraintType::FIXED, ConstraintType::CONE,
                                             ConstraintType::SWING_TWIST, ConstraintType::SIX_DOF};

static void no_gravity(WorldSettings &settings) {
    settings.gravity = vec3f::zero();
    settings.sleeping.allow_sleeping = false;
}

struct OverlappingPair {
    WorldScene scene;
    BodyId a;
    BodyId b;
};

static OverlappingPair make_overlapping_pair(TestCtx &ctx) {
    OverlappingPair pair;
    pair.scene = make_world_scene(ctx, no_gravity);
    pair.a = add_body(pair.scene, sphere::create({.radius = 0.5f}), MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    pair.b = add_body(pair.scene, sphere::create({.radius = 0.5f}), MotionType::DYNAMIC, {0.8f, 0.0f, 0.0f});
    return pair;
}

static bool paired(const World &world, BodyId a, BodyId b) {
    return contacts::find_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b)) != contacts::INVALID_CONTACT_KEY;
}

void test_collide_connected_is_off_by_default_for_every_joint_type(TestCtx &ctx) {
    CHECK(ctx, !PointConstraintSettings{}.collide_connected && !DistanceConstraintSettings{}.collide_connected &&
                   !FixedConstraintSettings{}.collide_connected && !ConeConstraintSettings{}.collide_connected &&
                   !HingeConstraintSettings{}.collide_connected && !SliderConstraintSettings{}.collide_connected &&
                   !SwingTwistConstraintSettings{}.collide_connected && !SixDOFConstraintSettings{}.collide_connected);
    for (const ConstraintType type : JOINT_TYPES) {
        OverlappingPair pair = make_overlapping_pair(ctx);
        World &world = *pair.scene.world;
        const ConstraintId joint = create_joint(world, type, pair.a, pair.b, false);
        CHECK(ctx, joint != constraint_id::INVALID_CONSTRAINT_ID && !constraints::get_collide_connected(world.constraints, joint));
        for (uint32_t i = 0; i < 3; i++) step_world(world);
        CHECK(ctx, !paired(world, pair.a, pair.b));
        CHECK(ctx, body_contact_count(world, pair.a) == 0 && body_contact_count(world, pair.b) == 0);
        release_world_scene(pair.scene);
    }
}

void test_collide_connected_pairs_the_joined_bodies(TestCtx &ctx) {
    for (const ConstraintType type : JOINT_TYPES) {
        OverlappingPair pair = make_overlapping_pair(ctx);
        World &world = *pair.scene.world;
        const ConstraintId joint = create_joint(world, type, pair.a, pair.b, true);
        CHECK(ctx, constraints::get_collide_connected(world.constraints, joint));
        step_world(world);
        CHECK(ctx, paired(world, pair.a, pair.b) && pair_contact_count(world, pair.a, pair.b) > 0);
        release_world_scene(pair.scene);
    }
}

void test_collide_connected_off_drops_the_existing_pair_and_contacts(TestCtx &ctx) {
    OverlappingPair pair = make_overlapping_pair(ctx);
    World &world = *pair.scene.world;
    step_world(world);
    CHECK(ctx, pair_contact_count(world, pair.a, pair.b) > 0);
    hinge_constraint::create(world, pair.a, pair.b, {});
    CHECK(ctx, !paired(world, pair.a, pair.b) && body_contact_count(world, pair.a) == 0);
    step_world(world);
    CHECK(ctx, !paired(world, pair.a, pair.b));

    // one that lets them collide keeps the pair
    OverlappingPair kept = make_overlapping_pair(ctx);
    step_world(*kept.scene.world);
    hinge_constraint::create(*kept.scene.world, kept.a, kept.b, joint_settings<HingeConstraintSettings>(true));
    CHECK(ctx, paired(*kept.scene.world, kept.a, kept.b) && pair_contact_count(*kept.scene.world, kept.a, kept.b) > 0);
    release_world_scene(kept.scene);
    release_world_scene(pair.scene);
}

void test_collide_connected_pair_returns_when_the_joint_is_removed(TestCtx &ctx) {
    OverlappingPair pair = make_overlapping_pair(ctx);
    World &world = *pair.scene.world;
    const ConstraintId joint = point_constraint::create(world, pair.a, pair.b, {});
    for (uint32_t i = 0; i < 3; i++) step_world(world);
    CHECK(ctx, !paired(world, pair.a, pair.b));
    const Vec3f still_a = rigid_body::get_position(world, pair.a);
    CHECK(ctx, constraints::remove(world, joint));
    step_world(world);
    CHECK(ctx, paired(world, pair.a, pair.b) && pair_contact_count(world, pair.a, pair.b) > 0);
    CHECK(ctx, vec3f::squared_distance(still_a, vec3f::zero()) < 1e-6f);
    release_world_scene(pair.scene);
}

void test_collide_connected_set_and_get_on_a_live_joint(TestCtx &ctx) {
    OverlappingPair pair = make_overlapping_pair(ctx);
    World &world = *pair.scene.world;
    const ConstraintId joint = six_dof_constraint::create(world, pair.a, pair.b, {});
    for (uint32_t i = 0; i < 3; i++) step_world(world);
    CHECK(ctx, !paired(world, pair.a, pair.b));

    CHECK(ctx, constraints::set_collide_connected(world, joint, true));
    CHECK(ctx, constraints::get_collide_connected(world.constraints, joint));
    step_world(world);
    CHECK(ctx, paired(world, pair.a, pair.b) && pair_contact_count(world, pair.a, pair.b) > 0);

    CHECK(ctx, constraints::set_collide_connected(world, joint, false));
    CHECK(ctx, !constraints::get_collide_connected(world.constraints, joint));
    CHECK(ctx, !paired(world, pair.a, pair.b));
    step_world(world);
    CHECK(ctx, !paired(world, pair.a, pair.b));

    // an id naming no constraint
    CHECK(ctx, constraints::remove(world, joint));
    CHECK(ctx, !constraints::set_collide_connected(world, joint, true) && !constraints::get_collide_connected(world.constraints, joint));
    release_world_scene(pair.scene);
}

void test_collide_connected_any_joint_off_keeps_the_bodies_apart(TestCtx &ctx) {
    OverlappingPair pair = make_overlapping_pair(ctx);
    World &world = *pair.scene.world;
    const ConstraintId colliding = point_constraint::create(world, pair.a, pair.b, joint_settings<PointConstraintSettings>(true));
    const ConstraintId apart = distance_constraint::create(world, pair.a, pair.b, {});
    step_world(world);
    CHECK(ctx, !paired(world, pair.a, pair.b));

    // a joint to a third body does not keep these two apart
    BodyId c = add_body(pair.scene, sphere::create({.radius = 0.5f}), MotionType::DYNAMIC, {5.0f, 0.0f, 0.0f});
    fixed_constraint::create(world, pair.b, c, {});
    CHECK(ctx, constraints::remove(world, apart));
    step_world(world);
    CHECK(ctx, paired(world, pair.a, pair.b));

    CHECK(ctx, constraints::set_collide_connected(world, colliding, false));
    CHECK(ctx, !paired(world, pair.a, pair.b));
    release_world_scene(pair.scene);
}

void test_collide_connected_off_keeps_a_body_off_a_static_one_it_is_joined_to(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, no_gravity);
    World &world = *scene.world;
    BodyId ground = add_body(scene, box::create({.half_extents = vec3f::make(2.0f, 0.5f, 2.0f)}), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    BodyId ball = add_body(scene, sphere::create({.radius = 0.5f}), MotionType::DYNAMIC, {0.0f, 0.8f, 0.0f});
    const ConstraintId joint = point_constraint::create(world, ground, ball, {});
    step_world(world);
    CHECK(ctx, !paired(world, ground, ball));
    CHECK(ctx, constraints::set_collide_connected(world, joint, true));
    step_world(world);
    CHECK(ctx, paired(world, ground, ball) && pair_contact_count(world, ground, ball) > 0);
    release_world_scene(scene);
}

void test_wake_after_joint_chain_splits(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &s) { s.gravity_enabled = false; });
    World &world = *scene.world;
    Ref<Shape> ball = sphere::create({.radius = 0.25f});
    BodyId a = add_body(scene, ball, MotionType::DYNAMIC, {0,0,0});
    BodyId b = add_body(scene, ball, MotionType::DYNAMIC, {2,0,0});
    BodyId c = add_body(scene, ball, MotionType::DYNAMIC, {4,0,0});
    auto connect = [&](BodyId left, BodyId right) {
        const Vec3f midpoint = vec3f::scale(vec3f::add(rigid_body::get_position(world, left), rigid_body::get_position(world, right)), 0.5f);
        return point_constraint::create(world, left, right, {.point_a = midpoint, .point_b = midpoint});
    };
    connect(a, b);
    const ConstraintId bridge = connect(b, c);
    for (int i = 0; i < 180; ++i) step_world(world);
    CHECK(ctx, rigid_body::is_sleeping(world, a) && rigid_body::is_sleeping(world, b) && rigid_body::is_sleeping(world, c));
    CHECK(ctx, constraints::remove(world, bridge));
    rigid_body::wake(world, a);
    step_world(world);
    // the island wakes whole, the removed joint not yet seen to have split it
    CHECK(ctx, !rigid_body::is_sleeping(world, a) && !rigid_body::is_sleeping(world, b) && !rigid_body::is_sleeping(world, c));
    for (int i = 0; i < 180 && !(rigid_body::is_sleeping(world, a) && rigid_body::is_sleeping(world, c)); ++i) step_world(world);
    CHECK(ctx, rigid_body::is_sleeping(world, a) && rigid_body::is_sleeping(world, b) && rigid_body::is_sleeping(world, c));
    CHECK(ctx, bodies::get(world.bodies, a)->set_index != bodies::get(world.bodies, c)->set_index);
    CHECK(ctx, bodies::get(world.bodies, a)->set_index == bodies::get(world.bodies, b)->set_index);
    release_world_scene(scene);
}
