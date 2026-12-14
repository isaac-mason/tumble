#include "physics/validate_islands.h"
#include "tumble/physics/islands.h"

#include "contact_test_scene.h"
#include "test_math.h"
#include "tumble/physics/constraints/point_constraint.h"


namespace {

BodyId add_sphere(ContactScene &scene, MotionType motion_type, const Float3 &position) {
    return add_contact_body(scene, sphere::create({.radius = 0.5f}), motion_type, position);
}

RigidBody &record_of(ContactScene &scene, BodyId body_id) { return *bodies::get(scene.world->bodies, body_id); }

const Island &island_of(ContactScene &scene, BodyId body_id) { return scene.world->islands.list[record_of(scene, body_id).island.island]; }

bool same_island(ContactScene &scene, BodyId a, BodyId b) {
    return record_of(scene, a).island.island != islands::NONE && record_of(scene, a).island.island == record_of(scene, b).island.island;
}

uint32_t awake_island_count(ContactScene &scene) { return scene.world->bodies.sets.sets[solver_set::AWAKE].islands.length; }

/** a contact between the bodies, linked as if it made constraints; its index */
int32_t touch(ContactScene &scene, BodyId a, BodyId b) {
    const int32_t index = contacts::create_contact(scene.world->contacts, record_of(scene, a), record_of(scene, b));
    islands::link_contact(*scene.world, index);
    return index;
}

void untouch(ContactScene &scene, int32_t contact_index) { islands::unlink_contact(scene.world->islands, scene.world->contacts, contact_index); }

/** the bodies of the body's island, in list order */
uint32_t listed_bodies(ContactScene &scene, BodyId body_id, uint32_t (&out)[8]) {
    uint32_t count = 0;
    for (uint32_t id = island_of(scene, body_id).bodies.head; id != islands::NONE; id = scene.world->bodies.pool[id]->island.next) out[count++] = id;
    return count;
}

}  // namespace

void test_islands_each_dynamic_body_has_one_and_others_none(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BodyId ground = add_sphere(scene, MotionType::STATIC, {0.0f, -5.0f, 0.0f});
    BodyId kinematic = add_sphere(scene, MotionType::KINEMATIC, {0.0f, 5.0f, 0.0f});
    BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_sphere(scene, MotionType::DYNAMIC, {5.0f, 0.0f, 0.0f});

    CHECK(ctx, record_of(scene, ground).island.island == islands::NONE && record_of(scene, kinematic).island.island == islands::NONE);
    CHECK(ctx, record_of(scene, a).island.island != islands::NONE && !same_island(scene, a, b));
    CHECK(ctx, awake_island_count(scene) == 2);
    CHECK(ctx, island_of(scene, a).bodies.count == 1 && island_of(scene, a).set_index == solver_set::AWAKE);
    release_contact_scene(scene);
}

void test_islands_touching_contacts_merge_and_list_in_order(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_sphere(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    BodyId c = add_sphere(scene, MotionType::DYNAMIC, {2.0f, 0.0f, 0.0f});
    BodyId far = add_sphere(scene, MotionType::DYNAMIC, {20.0f, 0.0f, 0.0f});

    const int32_t ab = touch(scene, a, b);
    CHECK(ctx, same_island(scene, a, b) && !same_island(scene, a, c) && awake_island_count(scene) == 3);
    touch(scene, b, c);
    CHECK(ctx, same_island(scene, a, c) && !same_island(scene, a, far) && awake_island_count(scene) == 2);
    CHECK(ctx, island_of(scene, a).bodies.count == 3 && island_of(scene, a).contacts.count == 2);

    // the smaller island joined the bigger, so a and b keep their places and c comes last
    uint32_t order[8];
    CHECK(ctx, listed_bodies(scene, a, order) == 3);
    CHECK(ctx, order[0] == record_of(scene, a).index && order[1] == record_of(scene, b).index && order[2] == record_of(scene, c).index);

    // a contact leaving counts against the island and is no longer in it
    untouch(scene, ab);
    CHECK(ctx, island_of(scene, a).constraint_remove_count == 1 && island_of(scene, a).contacts.count == 1);
    CHECK(ctx, scene.world->contacts.contact_islands[(uint32_t)ab].island == islands::NONE);
    untouch(scene, ab);
    CHECK(ctx, island_of(scene, a).constraint_remove_count == 1);
    release_contact_scene(scene);
}

void test_islands_forced_sleep_splits_an_island_that_came_apart(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_sphere(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    BodyId c = add_sphere(scene, MotionType::DYNAMIC, {2.0f, 0.0f, 0.0f});
    BodyId d = add_sphere(scene, MotionType::DYNAMIC, {3.0f, 0.0f, 0.0f});
    touch(scene, a, b);
    const int32_t bc = touch(scene, b, c);
    const int32_t cd = touch(scene, c, d);
    CHECK(ctx, awake_island_count(scene) == 1);

    untouch(scene, bc);
    CHECK(ctx, same_island(scene, a, d));

    // sleeping a splits {a, b} from {c, d} first, and only a's half sleeps
    rigid_body::sleep(*scene.world, a);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, a) && rigid_body::is_sleeping(*scene.world, b));
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, c) && !rigid_body::is_sleeping(*scene.world, d));
    CHECK(ctx, same_island(scene, c, d) && !same_island(scene, a, c));
    CHECK(ctx, island_of(scene, a).bodies.count == 2 && island_of(scene, a).contacts.count == 1 && island_of(scene, a).constraint_remove_count == 0);
    CHECK(ctx, island_of(scene, c).bodies.count == 2 && island_of(scene, c).contacts.count == 1 && island_of(scene, c).set_index == solver_set::AWAKE);
    CHECK(ctx, scene.world->contacts.contact_islands[(uint32_t)cd].island == record_of(scene, c).island.island);
    CHECK(ctx, record_of(scene, a).set_index == record_of(scene, b).set_index && record_of(scene, a).set_index >= solver_set::FIRST_SLEEPING);
    CHECK(ctx, scene.world->bodies.sets.sets[record_of(scene, a).set_index].island == record_of(scene, a).island.island);
    release_contact_scene(scene);
}

void test_islands_removal_without_a_split_leaves_the_island_whole(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_sphere(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    BodyId c = add_sphere(scene, MotionType::DYNAMIC, {2.0f, 0.0f, 0.0f});
    const int32_t ab = touch(scene, a, b);
    touch(scene, b, c);
    touch(scene, a, c);

    // a triangle still holds together without one side
    untouch(scene, ab);
    rigid_body::sleep(*scene.world, a);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, a) && rigid_body::is_sleeping(*scene.world, b) && rigid_body::is_sleeping(*scene.world, c));
    CHECK(ctx, island_of(scene, a).bodies.count == 3 && island_of(scene, a).constraint_remove_count == 0);
    release_contact_scene(scene);
}

void test_islands_wake_moves_the_whole_set_back(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_sphere(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    BodyId other = add_sphere(scene, MotionType::DYNAMIC, {9.0f, 0.0f, 0.0f});
    touch(scene, a, b);

    rigid_body::sleep(*scene.world, a);
    const uint32_t set_index = record_of(scene, a).set_index;
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, b) && awake_island_count(scene) == 1);
    CHECK(ctx, scene.world->bodies.sets.sets[set_index].sims.length == 2);

    rigid_body::wake(*scene.world, b);
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, a) && !rigid_body::is_sleeping(*scene.world, b));
    CHECK(ctx, same_island(scene, a, b) && island_of(scene, a).set_index == solver_set::AWAKE && awake_island_count(scene) == 2);
    CHECK(ctx, scene.world->bodies.sets.sets[set_index].sims.length == 0 && scene.world->bodies.sets.free_sets.length == 1);
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, other));
    release_contact_scene(scene);
}

void test_islands_joint_links_islands_and_goes_with_the_dynamic_body(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_sphere(scene, MotionType::DYNAMIC, {5.0f, 0.0f, 0.0f});
    BodyId anchor = add_sphere(scene, MotionType::STATIC, {0.0f, 10.0f, 0.0f});
    BodyId kinematic = add_sphere(scene, MotionType::KINEMATIC, {9.0f, 0.0f, 0.0f});
    CHECK(ctx, awake_island_count(scene) == 2);

    const ConstraintId joint = point_constraint::create(*scene.world, a, b, {});
    CHECK(ctx, same_island(scene, a, b) && awake_island_count(scene) == 1);
    CHECK(ctx, island_of(scene, a).joints.count == 1 && island_of(scene, a).joints.head == joint);

    // a joint to a static or kinematic body joins the dynamic body's island and links nothing else in
    point_constraint::create(*scene.world, anchor, b, {});
    point_constraint::create(*scene.world, b, kinematic, {});
    CHECK(ctx, awake_island_count(scene) == 1 && island_of(scene, a).bodies.count == 2 && island_of(scene, a).joints.count == 3);
    CHECK(ctx, record_of(scene, anchor).island.island == islands::NONE && record_of(scene, kinematic).island.island == islands::NONE);
    CHECK(ctx, scene.world->bodies.sets.sets[solver_set::AWAKE].joints.length == 3);

    // a disabled joint is in no island, and joins its bodies again when enabled
    CHECK(ctx, constraints::set_enabled(*scene.world, joint, false));
    CHECK(ctx, island_of(scene, a).joints.count == 2 && island_of(scene, a).constraint_remove_count == 1);
    CHECK(ctx, constraints::set_enabled(*scene.world, joint, true) && island_of(scene, a).joints.count == 3);

    // a joint between bodies none of which is dynamic is in no island or set
    const ConstraintId inert = point_constraint::create(*scene.world, anchor, kinematic, {});
    CHECK(ctx, constraints::get(scene.world->constraints, inert)->island.island == islands::NONE);
    CHECK(ctx, constraints::get(scene.world->constraints, inert)->set_index == solver_set::NONE);

    // removing the joint counts as a removal, and removing the body takes its joints out of the island
    constraints::remove(*scene.world, joint);
    CHECK(ctx, island_of(scene, a).joints.count == 2 && island_of(scene, a).constraint_remove_count == 2);
    rigid_body::remove(*scene.world, b);
    CHECK(ctx, island_of(scene, a).bodies.count == 1 && island_of(scene, a).joints.count == 0);
    release_contact_scene(scene);
}

void test_islands_a_joint_with_a_kinematic_body_keeps_its_island_awake(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId kinematic = add_sphere(scene, MotionType::KINEMATIC, {1.0f, 0.0f, 0.0f});
    point_constraint::create(*scene.world, a, kinematic, {});
    rigid_body::sleep(*scene.world, a);
    CHECK(ctx, !rigid_body::is_sleeping(*scene.world, a));
    release_contact_scene(scene);
}

void test_islands_removed_islands_are_reused(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_sphere(scene, MotionType::DYNAMIC, {5.0f, 0.0f, 0.0f});
    const uint32_t id_a = record_of(scene, a).island.island;
    rigid_body::remove(*scene.world, a);
    CHECK(ctx, awake_island_count(scene) == 1 && scene.world->islands.free_ids.length == 1);
    BodyId c = add_sphere(scene, MotionType::DYNAMIC, {9.0f, 0.0f, 0.0f});
    CHECK(ctx, record_of(scene, c).island.island == id_a && awake_island_count(scene) == 2 && scene.world->islands.free_ids.length == 0);
    CHECK(ctx, record_of(scene, b).island.island != record_of(scene, c).island.island);
    release_contact_scene(scene);
}

void test_islands_motion_type_change_leaves_and_joins_islands(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_sphere(scene, MotionType::DYNAMIC, {1.0f, 0.0f, 0.0f});
    BodyId c = add_sphere(scene, MotionType::DYNAMIC, {2.0f, 0.0f, 0.0f});
    point_constraint::create(*scene.world, a, b, {});
    point_constraint::create(*scene.world, b, c, {});
    CHECK(ctx, awake_island_count(scene) == 1);

    // a middle body going static takes no island and splits the two it joined when the island next sleeps
    rigid_body::set_motion_type(*scene.world, b, MotionType::STATIC, false);
    CHECK(ctx, record_of(scene, b).island.island == islands::NONE && island_of(scene, a).bodies.count == 2);
    CHECK(ctx, scene.world->bodies.sets.sets[solver_set::AWAKE].joints.length == 2);
    rigid_body::sleep(*scene.world, a);
    CHECK(ctx, rigid_body::is_sleeping(*scene.world, a) && !rigid_body::is_sleeping(*scene.world, c));
    CHECK(ctx, !same_island(scene, a, c) && island_of(scene, a).joints.count == 1 && island_of(scene, c).joints.count == 1);

    // and going dynamic again takes an island that its joints join
    rigid_body::set_motion_type(*scene.world, b, MotionType::DYNAMIC, true);
    CHECK(ctx, same_island(scene, a, b) && same_island(scene, b, c) && awake_island_count(scene) == 1);
    CHECK(ctx, island_of(scene, a).bodies.count == 3 && island_of(scene, a).joints.count == 2);
    release_contact_scene(scene);
}

void test_islands_disabled_joint_stays_unlinked_across_motion_type_changes(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    World &world = *scene.world;
    BodyId body = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId anchor = add_sphere(scene, MotionType::DYNAMIC, {2.0f, 0.0f, 0.0f});
    const ConstraintId id = point_constraint::create(world, body, anchor, {});
    CHECK(ctx, constraints::set_enabled(world, id, false));
    const ConstraintBase &joint = *constraints::get(world.constraints, id);

    rigid_body::set_motion_type(world, anchor, MotionType::STATIC, false);
    CHECK(ctx, joint.island.island == islands::NONE && joint.set_index == solver_set::NONE);
    rigid_body::sleep(world, body);
    rigid_body::set_motion_type(world, anchor, MotionType::DYNAMIC, true);
    CHECK(ctx, !same_island(scene, body, anchor) && rigid_body::is_sleeping(world, body));
    rigid_body::set_motion_type(world, anchor, MotionType::KINEMATIC, false);
    rigid_body::wake(world, body);
    rigid_body::sleep(world, body);
    CHECK(ctx, rigid_body::is_sleeping(world, body) && island_of(scene, body).joints.count == 0);
    rigid_body::set_linear_velocity(world, anchor, vec3f::make(3.0f, 0.0f, 0.0f));
    step_world(world);
    CHECK(ctx, vec3f::x(rigid_body::get_position(world, anchor)) > 2.0f);
    CHECK(ctx, vec3f::x(rigid_body::get_position(world, body)) == 0.0f && rigid_body::is_sleeping(world, body));

    CHECK(ctx, constraints::set_enabled(world, id, true));
    CHECK(ctx, joint.set_index == solver_set::AWAKE && island_of(scene, body).joints.head == id);
    step_world(world);
    CHECK(ctx, vec3f::x(rigid_body::get_position(world, body)) > 0.0f);
    CHECK(ctx, islands::validate(world));
    release_contact_scene(scene);
}

void test_islands_sleeping_joint_follows_static_anchor_becoming_kinematic(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    World &world = *scene.world;
    BodyId anchor = add_sphere(scene, MotionType::STATIC, {2.0f, 0.0f, 0.0f});
    BodyId body = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    const ConstraintId id = point_constraint::create(world, anchor, body, {});
    const ConstraintBase &joint = *constraints::get(world.constraints, id);
    rigid_body::sleep(world, body);
    CHECK(ctx, rigid_body::is_sleeping(world, body) && joint.set_index == record_of(scene, body).set_index);

    rigid_body::set_motion_type(world, anchor, MotionType::KINEMATIC, false);
    CHECK(ctx, rigid_body::is_active(world, body) && joint.set_index == solver_set::AWAKE);
    CHECK(ctx, joint.island.island == record_of(scene, body).island.island && island_of(scene, body).joints.count == 1);
    rigid_body::set_linear_velocity(world, anchor, vec3f::make(3.0f, 0.0f, 0.0f));
    for (int i = 0; i < 10; i++) step_world(world);
    CHECK(ctx, vec3f::x(rigid_body::get_position(world, body)) > 0.45f);

    rigid_body::set_motion_type(world, anchor, MotionType::STATIC, false);
    rigid_body::sleep(world, body);
    CHECK(ctx, rigid_body::is_sleeping(world, body) && joint.set_index == record_of(scene, body).set_index);
    CHECK(ctx, islands::validate(world));
    release_contact_scene(scene);
}

void test_islands_sleeping_singleton_clears_pending_split(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    World &world = *scene.world;
    world.settings.gravity = vec3f::zero();
    BodyId body = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId anchor = add_sphere(scene, MotionType::STATIC, {2.0f, 0.0f, 0.0f});
    const ConstraintId id = point_constraint::create(world, body, anchor, {});
    CHECK(ctx, constraints::remove(world, id));
    bodies::sim(world.bodies, record_of(scene, body)).motion.sleep_test_timer = world.settings.sleeping.time_before_sleep;
    step_world(world);
    CHECK(ctx, rigid_body::is_sleeping(world, body));
    CHECK(ctx, !world.islands.split_pending);
    CHECK(ctx, island_of(scene, body).constraint_remove_count == 0);
    release_contact_scene(scene);
}

void test_islands_merge_preserves_removals_when_the_old_id_is_reused(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    World &world = *scene.world;
    world.settings.gravity = vec3f::zero();
    BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0.0f, 0.0f, 0.0f});
    BodyId b = add_sphere(scene, MotionType::DYNAMIC, {2.0f, 0.0f, 0.0f});
    BodyId c = add_sphere(scene, MotionType::DYNAMIC, {4.0f, 0.0f, 0.0f});
    BodyId d = add_sphere(scene, MotionType::DYNAMIC, {6.0f, 0.0f, 0.0f});
    untouch(scene, touch(scene, a, b));
    point_constraint::create(world, c, d, {});
    const uint32_t old_id = record_of(scene, a).island.island;
    point_constraint::create(world, c, b, {});
    CHECK(ctx, record_of(scene, a).island.island != old_id && same_island(scene, a, c));
    BodyId other = add_sphere(scene, MotionType::DYNAMIC, {8.0f, 0.0f, 0.0f});
    CHECK(ctx, record_of(scene, other).island.island == old_id);
    step_world(world);
    CHECK(ctx, same_island(scene, a, b) && island_of(scene, a).constraint_remove_count > 0);
    bodies::sim(world.bodies, record_of(scene, a)).motion.sleep_test_timer = world.settings.sleeping.time_before_sleep;
    step_world(world);
    CHECK(ctx, !same_island(scene, a, b) && same_island(scene, b, d));
    CHECK(ctx, island_of(scene, other).bodies.count == 1 && islands::validate(world));
    release_contact_scene(scene);
}

void test_islands_wake_schedules_a_split_after_a_sleeping_joint_is_disabled(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    World &world = *scene.world;
    BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0, 0, 0});
    BodyId b = add_sphere(scene, MotionType::DYNAMIC, {2, 0, 0});
    BodyId c = add_sphere(scene, MotionType::DYNAMIC, {4, 0, 0});
    const ConstraintId joint = point_constraint::create(world, a, b, {});
    rigid_body::sleep(world, a);
    CHECK(ctx, constraints::set_enabled(world, joint, false));
    step_world(world);
    CHECK(ctx, same_island(scene, a, b) && rigid_body::is_sleeping(world, b) && rigid_body::is_active(world, c));
    world.settings.gravity = vec3f::zero();
    rigid_body::wake(world, b);
    step_world(world);
    CHECK(ctx, same_island(scene, a, b) && island_of(scene, a).constraint_remove_count > 0);
    bodies::sim(world.bodies, record_of(scene, a)).motion.sleep_test_timer = world.settings.sleeping.time_before_sleep;
    step_world(world);
    CHECK(ctx, !same_island(scene, a, b) && rigid_body::is_sleeping(world, a) && rigid_body::is_active(world, b));
    CHECK(ctx, awake_island_count(scene) == 2 && islands::validate(world));
    release_contact_scene(scene);
}

void test_graph_contacts_and_joints_share_colours_across_set_changes(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    World &world = *scene.world;
    const BodyId ground = add_sphere(scene, MotionType::STATIC, {0, -4, 0});
    const BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0, 0, 0});
    const BodyId b = add_sphere(scene, MotionType::DYNAMIC, {2, 0, 0});
    const BodyId c = add_sphere(scene, MotionType::DYNAMIC, {4, 0, 0});
    const BodyId d = add_sphere(scene, MotionType::DYNAMIC, {6, 0, 0});
    const uint32_t ag = touch(scene, a, ground);
    const uint32_t cg = touch(scene, c, ground);
    const uint32_t ab = touch(scene, a, b);
    const ConstraintId ac = point_constraint::create(world, a, c, {});
    const ConstraintId bg = point_constraint::create(world, b, ground, {});
    const ConstraintId dg = point_constraint::create(world, d, ground, {});
    const auto &graph = world.islands.graph;
    const auto &contacts = world.contacts.contacts;
    const auto &top = graph.colours[constraint_graph::OVERFLOW_COLOUR - 1];
    CHECK(ctx, top.contacts.length == 2 && top.joints.length == 2);
    CHECK(ctx, contacts[ab].colour == 0 && constraints::get(world.constraints, ac)->colour == 1);
    untouch(scene, ag);
    CHECK(ctx, top.contacts.length == 1 && top.contacts[0] == cg && contacts[cg].graph_index == 0);
    constraints::set_enabled(world, bg, false);
    CHECK(ctx, top.joints.length == 1 && top.joints[0] == dg && constraints::get(world.constraints, dg)->graph_index == 0);
    constraints::set_enabled(world, bg, true);
    rigid_body::sleep(world, b);
    CHECK(ctx, top.contacts.length == 0 && top.joints.length == 1 && contacts[cg].colour == contacts::NO_COLOUR);
    CHECK(ctx, graph.body_colours[record_of(scene, a).index] == 0 && graph.body_colours[record_of(scene, b).index] == 0);
    rigid_body::wake(world, a);
    CHECK(ctx, top.contacts.length == 1 && top.joints.length == 2 && contacts[cg].colour == constraint_graph::OVERFLOW_COLOUR - 1);
    CHECK(ctx, contacts[ab].colour != constraints::get(world.constraints, ac)->colour);
    rigid_body::set_motion_type(world, ground, MotionType::DYNAMIC, true);
    CHECK(ctx, top.contacts.length == 0 && top.joints.length == 0 && !contacts[cg].touching);
    release_contact_scene(scene);
}

void test_graph_overflow_persists_until_the_constraint_leaves(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    World &world = *scene.world;
    const BodyId hub = add_sphere(scene, MotionType::DYNAMIC, {0, 0, 0});
    uint32_t ids[constraint_graph::DYNAMIC_COUNT + 1];
    for (uint32_t i = 0; i <= constraint_graph::DYNAMIC_COUNT; i++) {
        ids[i] = touch(scene, hub, add_sphere(scene, MotionType::DYNAMIC, {2.0f + 2.0f * i, 0, 0}));
        CHECK(ctx, world.contacts.contacts[ids[i]].colour == (i < constraint_graph::DYNAMIC_COUNT ? i : constraint_graph::OVERFLOW_COLOUR));
    }
    const auto &overflow = world.islands.graph.colours[constraint_graph::OVERFLOW_COLOUR].contacts;
    untouch(scene, ids[0]);
    CHECK(ctx, overflow.length == 1 && overflow[0] == ids[constraint_graph::DYNAMIC_COUNT]);
    islands::link_contact(world, ids[0]);
    CHECK(ctx, world.contacts.contacts[ids[0]].colour == 0);
    rigid_body::remove(world, hub);
    CHECK(ctx, overflow.length == 0);
    for (const auto &colour : world.islands.graph.colours) CHECK(ctx, colour.contacts.length == 0);
    release_contact_scene(scene);
}

void test_graph_begins_reuse_colours_released_in_the_same_step(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    World &world = *scene.world;
    const BodyId a = add_sphere(scene, MotionType::DYNAMIC, {0, 0, 0});
    const BodyId b = add_sphere(scene, MotionType::DYNAMIC, {2, 0, 0});
    const BodyId c = add_sphere(scene, MotionType::DYNAMIC, {4, 0, 0});
    const BodyId d = add_sphere(scene, MotionType::DYNAMIC, {6, 0, 0});
    const uint32_t ab = contacts::create_contact(world.contacts, record_of(scene, a), record_of(scene, b));
    const uint32_t ac = contacts::create_contact(world.contacts, record_of(scene, a), record_of(scene, c));
    const uint32_t ad = touch(scene, a, d);
    world.pairs.awake_words.push(0);
    world.pairs.changes.resize(1);
    world.pairs.changes[0].started = (1u << ab) | (1u << ac);
    world.pairs.changes[0].stopped = 1u << ad;
    pairs::apply_contact_changes(world);
    CHECK(ctx, world.contacts.contacts[ad].colour == contacts::NO_COLOUR);
    CHECK(ctx, world.contacts.contacts[ab].colour == 0 && world.contacts.contacts[ac].colour == 1);
    release_contact_scene(scene);
}

void test_graph_wake_restores_island_contacts_before_joints_after_split(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    World &world = *scene.world;
    const BodyId floor = add_sphere(scene, MotionType::STATIC, {0, -1, 0});
    const BodyId box = add_sphere(scene, MotionType::DYNAMIC, {0, 0, 0});
    const BodyId wall = add_sphere(scene, MotionType::STATIC, {-1, 0, 0});
    const BodyId other = add_sphere(scene, MotionType::DYNAMIC, {1, 0, 0});
    const BodyId anchor = add_sphere(scene, MotionType::STATIC, {0, 1, 0});
    const uint32_t floor_contact = touch(scene, floor, box);
    const uint32_t wall_contact = touch(scene, box, wall);
    const uint32_t bridge = touch(scene, box, other);
    const ConstraintId joint = point_constraint::create(world, box, anchor, {});
    const auto &contacts = world.contacts.contacts;
    const uint32_t top = constraint_graph::OVERFLOW_COLOUR - 1;
    CHECK(ctx, contacts[floor_contact].colour == top && contacts[wall_contact].colour == top - 1);
    untouch(scene, bridge);
    rigid_body::sleep(world, box);
    CHECK(ctx, rigid_body::is_sleeping(world, box) && !rigid_body::is_sleeping(world, other));
    CHECK(ctx, island_of(scene, box).contacts.count == 2 && island_of(scene, other).contacts.count == 0);
    CHECK(ctx, contacts[floor_contact].colour == contacts::NO_COLOUR && contacts[wall_contact].colour == contacts::NO_COLOUR);
    CHECK(ctx, islands::validate(world));
    rigid_body::wake(world, box);
    CHECK(ctx, contacts[floor_contact].colour == top && contacts[wall_contact].colour == top - 1);
    CHECK(ctx, constraints::get(world.constraints, joint)->colour == top - 2);
    untouch(scene, floor_contact);
    CHECK(ctx, island_of(scene, box).constraint_remove_count == 0);
    CHECK(ctx, islands::validate(world));
    release_contact_scene(scene);
}

void test_graph_joint_pool_growth_swap_removal_and_sleep(TestCtx &ctx) {
    ContactScene scene = make_contact_scene();
    World &world = *scene.world;
    world.settings.gravity = vec3f::zero();
    const BodyId ground = add_sphere(scene, MotionType::STATIC, {0, -4, 0});
    const auto add_joint = [&](BodyId body) {
        const Vec3f point = rigid_body::get_center_of_mass_position(world, body);
        return point_constraint::create(world, body, ground, {.point_a = point, .point_b = point});
    };
    const BodyId first = add_sphere(scene, MotionType::DYNAMIC, {0, 0, 0});
    const ConstraintId keep = add_joint(first);
    const ConstraintId remove = add_joint(add_sphere(scene, MotionType::DYNAMIC, {2, 0, 0}));
    step_world(world);
    const auto &pool = world.constraints.pools[(uint32_t)ConstraintType::POINT];
    const uint32_t capacity = pool.storage.capacity;
    for (uint32_t i = 0; i < 32; i++) add_joint(add_sphere(scene, MotionType::DYNAMIC, {4.0f + 2.0f * i, 0, 0}));
    CHECK(ctx, pool.storage.capacity > capacity);
    const BodyId last = add_sphere(scene, MotionType::DYNAMIC, {70, 0, 0});
    const ConstraintId moved = add_joint(last);
    const auto &joints = world.islands.graph.colours[constraints::get(world.constraints, keep)->colour].joints;
    CHECK(ctx, constraints::remove(world, remove));
    CHECK(ctx, joints[1] == moved && constraints::get(world.constraints, moved)->graph_index == 1);
    rigid_body::sleep(world, last);
    CHECK(ctx, rigid_body::is_sleeping(world, last) && constraints::get(world.constraints, moved)->colour == ~0u);
    rigid_body::set_linear_velocity(world, first, vec3f::make(2, 0, 0));
    step_world(world);
    CHECK(ctx, vec3f::length(point_constraint::get_linear_impulse(*point_constraint::get(world, keep))) > 0.0f);
    rigid_body::wake(world, last);
    rigid_body::set_linear_velocity(world, last, vec3f::make(2, 0, 0));
    step_world(world);
    CHECK(ctx, joints[constraints::get(world.constraints, moved)->graph_index] == moved);
    CHECK(ctx, vec3f::length(point_constraint::get_linear_impulse(*point_constraint::get(world, moved))) > 0.0f);
    CHECK(ctx, islands::validate(world));
    release_contact_scene(scene);
}
