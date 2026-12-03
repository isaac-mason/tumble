#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/shapes/sphere.h"
#include "world_test_scene.h"

namespace {

struct GroundScene {
    WorldScene scene;
    BodyId ground;
};

GroundScene make_scene(TestCtx &ctx) {
    GroundScene s = {};
    s.scene = make_world_scene(ctx);
    s.ground = add_body(s.scene, box::create({.half_extents = vec3f::make(10.0f, 0.5f, 10.0f)}), MotionType::STATIC, {0.0f, 0.5f, 0.0f});
    return s;
}

BodyId add_box(GroundScene &s, const Float3 &position, bool observes = true) {
    RigidBodySettings settings = body_settings(box::create({.half_extents = vec3f::splat(0.4f)}), s.scene.moving, MotionType::DYNAMIC, position);
    settings.allow_sleeping = false;
    settings.observes_contacts = observes;
    return rigid_body::create(*s.scene.world, settings);
}

void step(GroundScene &s) { world::step(*s.scene.world, WORLD_TEST_DELTA_TIME); }

uint32_t begins(const GroundScene &s) { return world::contact_begin_events(*s.scene.world).length; }

uint32_t ends(const GroundScene &s) { return world::contact_end_events(*s.scene.world).length; }

bool reject_all(EventLog &, const ContactEvent &) { return true; }

}  // namespace

void test_contact_events_a_manifold_begins_once_and_persisting_gives_no_begin(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    const BodyId box = add_box(s, {0.5f, 1.39f, 0.5f});
    step(s);
    CHECK(ctx, begins(s) == 1 && ends(s) == 0);
    const ContactBeginEvent begin = world::contact_begin_events(*s.scene.world)[0];
    CHECK(ctx, (begin.body_id_a == box && begin.body_id_b == s.ground) || (begin.body_id_a == s.ground && begin.body_id_b == box));
    CHECK(ctx, sub_shape::is_empty(begin.sub_shape_id_a) && sub_shape::is_empty(begin.sub_shape_id_b) && begin.contact_index >= 0);
    for (uint32_t n = 0; n < 5; n++) {
        step(s);
        CHECK(ctx, begins(s) == 0 && ends(s) == 0);
    }
    release_world_scene(s.scene);
}

void test_contact_events_a_manifold_ends_when_the_bodies_separate_and_begins_again_on_return(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    World &world = *s.scene.world;
    const BodyId box = add_box(s, {0.5f, 1.39f, 0.5f});
    step(s);
    rigid_body::set_transform(world, box, vec3f::make(0.5f, 20.0f, 0.5f), quatf::identity(), false);
    step(s);
    CHECK(ctx, begins(s) == 0 && ends(s) == 1);
    CHECK(ctx, world::contact_end_events(world)[0].body_id_a == s.ground || world::contact_end_events(world)[0].body_id_b == s.ground);
    step(s);
    CHECK(ctx, begins(s) == 0 && ends(s) == 0);
    rigid_body::set_transform(world, box, vec3f::make(0.5f, 1.39f, 0.5f), quatf::identity(), false);
    step(s);
    CHECK(ctx, begins(s) == 1 && ends(s) == 0);
    release_world_scene(s.scene);
}

void test_contact_events_a_removed_body_ends_its_manifolds_in_the_next_step(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    World &world = *s.scene.world;
    const BodyId box = add_box(s, {0.5f, 1.39f, 0.5f});
    step(s);
    CHECK(ctx, rigid_body::remove(world, box));
    CHECK(ctx, ends(s) == 0);
    step(s);
    CHECK(ctx, ends(s) == 1 && begins(s) == 0);
    const ContactEndEvent end = world::contact_end_events(world)[0];
    CHECK(ctx, end.body_id_a == box || end.body_id_b == box);
    step(s);
    CHECK(ctx, ends(s) == 0);
    release_world_scene(s.scene);
}

void test_contact_events_a_rejected_manifold_has_no_begin_until_kept(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    World &world = *s.scene.world;
    const BodyId box = add_box(s, {0.5f, 1.39f, 0.5f});
    step_events(world).reject_contact = reject_all;
    step(s);
    CHECK(ctx, begins(s) == 0);
    step(s);
    CHECK(ctx, begins(s) == 0);
    step_events(world).reject_contact = nullptr;
    step(s);
    CHECK(ctx, begins(s) == 1);
    rigid_body::set_transform(world, box, vec3f::make(0.5f, 20.0f, 0.5f), quatf::identity(), false);
    step(s);
    CHECK(ctx, ends(s) == 1);
    release_world_scene(s.scene);
}

void test_contact_events_a_rejected_manifold_that_never_began_has_no_end(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    World &world = *s.scene.world;
    const BodyId box = add_box(s, {0.5f, 1.39f, 0.5f});
    step_events(world).reject_contact = reject_all;
    step(s);
    rigid_body::set_transform(world, box, vec3f::make(0.5f, 20.0f, 0.5f), quatf::identity(), false);
    step(s);
    CHECK(ctx, begins(s) == 0 && ends(s) == 0);
    release_world_scene(s.scene);
}

void test_contact_events_compound_sub_shape_pairs_begin_and_end_each(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    World &world = *s.scene.world;
    Ref<Shape> ball = sphere::create({.radius = 0.4f});
    CompoundShapeSettings::Child children[] = {{vec3f::make(-1.0f, 0.0f, 0.0f), quatf::identity(), ball},
                                               {vec3f::make(1.0f, 0.0f, 0.0f), quatf::identity(), ball}};
    RigidBodySettings settings = body_settings(compound::create({.children = children, .num_children = 2}), s.scene.moving, MotionType::DYNAMIC, {0.0f, 1.39f, 0.0f});
    settings.allow_sleeping = false;
    settings.observes_contacts = true;
    const BodyId body = rigid_body::create(world, settings);
    step(s);
    CHECK(ctx, begins(s) == 2);
    if (begins(s) == 2) {
        const ContactBeginEvent first = world::contact_begin_events(world)[0];
        const ContactBeginEvent second = world::contact_begin_events(world)[1];
        const SubShapeId first_part = first.body_id_a == body ? first.sub_shape_id_a : first.sub_shape_id_b;
        const SubShapeId second_part = second.body_id_a == body ? second.sub_shape_id_a : second.sub_shape_id_b;
        CHECK(ctx, first_part != second_part);
    }
    rigid_body::set_transform(world, body, vec3f::make(0.0f, 20.0f, 0.0f), quatf::identity(), false);
    step(s);
    CHECK(ctx, ends(s) == 2 && begins(s) == 0);
    release_world_scene(s.scene);
}

void test_contact_events_none_without_an_observing_body(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    World &world = *s.scene.world;
    const BodyId box = add_box(s, {0.5f, 1.39f, 0.5f}, false);
    step(s);
    CHECK(ctx, begins(s) == 0);
    rigid_body::set_transform(world, box, vec3f::make(0.5f, 20.0f, 0.5f), quatf::identity(), false);
    step(s);
    CHECK(ctx, ends(s) == 0);
    const BodyId other = add_box(s, {0.5f, 1.39f, 0.5f}, false);
    step(s);
    CHECK(ctx, rigid_body::remove(world, other));
    step(s);
    CHECK(ctx, begins(s) == 0 && ends(s) == 0);
    release_world_scene(s.scene);
}

void test_contact_events_either_side_observing_is_enough(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    add_box(s, {0.5f, 1.39f, 0.5f}, false);
    step(s);
    CHECK(ctx, begins(s) == 0);
    add_box(s, {0.5f, 2.18f, 0.5f}, true);
    step(s);
    CHECK(ctx, begins(s) == 1);
    release_world_scene(s.scene);
}

void test_contact_events_sleeping_keeps_the_manifold_so_there_is_no_end_or_begin(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    World &world = *s.scene.world;
    const BodyId box = add_box(s, {0.5f, 1.39f, 0.5f});
    step(s);
    CHECK(ctx, begins(s) == 1);
    rigid_body::sleep(world, box);
    for (uint32_t n = 0; n < 3; n++) {
        step(s);
        CHECK(ctx, begins(s) == 0 && ends(s) == 0 && rigid_body::is_sleeping(world, box));
    }
    BodyContactData data[4];
    CHECK(ctx, rigid_body::get_contact_data(data, 4, world, box) == 1);
    rigid_body::wake(world, box);
    for (uint32_t n = 0; n < 3; n++) {
        step(s);
        CHECK(ctx, begins(s) == 0 && ends(s) == 0);
    }
    release_world_scene(s.scene);
}

void test_contact_events_a_ccd_hit_begins_and_ends_like_any_manifold(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx);
    World &world = *scene.world;
    add_body(scene, box::create({.half_extents = vec3f::make(0.1f, 5.0f, 5.0f)}), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    RigidBodySettings settings = body_settings(sphere::create({.radius = 0.2f}), scene.moving, MotionType::DYNAMIC, {-2.0f, 0.0f, 0.0f});
    settings.motion_quality = MotionQuality::LINEAR_CAST;
    settings.observes_contacts = true;
    settings.allow_sleeping = false;
    const BodyId bullet = rigid_body::create(world, settings);
    bodies::state(world.bodies, *bodies::get(world.bodies, bullet)).linear_velocity = vec3f::make(300.0f, 0.0f, 0.0f);
    uint32_t total_begins = 0;
    uint32_t total_ends = 0;
    for (uint32_t n = 0; n < 30; n++) {
        world::step(world, WORLD_TEST_DELTA_TIME);
        total_begins += world::contact_begin_events(world).length;
        total_ends += world::contact_end_events(world).length;
    }
    rigid_body::set_transform(world, bullet, vec3f::make(-40.0f, 0.0f, 0.0f), quatf::identity(), false);
    for (uint32_t n = 0; n < 3; n++) {
        world::step(world, WORLD_TEST_DELTA_TIME);
        total_begins += world::contact_begin_events(world).length;
        total_ends += world::contact_end_events(world).length;
    }
    CHECK(ctx, total_begins >= 1 && total_begins == total_ends);
    release_world_scene(scene);
}

void test_contact_events_get_contact_data_reads_the_touching_manifolds(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    World &world = *s.scene.world;
    const BodyId box = add_box(s, {0.5f, 1.39f, 0.5f}, false);
    BodyContactData data[4];
    CHECK(ctx, rigid_body::get_contact_data(data, 4, world, box) == 0);
    step(s);
    step(s);
    CHECK(ctx, rigid_body::get_contact_data(data, 0, world, box) == 0);
    CHECK(ctx, rigid_body::get_contact_data(data, 4, world, box) == 1);
    CHECK(ctx, data[0].other_body_id == s.ground && data[0].num_points == 4);
    CHECK(ctx, vec3f::y(data[0].normal) < -0.99f);
    CHECK(ctx, data[0].penetration > -0.05f && data[0].penetration < 0.1f);
    for (uint32_t i = 0; i < data[0].num_points; i++) CHECK_NEAR(ctx, vec3f::y(data[0].points[i]), 1.0f, 0.05f);
    BodyContactData from_ground[4];
    CHECK(ctx, rigid_body::get_contact_data(from_ground, 4, world, s.ground) == 1);
    CHECK(ctx, from_ground[0].other_body_id == box && vec3f::y(from_ground[0].normal) > 0.99f);
    release_world_scene(s.scene);
}
