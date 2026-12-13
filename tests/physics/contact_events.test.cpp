#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/physics/shapes/triangle_mesh.h"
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

namespace {

template <class A, class B>
bool same_contact(const A &a, const B &b) {
    return a.body_id_a == b.body_id_a && a.body_id_b == b.body_id_b &&
           a.sub_shape_id_a == b.sub_shape_id_a && a.sub_shape_id_b == b.sub_shape_id_b;
}

void set_added_friction(ContactListener &listener, const ContactEvent &event, ContactSettings &settings) {
    event_log::on_added(listener, event, settings);
    settings.combined_friction = 0.75f;
}

void check_rejected_contact(TestCtx &ctx, bool observe, bool accept, bool remove_body) {
    GroundScene s = make_scene(ctx);
    World &world = *s.scene.world;
    const BodyId box = add_box(s, {0.5f, 1.39f, 0.5f}, observe);
    EventLog &log = step_events(world);
    log.listener.on_contact_added = set_added_friction;
    log.reject_contact = reject_all;
    for (int i = 0; i < 2; ++i) {
        step(s);
        CHECK(ctx, begins(s) == 0 && ends(s) == 0 && world.contact_constraints.rows.length == 0);
        CHECK(ctx, log.contacts_added.length == 0 && log.contacts_persisted.length == 0 && log.contacts_removed.length == 0);
    }
    ContactEvent first = {};
    if (accept) {
        log.reject_contact = nullptr;
        step(s);
        CHECK(ctx, log.contacts_added.length == 1 && log.contacts_persisted.length == 0 && log.contacts_removed.length == 0);
        if (log.contacts_added.length) first = log.contacts_added[0];
        CHECK(ctx, begins(s) == (observe ? 1u : 0u) && ends(s) == 0);
        if (begins(s)) CHECK(ctx, same_contact(first, world::contact_begin_events(world)[0]));
        CHECK(ctx, world.contact_constraints.rows.length == 1 && world.contact_constraints.rows[0].friction == 0.75f);
        step(s);
        CHECK(ctx, log.contacts_added.length == 0 && log.contacts_persisted.length == 1 && same_contact(first, log.contacts_persisted[0]));
        CHECK(ctx, begins(s) == 0 && ends(s) == 0);
    }
    if (remove_body) {
        CHECK(ctx, rigid_body::remove(world, box));
    } else {
        rigid_body::set_transform(world, box, vec3f::make(0.5f, 20.0f, 0.5f), quatf::identity(), false);
    }
    step(s);
    CHECK(ctx, begins(s) == 0 && ends(s) == (observe && accept ? 1u : 0u));
    if (ends(s)) CHECK(ctx, same_contact(first, world::contact_end_events(world)[0]));
    CHECK(ctx, step_events(world).contacts_removed.length == (accept ? 1u : 0u));
    if (log.contacts_removed.length) CHECK(ctx, same_contact(first, log.contacts_removed[0]));
    release_world_scene(s.scene);
}

}  // namespace

void test_contact_events_a_rejected_manifold_has_no_begin_until_kept(TestCtx &ctx) {
    for (int observe = 0; observe < 2; ++observe) {
        check_rejected_contact(ctx, observe, true, false);
        check_rejected_contact(ctx, observe, true, true);
    }
}

void test_contact_events_a_rejected_manifold_that_never_began_has_no_end(TestCtx &ctx) {
    for (int observe = 0; observe < 2; ++observe) {
        check_rejected_contact(ctx, observe, false, false);
        check_rejected_contact(ctx, observe, false, true);
    }
}

static constexpr uint32_t SLIDE_STEPS = 24;

static void slide_across_seam(float *speeds, TestCtx &ctx, bool mesh_first, bool reduce) {
    WorldScene scene = make_world_scene(ctx);
    World &world = *scene.world;
    world.settings.narrowphase.use_manifold_reduction = reduce;
    const WorldMaterial materials[] = {{0.0625f, 0.0f}, {0.25f, 0.0f}};
    world::set_materials(world, materials, 2);
    const float vertices[] = {-5, 0, -5, 5, 0, -5, 5, 0, 5, -5, 0, 5};
    const uint32_t indices[] = {0, 3, 2, 0, 2, 1};
    const int32_t ids[] = {0, 1};
    Shape *mesh = triangle_mesh::create({.positions = vertices, .num_positions = 4, .indices = indices, .num_indices = 6, .material_ids = ids});
    RigidBodySettings slider = body_settings(box::create({.half_extents = vec3f::splat(0.25f)}), scene.moving, MotionType::DYNAMIC, {-1, 0.25f, 0});
    slider.observes_contacts = true;
    slider.allowed_degrees_of_freedom = dof::DOF_TRANSLATION_ONLY;
    slider.friction = 1.0f;
    slider.linear_damping = 0.0f;
    if (mesh_first) add_body(scene, mesh, MotionType::STATIC, {0, 0, 0});
    const BodyId body = rigid_body::create(world, slider);
    if (!mesh_first) add_body(scene, mesh, MotionType::STATIC, {0, 0, 0});
    rigid_body::set_linear_velocity(world, body, vec3f::make(6, 0, 0));

    ContactBeginEvent started[2] = {};
    uint32_t added = 0, removed = 0;
    for (uint32_t i = 0; i <= SLIDE_STEPS; ++i) {
        if (i == SLIDE_STEPS) rigid_body::set_position(world, body, vec3f::make(1, 5, 0), false);
        step_world(world);
        const EventLog &log = step_events(world);
        const auto &begins = world::contact_begin_events(world);
        const auto &ends = world::contact_end_events(world);
        CHECK(ctx, begins.length == log.contacts_added.length && ends.length == log.contacts_removed.length);
        for (uint32_t j = 0; j < begins.length; ++j) {
            CHECK(ctx, added < 2 && begins[j].body_id_a < begins[j].body_id_b);
            if (added < 2) started[added] = begins[j];
            CHECK(ctx, j < log.contacts_added.length && same_contact(begins[j], log.contacts_added[j]));
            ++added;
        }
        for (uint32_t j = 0; j < ends.length; ++j) {
            CHECK(ctx, removed < added && removed < 2 && same_contact(ends[j], started[removed]));
            CHECK(ctx, j < log.contacts_removed.length && same_contact(ends[j], log.contacts_removed[j]));
            ++removed;
        }
        if (i == SLIDE_STEPS) break;
        CHECK(ctx, log.pairs.length == 1 && log.pairs[0].body_id_b == body);
        const auto &rows = world.contact_constraints.rows;
        CHECK(ctx, rows.length == added - removed && rows.length >= 1 && rows.length <= (reduce ? 1u : 2u));
        for (uint32_t j = 0; j < rows.length; ++j) {
            const Manifold &m = contact_constraints::manifold_of(world.contact_constraints, world.contacts, j);
            const bool left = m.sub_shape_id_a == started[0].sub_shape_id_a && m.sub_shape_id_b == started[0].sub_shape_id_b;
            CHECK_NEAR(ctx, rows[j].friction, left ? 0.25f : 0.5f, 1e-6f);
        }
        for (uint32_t j = 0; j < log.contacts_added.length; ++j) {
            const ContactEvent &event = log.contacts_added[j];
            CHECK(ctx, (mesh_first ? event.material_id_a : event.material_id_b) == (same_contact(event, started[0]) ? 0 : 1));
        }
        speeds[i] = vec3f::x(rigid_body::get_linear_velocity(world, body));
    }
    CHECK(ctx, added == 2 && removed == 2 && !same_contact(started[0], started[1]));
    CHECK(ctx, speeds[0] < 6.0f && speeds[SLIDE_STEPS - 1] < speeds[0]);
    release_world_scene(scene);
}

void test_contact_events_mesh_seam_lifetimes_and_friction_ignore_creation_order(TestCtx &ctx) {
    for (int reduce = 0; reduce < 2; ++reduce) {
        float mesh_first[SLIDE_STEPS], mesh_second[SLIDE_STEPS];
        slide_across_seam(mesh_first, ctx, true, reduce);
        slide_across_seam(mesh_second, ctx, false, reduce);
        for (uint32_t i = 0; i < SLIDE_STEPS; ++i) CHECK_NEAR(ctx, mesh_first[i], mesh_second[i], 1e-5f);
    }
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

void test_contact_events_listener_controls_restitution_on_cached_and_fresh_rows(TestCtx &ctx) {
    GroundScene scene = make_scene(ctx);
    World &world = *scene.scene.world;
    const BodyId ball = add_body(scene.scene, sphere::create({.radius = 0.5f}), MotionType::DYNAMIC, {0, 1.5f, 0});
    EventLog &log = step_events(world);
    log.change_contact = [](EventLog &events, const ContactEvent &, ContactSettings &settings) {
        settings.combined_restitution = events.contacts_persisted.length == 0 ? 0.0f : 0.75f;
    };
    step(scene);
    CHECK(ctx, log.contacts_added.length == 1 && world.contact_constraints.rows.length == 1);
    const uint32_t index = world.contact_constraints.rows[0].contact_index;
    CHECK(ctx, !world.contacts.row_ranges[index].has_restitution);
    rigid_body::set_linear_velocity(world, ball, vec3f::make(0, -5, 0));
    step(scene);
    CHECK(ctx, log.contacts_persisted.length == 1 && world.contacts.row_ranges[index].has_restitution);
    CHECK(ctx, vec3f::y(rigid_body::get_linear_velocity(world, ball)) > 3.0f);
    CHECK(ctx, first_manifold(world, index).points[0].normal_impulse > 0.0f);
    release_world_scene(scene.scene);
}
