#include "tumble/physics/shapes/triangle_mesh.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/contact_pairs.h"
#include "physics/event_log.h"

#include "tumble/physics/character/kcc.h"
#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/capsule.h"
#include "world_test_scene.h"


namespace {

/** a world with a static ground, its top at y = 1, that observes nothing */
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

void release_scene(GroundScene &s) { release_world_scene(s.scene); }

/** a dynamic box that never sleeps, observing its contacts unless `observes` is false */
BodyId add_box(GroundScene &s, float half_extent, const Float3 &position, uint64_t user_data, bool observes = true) {
    RigidBodySettings settings =
        body_settings(box::create({.half_extents = vec3f::splat(half_extent)}), s.scene.moving, MotionType::DYNAMIC, position);
    settings.user_data = user_data;
    settings.allow_sleeping = false;
    settings.observes_contacts = observes;
    return rigid_body::create(*s.scene.world, settings);
}

/** the active pairs whose sides are these two bodies, either way round */
uint32_t count_pairs(const ContactPairs &pairs, const RigidBody &first, const RigidBody &second) {
    uint32_t count = 0;
    for (uint32_t i = 0; i < pairs.active.length; i++) {
        const ContactPair &pair = pairs.pairs[pairs.active[i]];
        if ((pair.a.body_id == first.id && pair.b.body_id == second.id) || (pair.a.body_id == second.id && pair.b.body_id == first.id)) count++;
    }
    return count;
}

/** a step with its contacts recorded as pairs */
void step(World &world) {
    contact_pairs::begin(world);
    world::step(world, WORLD_TEST_DELTA_TIME);
    contact_pairs::record_world_contacts(world);
    contact_pairs::end(world);
}

bool reject_all(EventLog &, const ContactEvent &) { return true; }

const ContactPair &active_pair(const ContactPairs &pairs, uint32_t i) { return pairs.pairs[pairs.active[i]]; }

}  // namespace

void test_contact_pairs_a_resting_body_keeps_its_handle_while_it_persists(TestCtx &ctx) {
    // a box on the ground: one pair, added, then the same handle each step, persisted, none removed
    GroundScene s = make_scene(ctx);
    const BodyId box = add_box(s, 0.4f, {0.5f, 1.39f, 0.5f}, 7);
    step(*s.scene.world);
    const ContactPairs &pairs = s.scene.world->contact_pairs;
    CHECK(ctx, pairs.active.length == 1 && active_pair(pairs, 0).added && count_pairs(pairs, *bodies::get(s.scene.world->bodies, box), *bodies::get(s.scene.world->bodies, s.ground)) == 1);
    const uint32_t first = pairs.active[0];
    for (uint32_t n = 0; n < 5; n++) {
        step(*s.scene.world);
        CHECK(ctx, pairs.active.length == 1 && pairs.removed.length == 0);
        CHECK(ctx, pairs.active[0] == first && !active_pair(pairs, 0).added);
    }
    release_scene(s);
}

void test_contact_pairs_sides_carry_their_bodies_and_user_data(TestCtx &ctx) {
    // a box of user data above 2^32 on the ground: its side names its body, sub shape and user data; the ground's its own
    GroundScene s = make_scene(ctx);
    const BodyId box = add_box(s, 0.4f, {0.5f, 1.39f, 0.5f}, 0x200000009ull);
    step(*s.scene.world);
    const ContactPairs &pairs = s.scene.world->contact_pairs;
    CHECK(ctx, pairs.active.length == 1);
    const ContactPair &pair = active_pair(pairs, 0);
    const ContactPair::Side &box_side = pair.a.body_id == box ? pair.a : pair.b;
    const ContactPair::Side &ground_side = pair.a.body_id == box ? pair.b : pair.a;
    CHECK(ctx, box_side.user_data == 0x200000009ull && sub_shape::is_empty(box_side.sub_shape_id) && !box_side.is_sensor);
    CHECK(ctx, ground_side.body_id == s.ground && ground_side.user_data == 0);
    // the normal runs a to b, so it points from the box down when the box is a
    CHECK(ctx, pair.a.body_id == box ? vec3f::y(pair.normal) < -0.9f : vec3f::y(pair.normal) > 0.9f);
    release_scene(s);
}

void test_contact_pairs_removed_in_the_order_added_then_freed_a_step_later(TestCtx &ctx) {
    // two boxes land, then are lifted clear: every pair is removed that step, in the order added, and freed by the next
    GroundScene s = make_scene(ctx);
    const BodyId left = add_box(s, 0.4f, {-3.5f, 1.39f, 0.5f}, 7);
    step(*s.scene.world);
    const BodyId right = add_box(s, 0.4f, {3.5f, 1.39f, 0.5f}, 8);
    step(*s.scene.world);
    const ContactPairs &pairs = s.scene.world->contact_pairs;
    CHECK(ctx, pairs.active.length == 2);
    const uint32_t left_handle = active_pair(pairs, 0).a.body_id == left || active_pair(pairs, 0).b.body_id == left ? pairs.active[0]
                                                                                                                              : pairs.active[1];
    const uint32_t right_handle = left_handle == pairs.active[0] ? pairs.active[1] : pairs.active[0];

    // lifted out of reach, in the reverse order of adding
    rigid_body::set_transform(*s.scene.world, right, vec3f::make(3.5f, 20.0f, 0.5f), quatf::identity(), false);
    rigid_body::set_transform(*s.scene.world, left, vec3f::make(-3.5f, 20.0f, 0.5f), quatf::identity(), false);
    step(*s.scene.world);
    CHECK(ctx, pairs.active.length == 0 && pairs.removed.length == 2);
    CHECK(ctx, pairs.removed[0] == left_handle && pairs.removed[1] == right_handle);
    CHECK(ctx, pairs.live == 2);

    // freed by the next begin; a pair added after takes a freed handle
    step(*s.scene.world);
    CHECK(ctx, pairs.removed.length == 0 && pairs.live == 0 && pairs.free.length == 2);
    rigid_body::set_transform(*s.scene.world, left, vec3f::make(-3.5f, 1.39f, 0.5f), quatf::identity(), false);
    step(*s.scene.world);
    CHECK(ctx, pairs.active.length == 1 && active_pair(pairs, 0).added);
    CHECK(ctx, pairs.active[0] == left_handle || pairs.active[0] == right_handle);
    release_scene(s);
}

void test_contact_pairs_a_pair_recorded_twice_in_a_step_is_one(TestCtx &ctx) {
    // the step's events recorded a second time, as a ccd contact repeats one: still one pair
    GroundScene s = make_scene(ctx);
    add_box(s, 0.4f, {0.5f, 1.39f, 0.5f}, 7);
    step(*s.scene.world);
    contact_pairs::begin(*s.scene.world);
    contact_pairs::record_world_contacts(*s.scene.world);
    contact_pairs::record_world_contacts(*s.scene.world);
    contact_pairs::end(*s.scene.world);
    const ContactPairs &pairs = s.scene.world->contact_pairs;
    CHECK(ctx, pairs.active.length == 1 && pairs.removed.length == 0 && pairs.live == 1);
    release_scene(s);
}

void test_contact_pairs_only_a_pair_a_side_observes_is_recorded(TestCtx &ctx) {
    // a box on the ground and one on it, neither observing: no pairs. the upper observing: its pair with the lower, not the
    // lower's with the ground. the lower too: both. both cleared: every pair removed
    GroundScene s = make_scene(ctx);
    const BodyId lower = add_box(s, 0.4f, {0.5f, 1.39f, 0.5f}, 7, false);
    const BodyId upper = add_box(s, 0.4f, {0.5f, 2.18f, 0.5f}, 8, false);
    const ContactPairs &pairs = s.scene.world->contact_pairs;
    step(*s.scene.world);
    CHECK(ctx, pairs.active.length == 0 && pairs.live == 0);

    bodies::get(s.scene.world->bodies, upper)->observes_contacts = true;
    step(*s.scene.world);
    CHECK(ctx, pairs.active.length == 1 && count_pairs(pairs, *bodies::get(s.scene.world->bodies, lower), *bodies::get(s.scene.world->bodies, upper)) == 1 && active_pair(pairs, 0).added);

    bodies::get(s.scene.world->bodies, lower)->observes_contacts = true;
    step(*s.scene.world);
    CHECK(ctx, pairs.active.length == 2 && count_pairs(pairs, *bodies::get(s.scene.world->bodies, lower), *bodies::get(s.scene.world->bodies, upper)) == 1 && count_pairs(pairs, *bodies::get(s.scene.world->bodies, lower), *bodies::get(s.scene.world->bodies, s.ground)) == 1);

    bodies::get(s.scene.world->bodies, upper)->observes_contacts = false;
    bodies::get(s.scene.world->bodies, lower)->observes_contacts = false;
    step(*s.scene.world);
    CHECK(ctx, pairs.active.length == 0 && pairs.removed.length == 2);
    release_scene(s);
}

void test_contact_pairs_a_rejected_contact_is_not_recorded(TestCtx &ctx) {
    // a box on the ground whose contacts the listener rejects: no pair. not rejected the next step: the pair, added
    GroundScene s = make_scene(ctx);
    const BodyId box = add_box(s, 0.4f, {0.5f, 1.39f, 0.5f}, 7);
    World &world = *s.scene.world;
    step_events(world).reject_contact = reject_all;
    step(world);
    CHECK(ctx, step_events(world).contacts_added.length == 0);
    step_events(world).reject_contact = nullptr;
    CHECK(ctx, world.contact_pairs.active.length == 0);

    step(world);
    CHECK(ctx, count_pairs(world.contact_pairs, *bodies::get(s.scene.world->bodies, box), *bodies::get(s.scene.world->bodies, s.ground)) == 1 && active_pair(world.contact_pairs, 0).added);
    release_scene(s);
}

void test_contact_pairs_a_body_made_again_is_a_new_pair(TestCtx &ctx) {
    // pairs are keyed by body id: a box removed and made again in its place is a new body, so its old pair is removed
    // and the new one added, even with the same user data
    GroundScene s = make_scene(ctx);
    const BodyId box = add_box(s, 0.4f, {0.5f, 1.39f, 0.5f}, 7);
    step(*s.scene.world);
    const ContactPairs &pairs = s.scene.world->contact_pairs;
    CHECK(ctx, pairs.active.length == 1);
    const BodyId old_id = box;
    CHECK(ctx, rigid_body::remove(*s.scene.world, box));
    const BodyId again = add_box(s, 0.4f, {0.5f, 1.39f, 0.5f}, 7);
    CHECK(ctx, again != old_id);
    step(*s.scene.world);
    CHECK(ctx, pairs.active.length == 1 && active_pair(pairs, 0).added && count_pairs(pairs, *bodies::get(s.scene.world->bodies, again), *bodies::get(s.scene.world->bodies, s.ground)) == 1);
    CHECK(ctx, pairs.removed.length == 1);
    release_scene(s);
}

namespace {

/** a capsule character standing on the ground at x, with an inner body when `inner` and observing when `observes` */
Ref<KCC> add_character(GroundScene &s, float x, bool inner, bool observes) {
    KCCSettings settings;
    settings.shape = capsule::create({.half_height_of_cylinder = 0.5f, .radius = 0.3f});
    settings.observes_contacts = observes;
    settings.user_data = 0xc0ffeeull;
    if (inner) {
        settings.inner_rigid_body_shape = settings.shape;
        settings.inner_rigid_body_object_layer = s.scene.moving;
    }
    Ref<KCC> character = kcc::create(settings, vec3f::make(x, 1.8f, 0.0f), quatf::identity());
    kcc::add(*s.scene.world, *character);
    return character;
}

/** a frame of the character alone: its contacts refreshed and recorded */
void character_frame(World &world, KCC &character, const Filter &filter) {
    contact_pairs::begin(world);
    kcc::refresh_contacts(world, character, filter, nullptr);
    contact_pairs::record_character_contacts(world, character);
    contact_pairs::end(world);
}

const ContactPair *pair_of(const ContactPairs &pairs, BodyId a, BodyId b) {
    for (uint32_t i = 0; i < pairs.active.length; i++) {
        const ContactPair &pair = pairs.pairs[pairs.active[i]];
        if (pair.a.body_id == a && pair.b.body_id == b) return &pair;
    }
    return nullptr;
}

}  // namespace

void test_contact_pairs_a_character_records_through_its_inner_body(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    World &world = *s.scene.world;
    // a wall whose face is at x = 0.5, the character touching it from the left
    const BodyId wall = add_body(s.scene, box::create({.half_extents = vec3f::make(0.5f, 2.0f, 2.0f)}), MotionType::STATIC, {1.0f, 2.0f, 0.0f});
    Ref<KCC> character = add_character(s, 0.2f, true, true);
    Filter filter = filter::create(world.settings.layers);
    step_world(world);

    character_frame(world, *character, filter);
    const ContactPairs &pairs = world.contact_pairs;
    const ContactPair *with_wall = pair_of(pairs, character->inner_rigid_body_id, wall);
    const ContactPair *with_ground = pair_of(pairs, character->inner_rigid_body_id, s.ground);
    CHECK(ctx, with_wall != nullptr && with_ground != nullptr);
    if (with_wall != nullptr) {
        // the character is side a, its inner body's user data on it; the normal runs from it into the wall
        CHECK(ctx, with_wall->added && with_wall->a.sub_shape_id == sub_shape::EMPTY_SUB_SHAPE_ID && with_wall->a.user_data == 0xc0ffeeull);
        CHECK(ctx, vec3f::x(with_wall->normal) > 0.99f);
        CHECK_NEAR(ctx, vec3f::x(with_wall->point), 0.5f, 0.02f);
    }
    if (with_ground != nullptr) CHECK(ctx, vec3f::y(with_ground->normal) < -0.99f);

    // the next frame finds them again: persisted, the handles kept
    const uint32_t wall_handle = with_wall != nullptr ? (uint32_t)(with_wall - pairs.pairs.data) : 0;
    character_frame(world, *character, filter);
    with_wall = pair_of(pairs, character->inner_rigid_body_id, wall);
    CHECK(ctx, with_wall != nullptr && !with_wall->added && (uint32_t)(with_wall - pairs.pairs.data) == wall_handle);

    // stepped away from the wall: its pair is removed, the ground's stays
    kcc::set_position(world, *character, vec3f::make(-3.0f, 1.8f, 0.0f));
    character_frame(world, *character, filter);
    CHECK(ctx, pair_of(pairs, character->inner_rigid_body_id, wall) == nullptr);
    CHECK(ctx, pairs.removed.length == 1 && pairs.removed[0] == wall_handle);
    CHECK(ctx, pair_of(pairs, character->inner_rigid_body_id, s.ground) != nullptr);

    kcc::remove(world, *character);
    character = nullptr;
    release_scene(s);
}

void test_contact_pairs_a_character_records_only_when_a_side_observes(TestCtx &ctx) {
    GroundScene s = make_scene(ctx);
    World &world = *s.scene.world;
    Filter filter = filter::create(world.settings.layers);

    // no inner body: no id in the world, nothing recorded
    Ref<KCC> bodiless = add_character(s, -4.0f, false, true);
    // an inner body, but neither it nor the ground observes
    Ref<KCC> unobserved = add_character(s, 0.0f, true, false);
    step_world(world);
    contact_pairs::begin(world);
    kcc::refresh_contacts(world, *bodiless, filter, nullptr);
    kcc::refresh_contacts(world, *unobserved, filter, nullptr);
    CHECK(ctx, bodiless->contacts.length > 0 && unobserved->contacts.length > 0);
    contact_pairs::record_character_contacts(world, *bodiless);
    contact_pairs::record_character_contacts(world, *unobserved);
    contact_pairs::end(world);
    CHECK(ctx, world.contact_pairs.active.length == 0);

    // a body that observes is enough on its own
    const BodyId crate = add_box(s, 0.5f, {0.8f, 1.5f, 0.0f}, 7, true);
    step_world(world);
    contact_pairs::begin(world);
    kcc::refresh_contacts(world, *unobserved, filter, nullptr);
    contact_pairs::record_character_contacts(world, *unobserved);
    contact_pairs::end(world);
    const ContactPair *with_crate = pair_of(world.contact_pairs, unobserved->inner_rigid_body_id, crate);
    CHECK(ctx, with_crate != nullptr && with_crate->b.user_data == 7);
    CHECK(ctx, pair_of(world.contact_pairs, unobserved->inner_rigid_body_id, s.ground) == nullptr);

    kcc::remove(world, *unobserved);
    unobserved = nullptr;
    bodiless = nullptr;
    release_scene(s);
}

void test_recycling_separated_pair_keeps_body_asleep(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.gravity_enabled = false; });
    // Parallel thin boxes have overlapping AABBs but a gap larger than the speculative distance.
    Ref<Shape> slab = box::create({.half_extents = vec3f::make(1.0f, 0.1f, 0.5f)});
    auto settings = body_settings(slab, scene.moving, MotionType::DYNAMIC, {0, 0, 0});
    settings.quaternion = quatf::set_axis_angle(vec3f::make(0, 0, 1), 0.75f);
    const BodyId awake = rigid_body::create(*scene.world, settings);
    settings.position = vec3f::transform_quat(vec3f::make(0, 0.25f, 0), settings.quaternion);
    const BodyId asleep = rigid_body::create(*scene.world, settings);
    rigid_body::sleep(*scene.world, asleep);
    step_world(*scene.world);
    const int32_t index = contacts::find_contact(scene.world->contacts, *bodies::get(scene.world->bodies, awake), *bodies::get(scene.world->bodies, asleep));
    CHECK(ctx, index != contacts::INVALID_CONTACT_KEY);
    if (index != contacts::INVALID_CONTACT_KEY) {
        CHECK(ctx, scene.world->contacts.contacts[(uint32_t)index].pose_cache.valid && !scene.world->contacts.contacts[(uint32_t)index].pose_cache.touching);
        CHECK(ctx, rigid_body::is_sleeping(*scene.world, asleep));
        step_world(*scene.world);
        CHECK(ctx, rigid_body::is_sleeping(*scene.world, asleep));
    }
    release_world_scene(scene);
}

void test_listener_sensor_contact_expires_after_return_to_separated_pose(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.gravity_enabled = false; });
    Ref<Shape> slab = box::create({.half_extents = vec3f::make(1.0f, 0.1f, 0.5f)});
    auto settings = body_settings(slab, scene.moving, MotionType::DYNAMIC, {0, 0, 0});
    settings.quaternion = quatf::set_axis_angle(vec3f::make(0, 0, 1), 0.75f);
    const BodyId a = rigid_body::create(*scene.world, settings);
    const Vec3f separated = vec3f::transform_quat(vec3f::make(0, 0.30f, 0), settings.quaternion);
    settings.position = separated;
    const BodyId b = rigid_body::create(*scene.world, settings);
    step_events(*scene.world).change_contact = [](EventLog &, const ContactEvent &, ContactSettings &contact) { contact.is_sensor = true; };
    step_world(*scene.world);
    CHECK(ctx, pair_contact_count(*scene.world, a, b) == 0);
    rigid_body::set_position(*scene.world, b, vec3f::scale(separated, 0.5f), false);
    step_world(*scene.world);
    CHECK(ctx, step_events(*scene.world).contacts_added.length == 1);
    CHECK(ctx, scene.world->contact_constraints.contact_indices.length == 0);
    rigid_body::set_position(*scene.world, b, separated, false);
    step_world(*scene.world);
    CHECK(ctx, pair_contact_count(*scene.world, a, b) == 0);
    CHECK(ctx, step_events(*scene.world).contacts_removed.length == 1);
    release_world_scene(scene);
}

void test_mixed_compound_contacts_follow_listener_per_child(TestCtx &ctx) {
    for (int cache = 0; cache <= 1; ++cache) {
        WorldScene scene = make_world_scene(ctx);
        World &world = *scene.world;
        world.settings.narrowphase.use_body_pair_contact_cache = cache;
        world.settings.narrowphase.use_manifold_reduction = false;
        add_body(scene, box::create({.half_extents = vec3f::make(4, 0.5f, 4)}), MotionType::STATIC, {0,-0.5f,0});
        Ref<Shape> ball = sphere::create({.radius = 0.5f});
        CompoundShapeSettings::Child children[] = {{vec3f::make(-1,0,0), quatf::identity(), ball},
                                                   {vec3f::make(1,0,0), quatf::identity(), ball}};
        const BodyId body = add_body(scene, compound::create({.children = children, .num_children = 2}), MotionType::DYNAMIC, {0,0.49f,0});
        EventLog &log = step_events(world);
        log.change_contact = [](EventLog &, const ContactEvent &e, ContactSettings &s) { s.is_sensor = vec3f::x(e.points_b[0]) > 0; };
        step_world(world);
        CHECK(ctx, log.contacts_added.length == 2);
        if (log.contacts_added.length == 2) {
            const auto &first = log.contacts_added[0];
            const bool right_first = vec3f::x(first.points_b[0]) > 0;
            const auto right = log.contacts_added[right_first ? 0 : 1].sub_shape_id_b;
            const auto left = log.contacts_added[right_first ? 1 : 0].sub_shape_id_b;
            CHECK(ctx, right != left);
            auto check_solid = [&](SubShapeId expected) {
                CHECK(ctx, world.contact_constraints.contact_indices.length == 1);
                if (world.contact_constraints.contact_indices.length != 1) return;
                const auto &contact = contact_constraints::manifold_at(world.contact_constraints, world.contacts, 0);
                CHECK(ctx, contact.sub_shape_id_b == expected);
                CHECK(ctx, contact.constraint.contact_points[0].normal_lambda > 0);
                CHECK(ctx, !rigid_body::is_sleeping(*scene.world, body));
            };
            check_solid(left);
            log.change_contact = nullptr;
            log.reject_contact = [](EventLog &, const ContactEvent &e) { return vec3f::x(e.points_b[0]) < 0; };
            step_world(world);
            CHECK(ctx, log.contacts_persisted.length == 1 && log.contacts_persisted[0].sub_shape_id_b == right);
            check_solid(right);
            rigid_body::set_position(world, body, vec3f::make(0,5,0), true);
            step_world(world);
            CHECK(ctx, log.contacts_removed.length == 2);
            if (log.contacts_removed.length == 2) {
                const auto a = log.contacts_removed[0].sub_shape_id_b, b = log.contacts_removed[1].sub_shape_id_b;
                CHECK(ctx, (a == left && b == right) || (a == right && b == left));
            }
        }
        release_world_scene(scene);
    }
}

void test_stationary_pair_tracks_layer_and_mask_changes(TestCtx &ctx) {
    WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.gravity_enabled = false; });
    World &world = *scene.world;
    Ref<Shape> ball = sphere::create({.radius = 0.5f});
    auto sensor = body_settings(ball, scene.not_moving, MotionType::STATIC, {0,0,0});
    sensor.sensor = true;
    const BodyId a = rigid_body::create(world, sensor);
    const BodyId b = add_body(scene, ball, MotionType::DYNAMIC, {0.5f,0,0});
    auto step_and_check = [&](uint32_t contacts) {
        step_world(world);
        CHECK(ctx, pair_contact_count(world, a, b) == contacts);
    };
    step_and_check(1);
    rigid_body::set_object_layer(world, b, scene.not_moving);
    step_and_check(0);
    rigid_body::set_object_layer(world, b, scene.moving);
    step_and_check(1);
    const uint32_t mask = bodies::get(scene.world->bodies, b)->collision_mask;
    bodies::get(scene.world->bodies, b)->collision_mask = 0;
    step_and_check(0);
    bodies::get(scene.world->bodies, b)->collision_mask = mask;
    step_and_check(1);
    release_world_scene(scene);
}

void test_mesh_replacement_refreshes_triangle_and_material(TestCtx &ctx) {
    // Swapping triangle indices preserves the mesh bounds and both body transforms.
    const float vertices[] = {-4,0,-4, 0,0,4, 4,0,-4, 12,0,-4, 16,0,4, 20,0,-4};
    const uint32_t original[] = {0,1,2, 3,4,5};
    const uint32_t swapped[] = {3,4,5, 0,1,2};
    const int32_t ids[] = {0,1};
    for (int cache = 0; cache <= 1; ++cache) {
        WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.gravity_enabled = false; });
        World &world = *scene.world;
        world.settings.narrowphase.use_body_pair_contact_cache = cache;
        WorldMaterial materials[] = {{0.25f,0}, {1,0}};
        world::set_materials(world, materials, 2);
        auto mesh = [&](const uint32_t *indices) {
            return triangle_mesh::create({.positions = vertices, .num_positions = 6, .indices = indices, .num_indices = 6, .material_ids = ids});
        };
        const BodyId floor = add_body(scene, mesh(original), MotionType::STATIC, {0,0,0});
        const BodyId ball = add_body(scene, sphere::create({.radius = 0.5f}), MotionType::DYNAMIC, {0,0.5f,0});
        rigid_body::set_friction(world, ball, 1);
        auto check = [&](float friction) {
            step_world(world);
            CHECK(ctx, world.contact_constraints.contact_indices.length == 1);
            if (world.contact_constraints.contact_indices.length == 1)
                CHECK_NEAR(ctx, contact_constraints::constraint_at(world.contact_constraints, world.contacts, 0).friction, friction, 1e-6f);
        };
        check(0.5f);
        check(0.5f);
        rigid_body::set_shape(world, floor, mesh(swapped), false);
        check(1.0f);
        materials[1].friction = 0.0625f;
        world::set_materials(world, materials, 2);
        check(0.25f);
        release_world_scene(scene);
    }
}

void test_moving_sensors_match_exhaustive_overlap(TestCtx &ctx) {
    constexpr int count = 12;
    uint32_t order[24] = {};
    for (int replay = 0; replay < 2; ++replay) {
        WorldScene scene = make_world_scene(ctx, [](WorldSettings &settings) { settings.gravity_enabled = false; });
        World &world = *scene.world;
        Ref<Shape> ball = sphere::create({.radius = 0.5f});
        BodyId body_ids[count];
        for (int i = 0; i < count; ++i) {
            auto settings = body_settings(ball, scene.moving, MotionType::DYNAMIC, {float(i),0,0});
            settings.sensor = true;
            body_ids[i] = rigid_body::create(world, settings);
        }
        for (int frame = 0; frame < 24; ++frame) {
            for (int i = 0; i < count; ++i) {
                const int x = (i * 7 + frame * (1 + i % 3)) % 17;
                const int z = (i * 5 + frame * (1 + i % 2)) % 9;
                rigid_body::set_position(world, body_ids[i], vec3f::make(x * 0.38f, 0, z * 0.31f), false);
            }
            step_world(world);
            for (int a = 0; a < count; ++a) {
                for (int b = a + 1; b < count; ++b) {
                    const bool overlap = vec3f::squared_distance(rigid_body::get_position(world, body_ids[a]), rigid_body::get_position(world, body_ids[b])) < 1.0f;
                    CHECK(ctx, pair_contact_count(world, body_ids[a], body_ids[b]) == uint32_t(overlap));
                }
            }
            uint32_t hash = 2166136261u;
            for (uint32_t i = 0; i < world.pairs.colliding_pairs.length; ++i) {
                const auto &pair = world.pairs.colliding_pairs[i];
                hash = (hash ^ pair.body_index_a) * 16777619u;
                hash = (hash ^ pair.body_index_b) * 16777619u;
            }
            if (replay == 0) order[frame] = hash;
            else CHECK(ctx, order[frame] == hash);
        }
        release_world_scene(scene);
    }
}
