#include "tumble/physics/contacts.h"
#include "physics/event_log.h"

#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/dispatch.h"
#include "tumble/physics/shapes/static_compound.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/physics/world.h"
#include "test.h"
#include "test_math.h"

using contacts::INVALID_CONTACT_KEY;

namespace {

/** a world with a moving and a not-moving layer, each with its own broadphase layer, and a unit sphere for its bodies */
struct Scene {
    World *world;
    uint32_t moving;
    uint32_t not_moving;
    Ref<Shape> sphere;
};

Scene make_scene() {
    dispatch::init();
    Scene scene = {};
    WorldSettings settings = world_settings::create();
    const uint32_t broadphase_moving = world_settings::add_broadphase_layer(settings);
    const uint32_t broadphase_not_moving = world_settings::add_broadphase_layer(settings);
    scene.moving = world_settings::add_object_layer(settings, broadphase_moving);
    scene.not_moving = world_settings::add_object_layer(settings, broadphase_not_moving);
    world_settings::enable_collision(settings, scene.moving, scene.moving);
    world_settings::enable_collision(settings, scene.moving, scene.not_moving);
    scene.world = world::create(settings);
    step_events(*scene.world);
    scene.sphere = sphere::create({.radius = 1});
    return scene;
}

void release_scene(Scene &scene) {
    world::destroy(scene.world);
    scene.sphere = nullptr;
}

/** a unit sphere, dynamic, in the moving layer */
BodyId make_body(Scene &scene, const Float3 &position = {0, 0, 0}, MotionType motion_type = MotionType::DYNAMIC) {
    return rigid_body::create(*scene.world, {.shape = scene.sphere,
                                             .object_layer = motion_type == MotionType::STATIC ? scene.not_moving : scene.moving,
                                             .motion_type = motion_type,
                                             .position = vec3f::load(position)});
}

uint32_t active_contact_count(const Contacts &contacts) { return contacts.contacts.length - contacts.free_indices.length; }

/** the contact indices of a body's edge list, head first */
uint32_t edge_list(const World &world, BodyId body, int32_t *out, uint32_t capacity) {
    uint32_t count = 0;
    int32_t key = bodies::get(world.bodies, body)->head_pair_key;
    while (key != INVALID_CONTACT_KEY) {
        if (count < capacity) out[count] = contacts::edge_contact(key);
        count++;
        key = world.contacts.contacts[(uint32_t)contacts::edge_contact(key)].edges[contacts::edge_side(key)].next;
    }
    return count;
}

/** every edge link reciprocal, every list as long as its body's pair_count, the heads' prev empty, no freed contact in a list */
bool edge_lists_consistent(const World &world, const BodyId *body_ids, uint32_t num_bodies) {
    for (uint32_t i = 0; i < num_bodies; i++) {
        const RigidBody &body = *bodies::get(world.bodies, body_ids[i]);
        int32_t key = body.head_pair_key;
        int32_t previous = INVALID_CONTACT_KEY;
        uint32_t count = 0;
        while (key != INVALID_CONTACT_KEY) {
            const Contacts::Contact &contact = world.contacts.contacts[(uint32_t)contacts::edge_contact(key)];
            const int32_t side = contacts::edge_side(key);
            if (contact.body_index[0] == INVALID_CONTACT_KEY || contact.body_index[side] != (int32_t)body.index || contact.edges[side].prev != previous) return false;
            previous = key;
            key = contact.edges[side].next;
            count++;
        }
        if (count != body.pair_count) return false;
    }
    return true;
}

bool removed_event_is(const ContactRemovedEvent &event, BodyId a, BodyId b, uint32_t sub_shape_a, uint32_t sub_shape_b) {
    return event.body_id_a == a && event.body_id_b == b && event.sub_shape_id_a == sub_shape_a && event.sub_shape_id_b == sub_shape_b;
}

/** a manifold of the contact for the sub shapes, stamped as processed this frame */
Manifold *add_stamped_manifold(World &world, int32_t contact_index, SubShapeId sub_shape_a, SubShapeId sub_shape_b) {
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)contact_index];
    Manifold *manifold = contacts::add_manifold(world.contacts, contact, sub_shape_a, sub_shape_b);
    manifold->accepted = true;
    manifold->last_processed_frame = world.contacts.frame_stamp;
    return manifold;
}

/** the pair phase alone */
void find_pairs(World &world) {
    world.pairs.colliding_pairs.length = 0;
    pairs::discover_pairs(world, 0.02f);
    pairs::add_found_pairs(world.pairs, world.contacts, world.bodies);
    pairs::sweep_pairs(world, 0.02f);
    pairs::apply_contact_changes(world);
}

}  // namespace

void test_contacts_create_empty(TestCtx &ctx) {
    const Contacts contacts = contacts::create();
    CHECK(ctx, contacts.contacts.length == 0 && contacts.free_indices.length == 0);
    CHECK(ctx, contacts.frame_stamp == 0 && active_contact_count(contacts) == 0 && contacts.contact_count == 0);
}

void test_contacts_create_links_both_bodies(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    const BodyId a = make_body(scene);
    const BodyId b = make_body(scene);
    const int32_t index = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));

    const Contacts::Contact &contact = world.contacts.contacts[(uint32_t)index];
    CHECK(ctx, index == 0 && world.contacts.contacts.length == 1 && active_contact_count(world.contacts) == 1 && world.contacts.contact_count == 1);
    CHECK(ctx, contact.body_id_a == a && contact.body_id_b == b);
    CHECK(ctx, contact.body_index[0] == (int32_t)bodies::get(world.bodies, a)->index && contact.body_index[1] == (int32_t)bodies::get(world.bodies, b)->index);
    CHECK(ctx, contact.manifold_count == 0 && contact.colour == contacts::NO_COLOUR && !contact.pose_cache.valid && contact.leaf_cache_index == -1);

    // the head of each body's list, with empty links
    CHECK(ctx, bodies::get(world.bodies, a)->head_pair_key == contacts::edge_key(index, 0) && bodies::get(world.bodies, b)->head_pair_key == contacts::edge_key(index, 1));
    CHECK(ctx, contact.edges[0].prev == INVALID_CONTACT_KEY && contact.edges[0].next == INVALID_CONTACT_KEY);
    CHECK(ctx, contact.edges[1].prev == INVALID_CONTACT_KEY && contact.edges[1].next == INVALID_CONTACT_KEY);
    CHECK(ctx, contacts::find_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b)) == index);
    CHECK(ctx, contacts::find_contact(world.contacts, *bodies::get(world.bodies, b), *bodies::get(world.bodies, a)) == index);

    release_scene(scene);
}

void test_contacts_create_orders_bodies_by_id(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    const BodyId a = make_body(scene);
    const BodyId b = make_body(scene);
    const int32_t index = contacts::create_contact(world.contacts, *bodies::get(world.bodies, b), *bodies::get(world.bodies, a));
    const Contacts::Contact &contact = world.contacts.contacts[(uint32_t)index];
    CHECK(ctx, contact.body_id_a == a && contact.body_id_b == b && contact.body_index[0] == (int32_t)bodies::get(world.bodies, a)->index);
    release_scene(scene);
}

void test_contacts_two_child_manifolds_share_one_row_range(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    Ref<Shape> cell = box::create({.half_extents = vec3f::splat(0.5f)});
    const CompoundShapeSettings::Child children[] = {
        {vec3f::make(-0.75f, 0, 0), quatf::identity(), cell},
        {vec3f::make(0.75f, 0, 0), quatf::identity(), cell},
    };
    Ref<Shape> floor = static_compound::create({.children = children, .num_children = 2});
    const BodyId ground = rigid_body::create(world, {.shape = floor, .object_layer = scene.not_moving, .motion_type = MotionType::STATIC});
    const BodyId ball = make_body(scene, {0, 1.4f, 0});
    world::step(world, 1.0f / 60.0f);
    const int32_t index = contacts::find_contact(world.contacts, *bodies::get(world.bodies, ball), *bodies::get(world.bodies, ground));
    CHECK(ctx, index >= 0);
    if (index >= 0) {
        const auto &contact = world.contacts.contacts[index];
        const auto range = world.contacts.row_ranges[index];
        CHECK(ctx, contact.manifold_count == 2 && range.count == 2);
        CHECK(ctx, range.first + range.count <= world.contact_constraints.rows.length);
        for (uint32_t i = 0; i < range.count; i++) {
            const ContactRow &row = world.contact_constraints.rows[range.first + i];
            CHECK(ctx, row.contact_index == (uint32_t)index && row.manifold_index == i);
        }
    }
    release_scene(scene);
}

void test_contacts_destroy_reports_manifolds(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    const BodyId a = make_body(scene);
    const BodyId b = make_body(scene);
    const int32_t index = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    add_stamped_manifold(world, index, 3, 7);
    contacts::destroy_contact(world.contacts, world.bodies, world.islands, index, world.events, false);

    CHECK(ctx, world.contacts.contacts[(uint32_t)index].body_index[0] == INVALID_CONTACT_KEY);
    CHECK(ctx, active_contact_count(world.contacts) == 0 && world.contacts.contact_count == 0);
    CHECK(ctx, bodies::get(world.bodies, a)->head_pair_key == INVALID_CONTACT_KEY && bodies::get(world.bodies, b)->pair_count == 0);
    CHECK(ctx, step_events(world).contacts_removed.length == 1 && removed_event_is(step_events(world).contacts_removed[0], a, b, 3, 7));

    release_scene(scene);
}

void test_contacts_reuse_freed_index(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    const BodyId a = make_body(scene);
    const BodyId b = make_body(scene);

    const int32_t first = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)first];
    Manifold *manifold = contacts::add_manifold(world.contacts, contact, 0, 0);
    manifold->point_count = 3;
    manifold->points[0].normal_impulse = 5;
    contact.pose_cache.valid = true;
    islands::link_contact(world, first);
    contacts::destroy_contact(world.contacts, world.bodies, world.islands, first, world.events, false);

    // the freed slot comes back with nothing of the last: no manifolds, an invalid cache, no colour; and its manifold block too, reset
    const int32_t second = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    CHECK(ctx, second == first && world.contacts.contacts.length == 1);
    const Contacts::Contact &reused = world.contacts.contacts[(uint32_t)second];
    CHECK(ctx, reused.manifold_count == 0 && !reused.pose_cache.valid && reused.colour == contacts::NO_COLOUR);
    const Manifold *again = contacts::add_manifold(world.contacts, world.contacts.contacts[(uint32_t)second], 1, 1);
    CHECK(ctx, again->point_count == 0 && again->points[0].normal_impulse == 0);

    release_scene(scene);
}

void test_contacts_edge_list_middle_destroy(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    const BodyId hub = make_body(scene);
    const BodyId spokes[3] = {make_body(scene), make_body(scene), make_body(scene)};
    int32_t created[3];
    for (uint32_t i = 0; i < 3; i++) created[i] = contacts::create_contact(world.contacts, *bodies::get(world.bodies, hub), *bodies::get(world.bodies, spokes[i]));

    // head first: the last made
    int32_t links[4];
    CHECK(ctx, edge_list(world, hub, links, 4) == 3 && links[0] == created[2] && links[1] == created[1] && links[2] == created[0]);

    contacts::destroy_contact(world.contacts, world.bodies, world.islands, created[1], world.events, false);
    CHECK(ctx, edge_list(world, hub, links, 4) == 2 && links[0] == created[2] && links[1] == created[0]);
    CHECK(ctx, bodies::get(world.bodies, hub)->pair_count == 2 && edge_list(world, spokes[1], links, 4) == 0);
    const BodyId all[4] = {hub, spokes[0], spokes[1], spokes[2]};
    CHECK(ctx, edge_lists_consistent(world, all, 4));

    release_scene(scene);
}

void test_contacts_find_manifold(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    const BodyId a = make_body(scene);
    const BodyId b = make_body(scene);
    const int32_t index = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)index];

    CHECK(ctx, contacts::find_manifold(world.contacts, contact, 5, 10) == nullptr);
    contacts::add_manifold(world.contacts, contact, 0, 0);
    contacts::add_manifold(world.contacts, contact, 1, 1);
    contacts::add_manifold(world.contacts, contact, 5, 10);

    Manifold *found = contacts::find_manifold(world.contacts, contact, 5, 10);
    CHECK(ctx, found != nullptr && found->sub_shape_id_a == 5 && found->sub_shape_id_b == 10);
    found = contacts::find_manifold(world.contacts, contact, 0, 0);
    CHECK(ctx, found != nullptr && found == contacts::manifolds_of(world.contacts, contact));
    found = contacts::find_manifold(world.contacts, contact, 1, 1);
    CHECK(ctx, found != nullptr && found == contacts::manifolds_of(world.contacts, contact) + 1);
    CHECK(ctx, contacts::find_manifold(world.contacts, contact, 2, 2) == nullptr);
    CHECK(ctx, contacts::find_manifold(world.contacts, contact, 10, 5) == nullptr);

    release_scene(scene);
}

void test_contacts_manifold_blocks_grow_and_keep_manifolds(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    const BodyId a = make_body(scene);
    const BodyId b = make_body(scene);
    const BodyId c = make_body(scene);
    const BodyId d = make_body(scene);
    const int32_t first = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    const int32_t second = contacts::create_contact(world.contacts, *bodies::get(world.bodies, c), *bodies::get(world.bodies, d));
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)first];

    // a block of one, then two, four and eight; every manifold survives each move, in order, and the other contact's block is untouched
    CHECK(ctx, contact.manifold_class == 0);
    add_stamped_manifold(world, second, 99, 99)->points[0].normal_impulse = 42;
    for (uint32_t i = 0; i < 5; i++) {
        Manifold *manifold = contacts::add_manifold(world.contacts, contact, i, i + 100);
        manifold->point_count = i + 1;
    }
    CHECK(ctx, contact.manifold_count == 5 && contact.manifold_class == 3);
    for (uint32_t i = 0; i < 5; i++) {
        const Manifold &manifold = contacts::manifolds_of(world.contacts, contact)[i];
        CHECK(ctx, manifold.sub_shape_id_a == i && manifold.sub_shape_id_b == i + 100 && manifold.point_count == i + 1);
    }
    CHECK(ctx, contacts::manifolds_of(world.contacts, world.contacts.contacts[(uint32_t)second])[0].points[0].normal_impulse == 42);

    // destroyed, its blocks wait for the next contact of the size: a contact made after grows into the same ones without new storage
    contacts::destroy_contact(world.contacts, world.bodies, world.islands, first, world.events, false);
    const uint32_t eight_block_slots = world.contacts.manifold_block_count[3];
    const int32_t third = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    for (uint32_t i = 0; i < 5; i++) contacts::add_manifold(world.contacts, world.contacts.contacts[(uint32_t)third], i, i);
    CHECK(ctx, world.contacts.manifold_block_count[3] == eight_block_slots && world.contacts.free_manifold_blocks[3].length == 0);

    release_scene(scene);
}

void test_contacts_remove_stale_manifolds(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    world.contacts.frame_stamp = 5;
    const BodyId a = make_body(scene);
    const BodyId b = make_body(scene);
    const int32_t index = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)index];

    add_stamped_manifold(world, index, 0, 0);
    add_stamped_manifold(world, index, 1, 1)->last_processed_frame = 4;
    add_stamped_manifold(world, index, 2, 2);
    add_stamped_manifold(world, index, 3, 3)->last_processed_frame = 4;
    add_stamped_manifold(world, index, 4, 4);

    contacts::remove_stale_manifolds(world.events.contact_ends, world.contacts, contact, world.events);

    // the fresh ones keep their order
    const Manifold *manifolds = contacts::manifolds_of(world.contacts, contact);
    CHECK(ctx, contact.manifold_count == 3 && manifolds[0].sub_shape_id_a == 0 && manifolds[1].sub_shape_id_a == 2 && manifolds[2].sub_shape_id_a == 4);
    CHECK(ctx, step_events(world).contacts_removed.length == 2);
    CHECK(ctx, removed_event_is(step_events(world).contacts_removed[0], a, b, 1, 1) && removed_event_is(step_events(world).contacts_removed[1], a, b, 3, 3));
    CHECK(ctx, active_contact_count(world.contacts) == 1);

    release_scene(scene);
}

void test_contacts_clear_manifolds_immediate_and_queued(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    const BodyId a = make_body(scene);
    const BodyId b = make_body(scene);
    const int32_t index = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)index];

    // reported now
    add_stamped_manifold(world, index, 0, 0);
    add_stamped_manifold(world, index, 1, 1);
    contacts::clear_manifolds(world.events.contact_ends, world.contacts, contact, world.events, false);
    CHECK(ctx, contact.manifold_count == 0 && active_contact_count(world.contacts) == 1);
    CHECK(ctx, step_events(world).contacts_removed.length == 2 && world.contacts.pending_contact_removed.length == 0);

    // queued: nothing reported, one entry pending, reported by the next flush
    step_events(world).contacts_removed.length = 0;
    add_stamped_manifold(world, index, 2, 3);
    contacts::clear_manifolds(world.events.contact_ends, world.contacts, contact, world.events, true);
    CHECK(ctx, step_events(world).contacts_removed.length == 0 && world.contacts.pending_contact_removed.length == 5);
    contacts::flush_pending_contact_removed(world.contacts, world.events);
    CHECK(ctx, world.contacts.pending_contact_removed.length == 0);
    CHECK(ctx, step_events(world).contacts_removed.length == 1 && removed_event_is(step_events(world).contacts_removed[0], a, b, 2, 3));

    release_scene(scene);
}

void test_contacts_edge_list_integrity_many_pairs(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    const BodyId hub = make_body(scene);
    BodyId ids[7];
    ids[0] = hub;
    int32_t created[6];
    for (uint32_t i = 0; i < 6; i++) {
        ids[i + 1] = make_body(scene);
        created[i] = contacts::create_contact(world.contacts, *bodies::get(world.bodies, hub), *bodies::get(world.bodies, ids[i + 1]));
    }
    CHECK(ctx, edge_lists_consistent(world, ids, 7) && bodies::get(world.bodies, hub)->pair_count == 6);

    // destroy the head, middles and tail of the hub's list
    const int32_t to_destroy[] = {created[0], created[2], created[3], created[5]};
    for (int32_t index : to_destroy) contacts::destroy_contact(world.contacts, world.bodies, world.islands, index, world.events, false);
    CHECK(ctx, edge_lists_consistent(world, ids, 7) && active_contact_count(world.contacts) == 2 && bodies::get(world.bodies, hub)->pair_count == 2);

    // recreate: the four freed slots come back first, then two new ones
    const uint32_t before_slots = world.contacts.contacts.length;
    for (uint32_t i = 0; i < 6; i++) contacts::create_contact(world.contacts, *bodies::get(world.bodies, hub), *bodies::get(world.bodies, make_body(scene)));
    CHECK(ctx, world.contacts.contacts.length == before_slots + 2 && world.contacts.free_indices.length == 0 && bodies::get(world.bodies, hub)->pair_count == 8);

    release_scene(scene);
}

void test_contacts_lifecycle_under_found_pair(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    const BodyId floor = make_body(scene, {0, -1, 0}, MotionType::STATIC);
    const BodyId ball = make_body(scene, {0, 0.9f, 0});

    // the broadphase finds the pair; the narrowphase's part is played by hand: a manifold per sub shape pair, ids in body
    // id order
    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 1);
    const int32_t index = world.pairs.colliding_pairs[0].contact_index;
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)index];
    const BodyId a = floor < ball ? floor : ball;
    const BodyId b = a == floor ? ball : floor;
    CHECK(ctx, contact.body_id_a == a && contact.body_id_b == b && contact.manifold_count == 0);

    world.contacts.frame_stamp++;
    add_stamped_manifold(world, index, 0, 0);
    add_stamped_manifold(world, index, 1, 0);
    contacts::remove_stale_manifolds(world.events.contact_ends, world.contacts, contact, world.events);
    CHECK(ctx, contact.manifold_count == 2 && step_events(world).contacts_removed.length == 0);

    // next step: the pair is found again and only one manifold is touched; the other is swept as stale, reported now
    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 1 && world.pairs.colliding_pairs[0].contact_index == index);
    world.contacts.frame_stamp++;
    Manifold *kept = contacts::find_manifold(world.contacts, contact, 0, 0);
    CHECK(ctx, kept != nullptr);
    kept->last_processed_frame = world.contacts.frame_stamp;
    CHECK(ctx, contacts::find_manifold(world.contacts, contact, 1, 0) != nullptr);
    contacts::remove_stale_manifolds(world.events.contact_ends, world.contacts, contact, world.events);
    CHECK(ctx, contact.manifold_count == 1);
    CHECK(ctx, contacts::find_manifold(world.contacts, contact, 1, 0) == nullptr);
    CHECK(ctx, step_events(world).contacts_removed.length == 1 && removed_event_is(step_events(world).contacts_removed[0], a, b, 1, 0));

    // the ball falls asleep: the contact is not emitted, and keeps its manifold for the wake
    step_events(world).contacts_removed.length = 0;
    rigid_body::sleep(world, ball);
    find_pairs(world);
    CHECK(ctx, world.contacts.contact_count == 1 && world.pairs.colliding_pairs.length == 0);
    CHECK(ctx, contact.manifold_count == 1 && active_contact_count(world.contacts) == 1);
    CHECK(ctx, step_events(world).contacts_removed.length == 0);
    CHECK(ctx, world.contacts.pending_contact_removed.length == 0);

    // woken, the contact is emitted again with its manifold; then the ball is removed: the purge queues the removal for the next step
    rigid_body::wake(world, ball);
    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 1 && world.pairs.colliding_pairs[0].contact_index == index);
    CHECK(ctx, contact.manifold_count == 1);
    contacts::purge_body_contacts(world.contacts, world.bodies, world.islands, *bodies::get(world.bodies, ball), world.events);
    broadphase::remove_body(world.broadphase, bodies::get(world.bodies, ball));
    // a removed body's contact holds no id
    const BodyId id_a = a;
    const BodyId id_b = b;
    rigid_body::remove(world, ball);
    CHECK(ctx, world.contacts.contact_count == 0 && active_contact_count(world.contacts) == 0);
    CHECK(ctx, step_events(world).contacts_removed.length == 0 && world.contacts.pending_contact_removed.length == 5);

    // the next step's flush reports it, with the removed body's id
    contacts::flush_pending_contact_removed(world.contacts, world.events);
    CHECK(ctx, step_events(world).contacts_removed.length == 1 && removed_event_is(step_events(world).contacts_removed[0], id_a, id_b, 0, 0));
    CHECK(ctx, world.contacts.pending_contact_removed.length == 0);

    // a flush with nothing queued reports nothing
    contacts::flush_pending_contact_removed(world.contacts, world.events);
    CHECK(ctx, step_events(world).contacts_removed.length == 1);

    release_scene(scene);
}

void test_contacts_stamp_wrap_revalidates_pairs_and_expires_sleeping_stamps(TestCtx &ctx) {
    Scene scene = make_scene();
    World &world = *scene.world;
    make_body(scene, {0, -1, 0}, MotionType::STATIC);
    const BodyId ball = make_body(scene, {0, 0.9f, 0});
    world::step(world, 1.0f / 60.0f);
    rigid_body::sleep(world, ball);
    const uint32_t island = bodies::get(world.bodies, ball)->island.island;
    CHECK(ctx, world.islands.list[island].awake_stamp == 1);
    CHECK(ctx, world.contacts.contacts[0].manifold_count == 1);

    world.contacts.frame_stamp = UINT32_MAX;
    world.islands.stamp = UINT32_MAX;
    make_body(scene, {10, 0, 0}, MotionType::STATIC);
    make_body(scene, {10, 1.9f, 0});
    step_events(world).reject_pair = [](EventLog &, const PairEvent &) { return true; };
    world::step(world, 1.0f / 60.0f);

    CHECK(ctx, step_events(world).pairs.length == 1);
    CHECK(ctx, step_events(world).contacts_added.length == 0);
    CHECK(ctx, world.contacts.frame_stamp == 1 && world.islands.stamp == 1);
    CHECK(ctx, world.islands.list[island].awake_stamp == 0);
    const Contacts::Contact &sleeping = world.contacts.contacts[0];
    CHECK(ctx, sleeping.collided_frame == 0 && sleeping.manifold_count == 1);
    CHECK(ctx, contacts::manifolds_of(world.contacts, sleeping)[0].last_processed_frame == 0);
    release_scene(scene);
}
