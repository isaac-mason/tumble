#include "tumble/physics/pairs.h"
#include "physics/event_log.h"

#include "tumble/physics/body/sleep.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/dispatch.h"
#include "tumble/physics/world.h"
#include "test.h"
#include "test_math.h"


namespace {

constexpr float SPEC = 0.02f;

/** a world over `settings`, which it releases */
World &make_world(WorldSettings &settings) {
    World *world = world::create(settings);
    step_events(*world);
    return *world;
}

/** a world with a single object layer that collides with itself */
World &make_single_layer_world(uint32_t &layer) {
    WorldSettings settings = world_settings::create();
    layer = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, layer, layer);
    return make_world(settings);
}

void release_world(World &world) { world::destroy(&world); }

struct BoxOptions {
    MotionType motion_type = MotionType::DYNAMIC;
    bool sensor = false;
    bool collide_kinematic_vs_non_dynamic = false;
    uint64_t user_data = 0;
};

BodyId add_body(World &world, Shape *shape, uint32_t layer, const Float3 &position, const BoxOptions &options = {}) {
    return rigid_body::create(world,
                                         {.shape = shape,
                                          .object_layer = layer,
                                          .motion_type = options.motion_type,
                                          .user_data = options.user_data,
                                          .position = vec3f::load(position),
                                          .sensor = options.sensor,
                                          .collide_kinematic_vs_non_dynamic = options.collide_kinematic_vs_non_dynamic,
                                          .mass = options.motion_type == MotionType::DYNAMIC ? 1.0f : -1.0f});
}

/** the pair phase alone, with this file's speculative distance */
void find_pairs(World &world) {
    pairs::discover_pairs(world, SPEC);
    pairs::add_found_pairs(world.pairs, world.contacts, world.bodies);
    pairs::sweep_pairs(world, SPEC);
    pairs::apply_contact_changes(world);
}

/** whether the emitted pairs hold (a, b) in either order */
bool emitted(const World &world, BodyId a_id, BodyId b_id) {
    const RigidBody *a = bodies::get(world.bodies, a_id);
    const RigidBody *b = bodies::get(world.bodies, b_id);
    for (uint32_t i = 0; i < world.pairs.colliding_pairs.length; i++) {
        const int32_t x = (int32_t)world.pairs.colliding_pairs[i].body_index_a;
        const int32_t y = (int32_t)world.pairs.colliding_pairs[i].body_index_b;
        if ((x == (int32_t)a->index && y == (int32_t)b->index) || (x == (int32_t)b->index && y == (int32_t)a->index)) return true;
    }
    return false;
}

/** the number of records in the body's intrusive pair list */
uint32_t pair_list_length(const World &world, BodyId body_id) {
    uint32_t count = 0;
    int32_t edge_key = bodies::get(world.bodies, body_id)->head_pair_key;
    while (edge_key != contacts::INVALID_CONTACT_KEY) {
        count++;
        const int32_t record = contacts::edge_contact(edge_key);
        const int32_t side = contacts::edge_side(edge_key);
        edge_key = world.contacts.contacts[(uint32_t)record].edges[side].next;
    }
    return count;
}

struct PairBodySpec {
    MotionType motion_type;
    bool sleeping;
    bool sensor;
    bool opt_in;
};

/** the pair-reporting contract, written from the intended behaviour, not from the implementation */
bool reference_should_report(const PairBodySpec &a, const PairBodySpec &b, bool layers_collide) {
    // at least one body must query the broadphase (awake and non-static)
    const bool queries_a = a.motion_type != MotionType::STATIC && !a.sleeping;
    const bool queries_b = b.motion_type != MotionType::STATIC && !b.sleeping;
    if (!queries_a && !queries_b) return false;

    // object layer pair table must allow the pair
    if (!layers_collide) return false;

    // motion type / sensor gate: opt-in, or a dynamic body, or kinematic-meets-sensor
    return a.opt_in || b.opt_in || a.motion_type == MotionType::DYNAMIC || b.motion_type == MotionType::DYNAMIC ||
           (a.motion_type == MotionType::KINEMATIC && b.sensor) || (b.motion_type == MotionType::KINEMATIC && a.sensor);
}

uint32_t run_combo(Shape *shape, const PairBodySpec &a, const PairBodySpec &b, bool layers_collide) {
    WorldSettings settings = world_settings::create();
    const uint32_t broadphase_layer = world_settings::add_broadphase_layer(settings);
    const uint32_t layer_a = world_settings::add_object_layer(settings, broadphase_layer);
    const uint32_t layer_b = world_settings::add_object_layer(settings, broadphase_layer);
    if (layers_collide) world_settings::enable_collision(settings, layer_a, layer_b);
    World &world = make_world(settings);

    const BodyId body_a = add_body(world, shape, layer_a, {0, 0, 0}, {a.motion_type, a.sensor, a.opt_in});
    const BodyId body_b = add_body(world, shape, layer_b, {0.4f, 0, 0}, {b.motion_type, b.sensor, b.opt_in});
    if (a.sleeping) rigid_body::sleep(world, body_a);
    if (b.sleeping) rigid_body::sleep(world, body_b);

    find_pairs(world);
    const uint32_t count = world.pairs.colliding_pairs.length;
    release_world(world);
    return count;
}

}  // namespace

void test_pairs_edge_keys(TestCtx &ctx) {
    CHECK(ctx, contacts::edge_key(0, 0) == 0 && contacts::edge_key(0, 1) == 1 && contacts::edge_key(5, 1) == 11);
    CHECK(ctx, contacts::edge_contact(contacts::edge_key(123, 1)) == 123);
    CHECK(ctx, contacts::edge_side(contacts::edge_key(123, 1)) == 1);
    CHECK(ctx, contacts::edge_side(contacts::edge_key(123, 0)) == 0);
}

void test_pairs_reporting_truth_table(TestCtx &ctx) {
    dispatch::init();
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});

    const MotionType motion_types[] = {MotionType::STATIC, MotionType::KINEMATIC, MotionType::DYNAMIC};
    uint32_t combos = 0;
    uint32_t mismatches = 0;
    for (MotionType motion_a : motion_types) {
        for (MotionType motion_b : motion_types) {
            for (uint32_t bits = 0; bits < 128; bits++) {
                const PairBodySpec a = {motion_a, (bits & 1) != 0, (bits & 4) != 0, (bits & 16) != 0};
                const PairBodySpec b = {motion_b, (bits & 2) != 0, (bits & 8) != 0, (bits & 32) != 0};
                const bool layers_collide = (bits & 64) != 0;
                // sleeping is only reachable for dynamic bodies
                if ((a.sleeping && motion_a != MotionType::DYNAMIC) || (b.sleeping && motion_b != MotionType::DYNAMIC)) continue;

                const uint32_t expected = reference_should_report(a, b, layers_collide) ? 1 : 0;
                if (run_combo(shape, a, b, layers_collide) != expected) mismatches++;
                combos++;
            }
        }
    }
    CHECK(ctx, mismatches == 0);
    CHECK(ctx, combos > 500);

    shape = nullptr;
}

void test_pairs_cluster_records_and_events(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});

    // three mutually overlapping boxes and a fourth far away
    const BodyId a = add_body(world, shape, layer, {0, 0, 0}, {.user_data = 101});
    const BodyId b = add_body(world, shape, layer, {0.4f, 0, 0}, {.user_data = 102});
    const BodyId c = add_body(world, shape, layer, {0.2f, 0.4f, 0}, {.user_data = 103});
    const BodyId far = add_body(world, shape, layer, {20, 0, 0}, {.user_data = 104});
    CHECK(ctx, world.pairs.moved.length == 4 && bodies::get(world.bodies, a)->in_move_set && bodies::get(world.bodies, far)->in_move_set);

    find_pairs(world);

    // one record and one emitted pair per overlapping pair; the move set consumed
    CHECK(ctx, world.contacts.contact_count == 3 && world.pairs.colliding_pairs.length == 3);
    CHECK(ctx, emitted(world, a, b) && emitted(world, a, c) && emitted(world, b, c));
    CHECK(ctx, pair_list_length(world, a) == 2 && pair_list_length(world, b) == 2 && pair_list_length(world, c) == 2);
    CHECK(ctx, pair_list_length(world, far) == 0);
    CHECK(ctx, world.pairs.moved.length == 0 && !bodies::get(world.bodies, a)->in_move_set && !bodies::get(world.bodies, far)->in_move_set);

    // each emitted pair names its record and its bodies
    int32_t records[3];
    for (uint32_t i = 0; i < world.pairs.colliding_pairs.length; i++) {
        const Pairs::CollidingPair &pair = world.pairs.colliding_pairs[i];
        const RigidBody *record_a = world.bodies.pool[pair.body_index_a];
        const RigidBody *record_b = world.bodies.pool[pair.body_index_b];
        records[i] = pair.contact_index;
        CHECK(ctx, pair.contact_index == contacts::find_contact(world.contacts, *record_a, *record_b));
        CHECK(ctx, record_a->user_data >= 101 && record_a->user_data <= 103 && record_b->user_data >= 101 && record_b->user_data <= 103);
    }

    // the next step finds the same records, and none new
    find_pairs(world);
    CHECK(ctx, world.contacts.contact_count == 3 && world.pairs.colliding_pairs.length == 3);
    for (uint32_t i = 0; i < world.pairs.colliding_pairs.length; i++) CHECK(ctx, world.pairs.colliding_pairs[i].contact_index == records[i]);

    BodyId sleepers[5];
    for (uint32_t i = 0; i < 5; i++) sleepers[i] = add_body(world, shape, layer, {30, 0, 0});
    find_pairs(world);
    for (uint32_t i = 0; i < 5; i++) rigid_body::sleep(world, sleepers[i]);
    find_pairs(world);
    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 3);
    for (uint32_t i = 0; i < 3; i++) CHECK(ctx, world.pairs.colliding_pairs[i].contact_index == records[i]);

    release_world(world);
    shape = nullptr;
}

void test_pairs_record_survives_while_overlapping(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});

    const BodyId a = add_body(world, shape, layer, {0, 0, 0});
    const BodyId b = add_body(world, shape, layer, {0.4f, 0, 0});
    find_pairs(world);
    const int32_t record = contacts::find_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    CHECK(ctx, record != contacts::INVALID_CONTACT_KEY && world.contacts.contact_count == 1);

    // b slides along y, escaping its fat leaf more than once, while the boxes keep overlapping: the same record, every step
    bool same_record = true;
    bool escaped = false;
    for (uint32_t step = 1; step <= 20; step++) {
        rigid_body::set_position(world, b, vec3f::make(0.4f, 0.04f * (float)step, 0), false);
        escaped = escaped || bodies::get(world.bodies, b)->in_move_set;
        find_pairs(world);
        same_record = same_record && world.contacts.contact_count == 1 && contacts::find_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b)) == record &&
                      contacts::find_contact(world.contacts, *bodies::get(world.bodies, b), *bodies::get(world.bodies, a)) == record && world.pairs.colliding_pairs.length == 1 &&
                      world.pairs.colliding_pairs.length == 1 && world.pairs.colliding_pairs[0].contact_index == record;
    }
    CHECK(ctx, escaped);
    CHECK(ctx, same_record);

    // once they part beyond the fat boxes the record goes
    rigid_body::set_position(world, b, vec3f::make(5, 0, 0), false);
    find_pairs(world);
    CHECK(ctx, world.contacts.contact_count == 0 && world.pairs.colliding_pairs.length == 0 && world.pairs.colliding_pairs.length == 0);
    CHECK(ctx, bodies::get(world.bodies, a)->head_pair_key == contacts::INVALID_CONTACT_KEY && bodies::get(world.bodies, b)->head_pair_key == contacts::INVALID_CONTACT_KEY);

    release_world(world);
    shape = nullptr;
}

void test_pairs_persist_through_sleep(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});

    const BodyId a = add_body(world, shape, layer, {0, 0, 0});
    const BodyId b = add_body(world, shape, layer, {0.4f, 0, 0});

    // the first pass discovers and emits the pair, and the record persists
    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 1 && world.contacts.contact_count == 1);

    // both asleep: the record persists but is not emitted (both have INACTIVE_BODY_INDEX)
    rigid_body::sleep(world, a);
    rigid_body::sleep(world, b);
    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 0 && world.contacts.contact_count == 1 && world.contacts.awake_contacts[0] == 0);

    // waking one (without moving it) re-emits the persisted pair
    rigid_body::wake(world, a);
    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 1 && world.contacts.awake_contacts[0] == 1);

    release_world(world);
    shape = nullptr;
}

void test_pairs_teleport_sleeping_destroys_record(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});

    const BodyId a = add_body(world, shape, layer, {0, 0, 0});
    const BodyId b = add_body(world, shape, layer, {0.4f, 0, 0});
    find_pairs(world);
    CHECK(ctx, world.contacts.contact_count == 1);

    rigid_body::sleep(world, a);
    rigid_body::sleep(world, b);
    find_pairs(world);
    CHECK(ctx, world.contacts.contact_count == 1 && world.pairs.colliding_pairs.length == 0);

    // a sleeping body teleported away without waking: the moved flag routes the pair past the sleeping-pair skip, so the
    // separated record is destroyed this step
    rigid_body::set_position(world, a, vec3f::make(100, 0, 0), false);
    find_pairs(world);
    CHECK(ctx, world.contacts.contact_count == 0);
    CHECK(ctx, world.contacts.free_indices.length == 1 && world.contacts.contacts[0].body_index[0] == contacts::INVALID_CONTACT_KEY);

    release_world(world);
    shape = nullptr;
}

void test_pairs_teleport_sleeping_discovers_pair(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});

    const BodyId a = add_body(world, shape, layer, {0, 0, 0});
    const BodyId b = add_body(world, shape, layer, {50, 0, 0});
    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 0 && world.contacts.contact_count == 0);
    rigid_body::sleep(world, a);
    rigid_body::sleep(world, b);

    // a sleeping body teleported onto another without waking still discovers the overlap
    rigid_body::set_position(world, a, vec3f::make(50.4f, 0, 0), false);
    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 0 && world.contacts.contact_count == 1);

    // waking one emits it
    rigid_body::wake(world, a);
    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 1);

    release_world(world);
    shape = nullptr;
}

void test_pairs_removal_purges(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});

    const BodyId a = add_body(world, shape, layer, {0, 0, 0});
    const BodyId b = add_body(world, shape, layer, {0.4f, 0, 0});
    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 1 && world.contacts.contact_count == 1);

    // removing one body of the pair purges its record from both lists
    rigid_body::remove(world, b);
    CHECK(ctx, world.contacts.contact_count == 0 && bodies::get(world.bodies, a)->head_pair_key == contacts::INVALID_CONTACT_KEY);

    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 0 && world.pairs.colliding_pairs.length == 0);
    CHECK(ctx, world.bodies.sequences[bodies::get(world.bodies, a)->index] != bodies::SLOT_FREE);

    // a body marked moved and then removed in the same step is skipped by discovery
    const BodyId c = add_body(world, shape, layer, {-0.4f, 0, 0});
    rigid_body::remove(world, c);
    find_pairs(world);
    CHECK(ctx, world.contacts.contact_count == 0 && world.pairs.moved.length == 0);

    release_world(world);
    shape = nullptr;
}

void test_pairs_recycled_bodies_stay_distinct(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});

    // recycle three slots so the ids carry sequences above the index bits
    BodyId scratch[3] = {add_body(world, shape, layer, {100, 0, 0}), add_body(world, shape, layer, {103, 0, 0}),
                             add_body(world, shape, layer, {106, 0, 0})};
    for (const BodyId body : scratch) rigid_body::remove(world, body);

    // all three pairwise overlapping: three distinct pairs
    BodyId cluster[3] = {add_body(world, shape, layer, {0, 0, 0}), add_body(world, shape, layer, {0.4f, 0, 0}),
                             add_body(world, shape, layer, {-0.4f, 0, 0})};
    bool high_ids = true;
    for (const BodyId body : cluster) high_ids = high_ids && body > body_id::MAX_BODY_INDEX;
    CHECK(ctx, high_ids);

    find_pairs(world);
    CHECK(ctx, world.contacts.contact_count == 3 && world.pairs.colliding_pairs.length == 3);

    release_world(world);
    shape = nullptr;
}

void test_pairs_hub_with_spokes(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> hub_shape = box::create({.half_extents = vec3f::splat(0.5f)});
    Ref<Shape> spoke_shape = box::create({.half_extents = vec3f::splat(0.1f)});

    const BodyId hub = add_body(world, hub_shape, layer, {0, 0, 0});
    // four spokes overlapping only the hub, pairwise far apart even with fat margins: one record each
    BodyId spokes[4] = {add_body(world, spoke_shape, layer, {0.58f, 0, 0}), add_body(world, spoke_shape, layer, {-0.58f, 0, 0}),
                            add_body(world, spoke_shape, layer, {0, 0.58f, 0}), add_body(world, spoke_shape, layer, {0, -0.58f, 0})};

    find_pairs(world);
    CHECK(ctx, world.contacts.contact_count == 4 && world.pairs.colliding_pairs.length == 4 && pair_list_length(world, hub) == 4);

    // removing two spokes unlinks their records from the hub's list (one the head, one interior)
    rigid_body::remove(world, spokes[0]);
    rigid_body::remove(world, spokes[1]);
    CHECK(ctx, world.contacts.contact_count == 2 && pair_list_length(world, hub) == 2 && world.contacts.free_indices.length == 2);

    find_pairs(world);
    CHECK(ctx, world.pairs.colliding_pairs.length == 2 && emitted(world, hub, spokes[2]) && emitted(world, hub, spokes[3]));

    // a new overlapping body reuses a freed record slot
    const uint32_t record_slots = world.contacts.contacts.length;
    const BodyId replacement = add_body(world, spoke_shape, layer, {0.58f, 0, 0});
    find_pairs(world);
    CHECK(ctx, world.contacts.contact_count == 3 && world.pairs.colliding_pairs.length == 3 && emitted(world, hub, replacement));
    CHECK(ctx, world.contacts.contacts.length == record_slots && world.contacts.free_indices.length == 1);
    CHECK(ctx, pair_list_length(world, hub) == 3);

    release_world(world);
    hub_shape = nullptr;
    spoke_shape = nullptr;
}

void test_pairs_pose_cache(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});

    const BodyId a = add_body(world, shape, layer, {0, 0, 0});
    const BodyId b = add_body(world, shape, layer, {0.4f, 0, 0});
    const int32_t record = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    const Contacts::PoseCache &cache = world.contacts.contacts[(uint32_t)record].pose_cache;
    CHECK(ctx, !cache.valid && world.contacts.contacts[(uint32_t)record].manifold_count == 0);

    bodies::sim(world.bodies, *bodies::get(world.bodies, a)).quaternion = quatf::make(0, 0, 0.6f, 0.8f);
    contacts::set_cache(world.contacts, world.bodies, record, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b), true);
    CHECK(ctx, cache.valid);
    CHECK(ctx, near3(cache.relative_position, 0.112f, -0.384f, 0.0f, 1e-5f));
    CHECK(ctx, cache.relative_rotation.z == -0.6f && cache.relative_rotation.w == 0.8f);
    CHECK(ctx, cache.rotation_a.z == 0.6f && cache.rotation_b.w == 1.0f);

    // a reused record starts invalid
    rigid_body::remove(world, b);
    const BodyId c = add_body(world, shape, layer, {0.4f, 0, 0});
    const int32_t reused = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, c));
    CHECK(ctx, reused == record && !world.contacts.contacts[(uint32_t)reused].pose_cache.valid);
    CHECK(ctx, contacts::find_contact(world.contacts, *bodies::get(world.bodies, c), *bodies::get(world.bodies, a)) == reused);

    release_world(world);
    shape = nullptr;
}

static Quatf turned(float degrees) { return quatf::set_axis_angle(vec3f::make(0, 0, 1), degrees * 3.14159265f / 180.0f); }

void test_pairs_recycle_within_the_distance(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});
    const BodyId a = add_body(world, shape, layer, {0, 0, 0});
    const BodyId b = add_body(world, shape, layer, {1, 0, 0});
    const int32_t record = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    contacts::set_cache(world.contacts, world.bodies, record, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b), true);
    const Contacts::PoseCache &cache = world.contacts.contacts[(uint32_t)record].pose_cache;

    CHECK(ctx, contacts::can_recycle(cache, world.bodies, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b), 0.05f));
    bodies::sim(world.bodies, *bodies::get(world.bodies, b)).position = vec3f::make(1.04f, 0, 0);
    CHECK(ctx, contacts::can_recycle(cache, world.bodies, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b), 0.05f));
    bodies::sim(world.bodies, *bodies::get(world.bodies, b)).position = vec3f::make(1, 0, 0);
    bodies::sim(world.bodies, *bodies::get(world.bodies, b)).quaternion = turned(3.0f);
    CHECK(ctx, contacts::can_recycle(cache, world.bodies, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b), 0.05f));
    CHECK(ctx, !contacts::can_recycle(cache, world.bodies, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b), 0.0f));

    release_world(world);
    shape = nullptr;
}

void test_pairs_recycle_rejects_translation_turn_and_slack(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> shape = box::create({.half_extents = vec3f::splat(0.5f)});
    const BodyId a = add_body(world, shape, layer, {0, 0, 0});
    const BodyId b = add_body(world, shape, layer, {1, 0, 0});
    const int32_t record = contacts::create_contact(world.contacts, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b));
    contacts::set_cache(world.contacts, world.bodies, record, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b), true);
    const Contacts::PoseCache &cache = world.contacts.contacts[(uint32_t)record].pose_cache;

    // the relative translation past the distance
    bodies::sim(world.bodies, *bodies::get(world.bodies, b)).position = vec3f::make(1.06f, 0, 0);
    CHECK(ctx, !contacts::can_recycle(cache, world.bodies, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b), 0.05f));

    // both bodies turned 11 degrees together: no relative motion, but each turned past 10 degrees
    bodies::sim(world.bodies, *bodies::get(world.bodies, b)).position = vec3f::make(1, 0, 0);
    bodies::sim(world.bodies, *bodies::get(world.bodies, a)).quaternion = turned(11.0f);
    bodies::sim(world.bodies, *bodies::get(world.bodies, b)).quaternion = turned(11.0f);
    bodies::sim(world.bodies, *bodies::get(world.bodies, b)).position = vec3f::transform_quat(vec3f::make(1, 0, 0), rigid_body::get_quaternion(world, a));
    CHECK(ctx, !contacts::can_recycle(cache, world.bodies, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b), 0.05f));

    // a turn that fits alone does not once the translation has used up the slack
    bodies::sim(world.bodies, *bodies::get(world.bodies, a)).quaternion = quatf::identity();
    bodies::sim(world.bodies, *bodies::get(world.bodies, b)).quaternion = turned(3.0f);
    bodies::sim(world.bodies, *bodies::get(world.bodies, b)).position = vec3f::make(1.03f, 0, 0);
    CHECK(ctx, !contacts::can_recycle(cache, world.bodies, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b), 0.05f));

    // a turn swept across the bodies' extents
    bodies::sim(world.bodies, *bodies::get(world.bodies, b)).position = vec3f::make(1, 0, 0);
    bodies::sim(world.bodies, *bodies::get(world.bodies, b)).quaternion = turned(5.0f);
    CHECK(ctx, !contacts::can_recycle(cache, world.bodies, *bodies::get(world.bodies, a), *bodies::get(world.bodies, b), 0.05f));

    release_world(world);
    shape = nullptr;
}

/** a box resting on a static floor, awake, its contact recycled from step to step */
static BodyId resting_box(World &world, uint32_t layer, Ref<Shape> &floor_shape, Ref<Shape> &box_shape, BodyId &floor) {
    floor_shape = box::create({.half_extents = vec3f::make(5.0f, 0.5f, 5.0f)});
    box_shape = box::create({.half_extents = vec3f::splat(0.5f)});
    floor = rigid_body::create(world, {.shape = floor_shape, .object_layer = layer, .motion_type = MotionType::STATIC,
                                       .position = vec3f::make(0, -0.5f, 0), .friction = 0.5f});
    const BodyId box = rigid_body::create(world, {.shape = box_shape, .object_layer = layer, .motion_type = MotionType::DYNAMIC,
                                                .position = vec3f::make(0, 0.5f, 0), .friction = 0.5f, .allow_sleeping = false,
                                                .mass = 1.0f});
    for (int i = 0; i < 60; i++) world::step(world, 1.0f / 60.0f);
    return box;
}

void test_pairs_recycled_contact_takes_a_new_friction_next_step(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> floor_shape, box_shape;
    BodyId floor;
    const BodyId box = resting_box(world, layer, floor_shape, box_shape, floor);
    CHECK(ctx, world.contact_constraints.rows.length == 1);
    CHECK_NEAR(ctx, contact_constraints::manifold_of(world.contact_constraints, world.contacts, 0).friction, 0.5f, 1e-6f);
    CHECK(ctx, contact_constraints::contact_of(world.contact_constraints, world.contacts, 0).pose_cache.valid);

    rigid_body::set_friction(world, box, 0.0f);
    world::step(world, 1.0f / 60.0f);
    CHECK(ctx, world.contact_constraints.rows.length == 1);
    CHECK_NEAR(ctx, contact_constraints::manifold_of(world.contact_constraints, world.contacts, 0).friction, 0.0f, 1e-6f);

    rigid_body::set_friction(world, box, 0.5f);
    rigid_body::set_friction_combine_mode(world, floor, MaterialCombineMode::MAX);
    rigid_body::set_friction_combine_mode(world, box, MaterialCombineMode::MAX);
    rigid_body::set_friction(world, floor, 0.9f);
    world::step(world, 1.0f / 60.0f);
    CHECK_NEAR(ctx, contact_constraints::manifold_of(world.contact_constraints, world.contacts, 0).friction, 0.9f, 1e-6f);

    release_world(world);
    floor_shape = nullptr;
    box_shape = nullptr;
}

void test_pairs_recycled_contact_takes_a_new_restitution_next_step(TestCtx &ctx) {
    dispatch::init();
    uint32_t layer;
    World &world = make_single_layer_world(layer);
    Ref<Shape> floor_shape, box_shape;
    BodyId floor;
    resting_box(world, layer, floor_shape, box_shape, floor);
    CHECK(ctx, world.contact_constraints.rows.length == 1);
    CHECK_NEAR(ctx, contact_constraints::manifold_of(world.contact_constraints, world.contacts, 0).restitution, 0.0f, 1e-6f);

    rigid_body::set_restitution(world, floor, 0.4f);
    world::step(world, 1.0f / 60.0f);
    CHECK_NEAR(ctx, contact_constraints::manifold_of(world.contact_constraints, world.contacts, 0).restitution, 0.4f, 1e-6f);

    const WorldMaterial material = {0.7f, 0.1f};
    world::set_materials(world, &material, 1);
    rigid_body::set_restitution(world, floor, 0.0f);
    world::step(world, 1.0f / 60.0f);
    CHECK_NEAR(ctx, contact_constraints::manifold_of(world.contact_constraints, world.contacts, 0).restitution, 0.0f, 1e-6f);

    release_world(world);
    floor_shape = nullptr;
    box_shape = nullptr;
}
