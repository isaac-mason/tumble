#include "physics/world_test_scene.h"
#include "physics/recording_listener.h"
#include "tumble/math/scalar.h"
#include "tumble/physics/islands.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/shapes/static_compound.h"
#include "tumble/physics/shapes/triangle_mesh.h"
#include "test.h"

namespace {

struct Hash {
    uint32_t value = 2166136261u;

    void word(uint32_t w) {
        for (int i = 0; i < 4; i++) {
            value ^= (w >> (i * 8)) & 0xffu;
            value *= 16777619u;
        }
    }
    void real(float f) { word(f != f ? 0x7fc00000u : __builtin_bit_cast(uint32_t, f)); }
    void vec3(Vec3f v) {
        real(vec3f::x(v));
        real(vec3f::y(v));
        real(vec3f::z(v));
    }
    void quat(Quatf q) {
        real(quatf::x(q));
        real(quatf::y(q));
        real(quatf::z(q));
        real(quatf::w(q));
    }
    void links(const IslandLinks &links) {
        word(links.island);
        word(links.prev);
        word(links.next);
    }
    void list(const IslandList &list) {
        word(list.head);
        word(list.tail);
        word(list.count);
    }
};

Shape *make_grid_floor() {
    constexpr uint32_t CELLS = 8;
    constexpr uint32_t SIDE = CELLS + 1;
    static float positions[SIDE * SIDE * 3];
    static uint32_t indices[CELLS * CELLS * 6];
    for (uint32_t z = 0; z < SIDE; z++) {
        for (uint32_t x = 0; x < SIDE; x++) {
            float *p = positions + (z * SIDE + x) * 3;
            p[0] = 2.0f * (float)x - (float)CELLS;
            p[1] = 0.15f * scalar::sin(1.3f * (float)x) * scalar::cos(0.9f * (float)z);
            p[2] = 2.0f * (float)z - (float)CELLS;
        }
    }
    uint32_t *index = indices;
    for (uint32_t z = 0; z < CELLS; z++) {
        for (uint32_t x = 0; x < CELLS; x++) {
            const uint32_t corner = z * SIDE + x;
            const uint32_t quad[6] = {corner, corner + SIDE, corner + 1, corner + 1, corner + SIDE, corner + SIDE + 1};
            for (uint32_t k = 0; k < 6; k++) *index++ = quad[k];
        }
    }
    TriangleMeshShapeSettings settings;
    settings.positions = positions;
    settings.num_positions = SIDE * SIDE;
    settings.indices = indices;
    settings.num_indices = CELLS * CELLS * 6;
    return triangle_mesh::create(settings);
}

Shape *make_pen() {
    Ref<Shape> wall_x = box::create({.half_extents = vec3f::make(0.2f, 1.0f, 3.0f)});
    Ref<Shape> wall_z = box::create({.half_extents = vec3f::make(3.0f, 1.0f, 0.2f)});
    const CompoundShapeSettings::Child children[4] = {
        {vec3f::make(-3.0f, 1.0f, 0.0f), quatf::identity(), wall_x},
        {vec3f::make(3.0f, 1.0f, 0.0f), quatf::identity(), wall_x},
        {vec3f::make(0.0f, 1.0f, -3.0f), quatf::identity(), wall_z},
        {vec3f::make(0.0f, 1.0f, 3.0f), quatf::identity(), wall_z},
    };
    return static_compound::create({.children = children, .num_children = 4});
}

Shape *make_dynamic_compound() {
    Ref<Shape> long_box = box::create({.half_extents = vec3f::make(0.6f, 0.2f, 0.2f)});
    Ref<Shape> ball = sphere::create({.radius = 0.3f});
    const CompoundShapeSettings::Child children[2] = {
        {vec3f::zero(), quatf::identity(), long_box},
        {vec3f::make(0.5f, 0.3f, 0.0f), quatf::identity(), ball},
    };
    return compound::create({.children = children, .num_children = 2});
}

struct Scene {
    WorldScene world_scene;
    BodyId wanderer;
    BodyId doomed;
};

BodyId add_dynamic(Scene &scene, Shape *shape, const Float3 &position, bool observes) {
    RigidBodySettings settings = body_settings(shape, scene.world_scene.moving, MotionType::DYNAMIC, position);
    settings.observes_contacts = observes;
    return rigid_body::create(*scene.world_scene.world, settings);
}

void *run_task_now(Task task, void *task_context, void *) {
    task(task_context);
    return nullptr;
}

void finish_task_that_ran(void *, void *) {}

Scene make_scene(uint32_t worker_count) {
    dispatch::init();
    Scene scene = {};
    WorldSettings settings = make_world_test_settings(scene.world_scene.moving, scene.world_scene.not_moving);
    scene.world_scene.world = world::create(settings);
    world::set_worker_count(*scene.world_scene.world, worker_count);
    scene.world_scene.world->settings.tasks.enqueue_task = run_task_now;
    scene.world_scene.world->settings.tasks.finish_task = finish_task_that_ran;
    WorldScene &w = scene.world_scene;
    add_body(w, make_grid_floor(), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    add_body(w, make_pen(), MotionType::STATIC, {0.0f, 0.0f, 0.0f});
    for (uint32_t i = 0; i < 36; i++) {
        const float x = 0.9f * (float)(i % 6) - 2.2f;
        const float z = 0.9f * (float)((i / 6) % 6) - 2.2f;
        const float y = 0.6f + 1.1f * (float)(i / 12);
        const Float3 position = {x + 0.03f * (float)(i % 5), y, z - 0.04f * (float)(i % 3)};
        Shape *shape;
        switch (i % 4) {
            case 0: shape = box::create({.half_extents = vec3f::make(0.4f, 0.3f, 0.35f)}); break;
            case 1: shape = sphere::create({.radius = 0.35f}); break;
            case 2: shape = capsule::create({.half_height_of_cylinder = 0.25f, .radius = 0.25f}); break;
            default: shape = make_dynamic_compound(); break;
        }
        const BodyId id = add_dynamic(scene, shape, position, i % 3 != 0);
        if (i == 7) scene.wanderer = id;
        if (i == 20) scene.doomed = id;
    }
    for (uint32_t i = 0; i < 6; i++) {
        add_dynamic(scene, box::create({.half_extents = vec3f::splat(0.45f)}), {5.0f + 0.04f * (float)i, 0.5f + 0.95f * (float)i, 5.0f}, true);
    }
    for (uint32_t i = 0; i < 2 * 14 * 14; i++) {
        const uint32_t layer = i / (14 * 14);
        const float x = -6.5f + (float)(i % 14) + 0.3f * (float)layer;
        const float z = -6.5f + (float)((i / 14) % 14) + 0.2f * (float)layer;
        if (x > -3.7f && x < 3.7f && z > -3.7f && z < 3.7f) continue;
        const Float3 position = {x + 0.02f * (float)(i % 4), 0.5f + 0.05f * (float)(i % 3) + (i % 7 == 0 ? 1.0f : 0.0f) + 1.0f * (float)layer, z};
        Shape *shape = i % 3 == 0 ? (Shape *)sphere::create({.radius = 0.42f}) : (Shape *)box::create({.half_extents = vec3f::make(0.45f, 0.35f, 0.4f)});
        add_dynamic(scene, shape, position, i % 4 != 0);
    }
    return scene;
}

void hash_world(Hash &hash, const World &world) {
    const Bodies &bodies = world.bodies;
    for (uint32_t i = 0; i < bodies.pool.length; i++) {
        const RigidBody *body = bodies.pool[i];
        if (body == nullptr || body->set_index == solver_set::NONE) continue;
        hash.vec3(bodies::sim(bodies, *body).position);
        hash.quat(bodies::sim(bodies, *body).quaternion);
        hash.vec3(bodies::linear_velocity(bodies, *body));
        hash.vec3(bodies::angular_velocity(bodies, *body));
        hash.links(body->island);
        hash.word(bodies::is_sleeping(*body) ? 1u : 0u);
    }
    hash.word(bodies::awake_count(bodies));
    const Islands &islands = world.islands;
    for (uint32_t i = 0; i < islands.list.length; i++) {
        const Island &island = islands.list[i];
        hash.word(island.set_index);
        hash.list(island.bodies);
        hash.list(island.contacts);
        hash.list(island.joints);
    }
    const Contacts &contacts = world.contacts;
    hash.word(contacts.contact_count);
    for (uint32_t i = 0; i < contacts.contacts.length; i++) {
        if (contacts.contact_bodies[i] == contacts::FREE_CONTACT_BODIES) continue;
        hash.word(i);
        hash.word(contacts.contacts[i].manifold_count);
        hash.word(contacts.contacts[i].collided_frame);
        hash.links(contacts.contact_islands[i]);
        const Manifold *manifolds = contacts::manifolds_of(contacts, contacts.contacts[i]);
        for (uint32_t m = 0; m < contacts.contacts[i].manifold_count; m++) {
            hash.word(manifolds[m].point_count);
            hash.word(manifolds[m].began ? 1u : 0u);
            for (uint32_t p = 0; p < manifolds[m].point_count; p++) hash.real(manifolds[m].points[p].normal_impulse);
        }
    }
}

void hash_events(Hash &hash, const World &world) {
    const collections::Span<const ContactBeginEvent> begins = world::contact_begin_events(world);
    hash.word(begins.length);
    for (uint32_t i = 0; i < begins.length; i++) {
        hash.word(begins[i].body_id_a);
        hash.word(begins[i].body_id_b);
        hash.word(begins[i].sub_shape_id_a);
        hash.word(begins[i].sub_shape_id_b);
        hash.word((uint32_t)begins[i].contact_index);
    }
    const collections::Span<const ContactEndEvent> ends = world::contact_end_events(world);
    hash.word(ends.length);
    for (uint32_t i = 0; i < ends.length; i++) {
        hash.word(ends[i].body_id_a);
        hash.word(ends[i].body_id_b);
        hash.word(ends[i].sub_shape_id_a);
        hash.word(ends[i].sub_shape_id_b);
    }
}

constexpr uint32_t STEP_COUNT = 360;

struct Trace {
    collections::Array<uint32_t> step_hashes;
    uint32_t begins_seen;
    uint32_t ends_seen;
    bool used_every_worker;
    bool used_a_later_worker;
};

void act(Scene &scene, uint32_t step) {
    World &world = *scene.world_scene.world;
    if (step == 150) add_dynamic(scene, sphere::create({.radius = 0.5f}), {-1.0f, 3.0f, -1.0f}, true);
    if (step == 200) rigid_body::set_transform(world, scene.wanderer, vec3f::make(0.0f, 12.0f, 0.0f), quatf::identity(), true);
    if (step == 260) rigid_body::remove(world, scene.doomed);
    if (step == 300) rigid_body::set_linear_velocity(world, scene.wanderer, vec3f::make(4.0f, 0.0f, 1.0f));
}

Trace run(uint32_t worker_count, bool listening) {
    Scene scene = make_scene(worker_count);
    World &world = *scene.world_scene.world;
    RecordingListener recorder = {};
    if (listening) start_recording(recorder, world, 6, 9, true);
    Trace trace = {};
    for (uint32_t step = 0; step < STEP_COUNT; step++) {
        act(scene, step);
        step_world(world);
        Hash hash;
        hash_world(hash, world);
        hash_events(hash, world);
        if (listening) {
            const uint64_t calls = take_recorded_calls(recorder);
            hash.word((uint32_t)calls);
            hash.word((uint32_t)(calls >> 32));
        }
        trace.step_hashes.push(hash.value);
        trace.begins_seen += world::contact_begin_events(world).length;
        trace.ends_seen += world::contact_end_events(world).length;
    }
    trace.used_every_worker = true;
    trace.used_a_later_worker = false;
    for (uint32_t w = 0; w < world.workers.length; w++) {
        const bool used = world.workers[w].narrowphase.pair.points.capacity != 0;
        trace.used_every_worker = trace.used_every_worker && used;
        if (w != 0) trace.used_a_later_worker = trace.used_a_later_worker || used;
    }
    if (listening) stop_recording(recorder);
    release_world_scene(scene.world_scene);
    return trace;
}

void check_same_as_one_worker(TestCtx &ctx, uint32_t worker_count, bool listening) {
    const Trace one = run(1, listening);
    const Trace many = run(worker_count, listening);
    CHECK(ctx, one.step_hashes.length == STEP_COUNT && many.step_hashes.length == STEP_COUNT);
    uint32_t differing = 0;
    for (uint32_t i = 0; i < STEP_COUNT; i++) differing += one.step_hashes[i] != many.step_hashes[i];
    CHECK(ctx, differing == 0);
    CHECK(ctx, one.begins_seen > 0 && one.ends_seen > 0);
    CHECK(ctx, one.begins_seen == many.begins_seen && one.ends_seen == many.ends_seen);
    CHECK(ctx, many.used_a_later_worker);
    CHECK(ctx, many.used_every_worker);
}

}  // namespace

void test_collide_workers_three_ranges_match_one_worker(TestCtx &ctx) { check_same_as_one_worker(ctx, 3, false); }

void test_collide_workers_seven_ranges_match_one_worker(TestCtx &ctx) { check_same_as_one_worker(ctx, 7, false); }

void test_collide_workers_a_listener_that_rejects_and_edits_collides_the_same_on_three_ranges(TestCtx &ctx) {
    check_same_as_one_worker(ctx, 3, true);
}

void test_collide_workers_a_listener_that_rejects_and_edits_collides_the_same_on_seven_ranges(TestCtx &ctx) {
    check_same_as_one_worker(ctx, 7, true);
}

void test_collide_workers_the_listener_changes_what_the_world_does(TestCtx &ctx) {
    const Trace plain = run(1, false);
    const Trace listened = run(1, true);
    uint32_t differing = 0;
    for (uint32_t i = 0; i < STEP_COUNT; i++) differing += plain.step_hashes[i] != listened.step_hashes[i];
    CHECK(ctx, differing > 0);
    CHECK(ctx, plain.begins_seen != listened.begins_seen || plain.ends_seen != listened.ends_seen);
}

void test_collide_workers_a_removed_hook_alone_hears_every_removal_on_four_ranges(TestCtx &ctx) {
    static uint32_t removals;
    const auto count_removals = [](ContactListener &, const ContactRemovedEvent &) { removals++; };
    uint32_t totals[2];
    for (uint32_t k = 0; k < 2; k++) {
        const uint32_t workers = k == 0 ? 1 : 4;
        Scene scene = make_scene(workers);
        World &world = *scene.world_scene.world;
        ContactListener listener = {};
        listener.on_contact_removed = count_removals;
        world::set_contact_listener(world, &listener);
        removals = 0;
        for (uint32_t step = 0; step < STEP_COUNT; step++) {
            act(scene, step);
            step_world(world);
        }
        totals[k] = removals;
        CHECK(ctx, world.workers[workers - 1].narrowphase.pair.points.capacity != 0);
        world::destroy(&world);
    }
    CHECK(ctx, totals[0] > 0 && totals[0] == totals[1]);
}
