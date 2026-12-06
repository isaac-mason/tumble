#include "tumble/physics/islands.h"

#include "tumble/physics/body/motion_type.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/world.h"
#include "tumble/util/assert.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace islands {

Islands create() {
    Islands islands = {};
    return islands;
}

static IslandLinks &body_links(Bodies &bodies, uint32_t body_index) { return bodies.pool[body_index]->island; }
static IslandLinks &contact_links(Contacts &contacts, uint32_t contact_index) { return contacts.contact_islands[contact_index]; }

static ConstraintBase &joint_at(Constraints &constraints, ConstraintId id) {
    return *constraints::base_at(constraints.pools[(uint32_t)constraint_id::type(id)], constraint_id::index(id));
}
static IslandLinks &joint_links(Constraints &constraints, ConstraintId id) { return joint_at(constraints, id).island; }

template <typename LinksOf>
static void append(IslandList &list, uint32_t island_id, uint32_t id, LinksOf links_of) {
    IslandLinks &links = links_of(id);
    links.island = island_id;
    links.prev = list.tail;
    links.next = NONE;
    if (list.tail != NONE) {
        links_of(list.tail).next = id;
    } else {
        list.head = id;
    }
    list.tail = id;
    list.count++;
}

template <typename LinksOf>
static void remove(IslandList &list, uint32_t id, LinksOf links_of) {
    IslandLinks &links = links_of(id);
    if (links.prev != NONE) {
        links_of(links.prev).next = links.next;
    } else {
        list.head = links.next;
    }
    if (links.next != NONE) {
        links_of(links.next).prev = links.prev;
    } else {
        list.tail = links.prev;
    }
    list.count--;
    links = {};
}

/** every member of `source` after those of `target`, whose island they take */
template <typename LinksOf>
static void concatenate(IslandList &target, uint32_t target_island, IslandList &source, LinksOf links_of) {
    if (source.count == 0) return;
    for (uint32_t id = source.head; id != NONE; id = links_of(id).next) links_of(id).island = target_island;
    if (target.tail != NONE) {
        links_of(target.tail).next = source.head;
        links_of(source.head).prev = target.tail;
    } else {
        target.head = source.head;
    }
    target.tail = source.tail;
    target.count += source.count;
    source = {};
}

static uint32_t create_island(World &world) {
    Islands &islands = world.islands;
    uint32_t id;
    if (islands.free_ids.length > 0) {
        id = islands.free_ids[islands.free_ids.length - 1];
        islands.free_ids.pop();
    } else {
        id = islands.list.length;
        islands.list.push(Island{});
        islands.free_ids.reserve(islands.list.capacity);
        islands.split_candidates.reserve(islands.list.capacity);
    }
    SolverSet &awake = world.bodies.sets.sets[solver_set::AWAKE];
    Island &island = islands.list[id];
    island = {};
    island.set_index = solver_set::AWAKE;
    island.local_index = awake.islands.length;
    awake.islands.push(id);
    return id;
}

static void remove_from_awake_islands(World &world, Island &island) {
    SolverSet &awake = world.bodies.sets.sets[solver_set::AWAKE];
    const uint32_t last = awake.islands.length - 1;
    if (island.local_index != last) {
        const uint32_t moved = awake.islands[last];
        awake.islands[island.local_index] = moved;
        world.islands.list[moved].local_index = island.local_index;
    }
    awake.islands.length = last;
}

static void destroy_island(World &world, uint32_t id) {
    Islands &islands = world.islands;
    Island &island = islands.list[id];
    TUMBLE_ASSERT(island.bodies.count == 0 && island.contacts.count == 0 && island.joints.count == 0);
    if (island.set_index == solver_set::AWAKE) {
        remove_from_awake_islands(world, island);
    } else {
        world.bodies.sets.sets[island.set_index].island = NONE;
    }
    island = {};
    islands.free_ids.push(id);
}

/** the awake islands `a` and `b` as one, the one with fewer bodies taken into the other; either may be none */
static uint32_t merge(World &world, uint32_t a, uint32_t b) {
    if (a == b || b == NONE) return a;
    if (a == NONE) return b;
    Islands &islands = world.islands;
    TUMBLE_ASSERT(islands.list[a].set_index == solver_set::AWAKE && islands.list[b].set_index == solver_set::AWAKE);
    const bool keep_a = islands.list[a].bodies.count >= islands.list[b].bodies.count;
    const uint32_t big_id = keep_a ? a : b;
    const uint32_t small_id = keep_a ? b : a;
    Island &big = islands.list[big_id];
    Island &small = islands.list[small_id];

    Bodies &bodies = world.bodies;
    Contacts &contacts = world.contacts;
    Constraints &constraints = world.constraints;
    concatenate(big.bodies, big_id, small.bodies, [&](uint32_t i) -> IslandLinks & { return body_links(bodies, i); });
    concatenate(big.contacts, big_id, small.contacts, [&](uint32_t i) -> IslandLinks & { return contact_links(contacts, i); });
    concatenate(big.joints, big_id, small.joints, [&](uint32_t i) -> IslandLinks & { return joint_links(constraints, i); });
    big.constraint_remove_count += small.constraint_remove_count;
    big.awake_stamp = big.awake_stamp > small.awake_stamp ? big.awake_stamp : small.awake_stamp;
    small.constraint_remove_count = 0;
    destroy_island(world, small_id);
    return big_id;
}

void link_joints_of(World &world, RigidBody &body) {
    for (uint32_t i = 0; i < body.constraint_ids.length; i++) {
        ConstraintBase *joint = constraints::get(world.constraints, body.constraint_ids[i]);
        if (joint == nullptr) continue;
        if (joint->island.island == NONE) {
            link_joint(world, *joint);
        } else if (body.island.island != NONE) {
            const uint32_t joint_island = joint->island.island;
            if (world.islands.list[joint_island].set_index != solver_set::AWAKE) wake_set(world, world.islands.list[joint_island].set_index);
            merge(world, body.island.island, joint_island);
        }
    }
}

void add_body(World &world, RigidBody &body) {
    TUMBLE_ASSERT(body.motion_type == MotionType::DYNAMIC && body.set_index == solver_set::AWAKE && body.island.island == NONE);
    const uint32_t id = create_island(world);
    Bodies &bodies = world.bodies;
    append(world.islands.list[id].bodies, id, body.index, [&](uint32_t i) -> IslandLinks & { return body_links(bodies, i); });
    link_joints_of(world, body);
}

void remove_body(World &world, RigidBody &body) {
    if (body.island.island == NONE) return;
    for (int32_t key = body.head_pair_key; key != contacts::INVALID_CONTACT_KEY;) {
        const int32_t contact_index = contacts::edge_contact(key);
        key = world.contacts.contacts[(uint32_t)contact_index].edges[contacts::edge_side(key)].next;
        unlink_contact(world.islands, world.contacts, contact_index);
    }
    for (uint32_t i = 0; i < body.constraint_ids.length; i++) {
        ConstraintBase *joint = constraints::get(world.constraints, body.constraint_ids[i]);
        if (joint != nullptr) unlink_joint(world, *joint);
    }
    const uint32_t id = body.island.island;
    Bodies &bodies = world.bodies;
    Island &island = world.islands.list[id];
    remove(island.bodies, body.index, [&](uint32_t i) -> IslandLinks & { return body_links(bodies, i); });
    if (island.bodies.count == 0) destroy_island(world, id);
}

void link_contact(World &world, int32_t contact_index) {
    Contacts::Contact &contact = world.contacts.contacts[(uint32_t)contact_index];
    TUMBLE_ASSERT(world.contacts.contact_islands[(uint32_t)contact_index].island == NONE);
    RigidBody &body_a = *world.bodies.pool[(uint32_t)contact.body_index[0]];
    RigidBody &body_b = *world.bodies.pool[(uint32_t)contact.body_index[1]];
    TUMBLE_ASSERT(body_a.island.island != NONE && body_b.island.island != NONE);
    if (bodies::is_sleeping(body_a)) wake_set(world, body_a.set_index);
    if (bodies::is_sleeping(body_b)) wake_set(world, body_b.set_index);

    const uint32_t id = merge(world, body_a.island.island, body_b.island.island);
    Contacts &contacts = world.contacts;
    append(world.islands.list[id].contacts, id, (uint32_t)contact_index, [&](uint32_t i) -> IslandLinks & { return contact_links(contacts, i); });
}

void unlink_contact(Islands &islands, Contacts &contacts, int32_t contact_index) {
    const uint32_t island_id = contacts.contact_islands[(uint32_t)contact_index].island;
    if (island_id == NONE) return;
    Island &island = islands.list[island_id];
    remove(island.contacts, (uint32_t)contact_index, [&](uint32_t i) -> IslandLinks & { return contact_links(contacts, i); });
    island.constraint_remove_count++;
}

static void remove_joint_from_set(World &world, ConstraintBase &joint) {
    collections::Array<ConstraintId> &joints = world.bodies.sets.sets[joint.set_index].joints;
    const uint32_t last = joints.length - 1;
    if (joint.local_index != last) {
        const ConstraintId moved = joints[last];
        joints[joint.local_index] = moved;
        joint_at(world.constraints, moved).local_index = joint.local_index;
    }
    joints.length = last;
    joint.set_index = solver_set::NONE;
}

static void add_joint_to_set(World &world, ConstraintBase &joint, uint32_t set_index) {
    collections::Array<ConstraintId> &joints = world.bodies.sets.sets[set_index].joints;
    joint.set_index = set_index;
    joint.local_index = joints.length;
    joints.push(joint.id);
}

void link_joint(World &world, ConstraintBase &joint) {
    RigidBody &body_a = *world.bodies.pool[joint.body_index_a];
    RigidBody &body_b = *world.bodies.pool[joint.body_index_b];
    if (body_a.island.island == NONE && body_b.island.island == NONE) return;

    const bool sleeping_a = bodies::is_sleeping(body_a);
    const bool sleeping_b = bodies::is_sleeping(body_b);
    const bool same_set = body_a.set_index == body_b.set_index;
    if (sleeping_a && !same_set && body_b.set_index != solver_set::STATIC) wake_set(world, body_a.set_index);
    if (sleeping_b && !same_set && body_a.set_index != solver_set::STATIC) wake_set(world, body_b.set_index);

    const uint32_t id = merge(world, body_a.island.island, body_b.island.island);
    Constraints &constraints = world.constraints;
    Island &island = world.islands.list[id];
    append(island.joints, id, joint.id, [&](uint32_t i) -> IslandLinks & { return joint_links(constraints, i); });
    add_joint_to_set(world, joint, island.set_index);
}

void unlink_joint(World &world, ConstraintBase &joint) {
    if (joint.island.island == NONE) return;
    Constraints &constraints = world.constraints;
    Island &island = world.islands.list[joint.island.island];
    remove(island.joints, joint.id, [&](uint32_t i) -> IslandLinks & { return joint_links(constraints, i); });
    island.constraint_remove_count++;
    remove_joint_from_set(world, joint);
}

void wake_set(World &world, uint32_t set_index) {
    Bodies &bodies = world.bodies;
    SolverSet &set = bodies.sets.sets[set_index];
    const uint32_t island_id = set.island;
    if (island_id == NONE) {
        RigidBody &body = *bodies.pool[set.sims[0].body_index];
        sleep::reset_sleep_timer(bodies, body);
        solver_sets::move_body(bodies, body, solver_set::AWAKE);
        sleep::notify_activated(bodies, body);
        return;
    }

    Islands &islands = world.islands;
    Island &island = islands.list[island_id];
    for (uint32_t id = island.joints.head; id != NONE; id = joint_links(world.constraints, id).next) {
        add_joint_to_set(world, joint_at(world.constraints, id), solver_set::AWAKE);
    }

    SolverSet &awake = bodies.sets.sets[solver_set::AWAKE];
    island.set_index = solver_set::AWAKE;
    island.local_index = awake.islands.length;
    island.awake_stamp = islands.stamp;
    awake.islands.push(island_id);

    uint32_t next;
    for (uint32_t id = island.bodies.head; id != NONE; id = next) {
        RigidBody &body = *bodies.pool[id];
        next = body.island.next;
        sleep::reset_sleep_timer(bodies, body);
        solver_sets::move_body(bodies, body, solver_set::AWAKE);
        sleep::notify_activated(bodies, body);
    }
}

void sleep_lone_body(World &world, RigidBody &body) {
    if (body.set_index != solver_set::AWAKE) return;
    const uint32_t set_index = solver_sets::acquire_sleeping_set(world.bodies.sets);
    sleep::sleep_into(world.bodies, &body, set_index);
}

static bool has_kinematic_joint(World &world, const Island &island) {
    for (uint32_t id = island.joints.head; id != NONE; id = joint_links(world.constraints, id).next) {
        const ConstraintBase &joint = joint_at(world.constraints, id);
        if (world.bodies.pool[joint.body_index_a]->motion_type == MotionType::KINEMATIC ||
            world.bodies.pool[joint.body_index_b]->motion_type == MotionType::KINEMATIC) {
            return true;
        }
    }
    return false;
}

static bool sleep_island(World &world, uint32_t island_id) {
    Islands &islands = world.islands;
    Island &island = islands.list[island_id];
    TUMBLE_ASSERT(island.set_index == solver_set::AWAKE);
    if (island.constraint_remove_count > 0 && island.bodies.count > 1) return false;
    if (has_kinematic_joint(world, island)) return false;

    Bodies &bodies = world.bodies;
    const uint32_t set_index = solver_sets::acquire_sleeping_set(bodies.sets);
    SolverSet &set = bodies.sets.sets[set_index];
    set.sims.reserve(island.bodies.count);
    set.joints.reserve(island.joints.count);

    for (uint32_t id = island.joints.head; id != NONE; id = joint_links(world.constraints, id).next) {
        ConstraintBase &joint = joint_at(world.constraints, id);
        remove_joint_from_set(world, joint);
        add_joint_to_set(world, joint, set_index);
    }

    remove_from_awake_islands(world, island);
    island.set_index = set_index;
    island.local_index = 0;
    set.island = island_id;

    for (uint32_t id = island.bodies.head; id != NONE; id = bodies.pool[id]->island.next) {
        sleep::sleep_into(bodies, bodies.pool[id], set_index);
    }
    return true;
}

static uint32_t find_root(uint32_t *parents, uint32_t node) {
    while (parents[node] != node) {
        parents[node] = parents[parents[node]];
        node = parents[node];
    }
    return node;
}

static void unite(uint32_t *parents, uint32_t a, uint32_t b) {
    const uint32_t root_a = find_root(parents, a);
    const uint32_t root_b = find_root(parents, b);
    if (root_a == root_b) return;
    if (root_a < root_b) {
        parents[root_b] = root_a;
    } else {
        parents[root_a] = root_b;
    }
}

template <bool dense>
static uint32_t find_components(World &world, uint32_t island_id, TempAllocator &temp) {
    Bodies &bodies = world.bodies;
    Contacts &contacts = world.contacts;
    const Island &island = world.islands.list[island_id];
    const uint32_t count = dense ? bodies.pool.length : island.bodies.count;
    uint32_t *parents = temp_allocator::allocate<uint32_t>(temp, count);
    for (uint32_t i = 0; i < count; i++) parents[i] = i;

    if constexpr (!dense) {
        uint32_t local = 0;
        for (uint32_t id = island.bodies.head; id != NONE; id = body_links(bodies, id).next) bodies.pool[id]->island_scratch = local++;
    }
    const auto node = [&](uint32_t id) {
        if constexpr (dense) return id;
        return bodies.pool[id]->island_scratch;
    };
    const auto join_contact = [&](uint32_t id) {
        const uint64_t pair = contacts.contact_bodies[id];
        unite(parents, node((uint32_t)pair), node((uint32_t)(pair >> 32)));
    };
    if constexpr (dense) {
        for (uint32_t id = 0; id < contacts.contact_islands.length; id++) {
            if (contacts.contact_islands[id].island == island_id) join_contact(id);
        }
    } else {
        for (uint32_t id = island.contacts.head; id != NONE; id = contact_links(contacts, id).next) join_contact(id);
    }
    for (uint32_t id = island.joints.head; id != NONE; id = joint_links(world.constraints, id).next) {
        const ConstraintBase &joint = joint_at(world.constraints, id);
        if (body_links(bodies, joint.body_index_a).island == island_id && body_links(bodies, joint.body_index_b).island == island_id)
            unite(parents, node(joint.body_index_a), node(joint.body_index_b));
    }

    uint32_t *component_of_root = temp_allocator::allocate<uint32_t>(temp, count);
    for (uint32_t i = 0; i < count; i++) component_of_root[i] = NONE;
    uint32_t component_count = 0;
    for (uint32_t id = island.bodies.head; id != NONE; id = body_links(bodies, id).next) {
        const uint32_t root = find_root(parents, node(id));
        if (component_of_root[root] == NONE) component_of_root[root] = component_count++;
        bodies.pool[id]->island_scratch = component_of_root[root];
    }
    temp_allocator::free(temp, component_of_root, count);
    temp_allocator::free(temp, parents, count);
    return component_count;
}

/**
 * the awake island as one island per connected set of its bodies, each holding the contacts and joints of its bodies in
 * the order the island had them, the islands made in the order of their first bodies
 */
static void split(World &world, uint32_t island_id, TempAllocator &temp) {
    Bodies &bodies = world.bodies;
    Contacts &contacts = world.contacts;
    Constraints &constraints = world.constraints;
    const auto body_of = [&](uint32_t i) -> IslandLinks & { return body_links(bodies, i); };
    const auto contact_of = [&](uint32_t i) -> IslandLinks & { return contact_links(contacts, i); };
    const auto joint_of = [&](uint32_t i) -> IslandLinks & { return joint_links(constraints, i); };

    const Island &island = world.islands.list[island_id];
    const bool dense = island.bodies.count >= 64 && bodies.pool.length / 4 <= island.bodies.count &&
                       contacts.contact_islands.length / 8 <= island.contacts.count;
    const uint32_t component_count = dense ? find_components<true>(world, island_id, temp) : find_components<false>(world, island_id, temp);
    if (component_count == 1) {
        world.islands.list[island_id].constraint_remove_count = 0;
        return;
    }

    uint32_t *island_ids = temp_allocator::allocate<uint32_t>(temp, component_count);
    for (uint32_t i = 0; i < component_count; i++) island_ids[i] = create_island(world);

    Island &base = world.islands.list[island_id];
    IslandList base_bodies = base.bodies;
    IslandList base_contacts = base.contacts;
    IslandList base_joints = base.joints;
    base.bodies = {};
    base.contacts = {};
    base.joints = {};

    Islands &islands = world.islands;
    uint32_t next;
    for (uint32_t id = base_bodies.head; id != NONE; id = next) {
        RigidBody &body = *bodies.pool[id];
        next = body.island.next;
        const uint32_t target = island_ids[body.island_scratch];
        append(islands.list[target].bodies, target, id, body_of);
    }
    for (uint32_t id = base_contacts.head; id != NONE; id = next) {
        next = contact_of(id).next;
        const uint32_t target = bodies.pool[(uint32_t)contacts.contact_bodies[id]]->island.island;
        append(islands.list[target].contacts, target, id, contact_of);
    }
    for (uint32_t id = base_joints.head; id != NONE; id = next) {
        next = joint_of(id).next;
        const ConstraintBase &joint = joint_at(constraints, id);
        const uint32_t island_a = bodies.pool[joint.body_index_a]->island.island;
        const uint32_t target = island_a != NONE ? island_a : bodies.pool[joint.body_index_b]->island.island;
        append(islands.list[target].joints, target, id, joint_of);
    }

    islands.list[island_id].constraint_remove_count = 0;
    destroy_island(world, island_id);
    temp_allocator::free(temp, island_ids, component_count);
}

bool sleep_body(World &world, RigidBody &body) {
    if (body.set_index != solver_set::AWAKE || body.island.island == NONE) return false;
    uint32_t id = body.island.island;
    const Island &island = world.islands.list[id];
    if (island.constraint_remove_count > 0 && island.bodies.count > 1) {
        split(world, id, world.temp_allocator);
        id = body.island.island;
    }
    return sleep_island(world, id);
}

void begin_finish(Islands &islands) {
    islands.stamp++;
    islands.num_sleepy = 0;
    islands.split_candidates.clear();
}

void finish_body(FinishOutput &out, Islands &islands, RigidBody *body, BodySim &sim, const WorldSettings &settings, float delta_time) {
    bodies::clear_forces(sim);

    if (settings.sleeping.allow_sleeping && body->motion_type == MotionType::DYNAMIC) {
        const float time_before_sleep = settings.sleeping.time_before_sleep;
        const float max_movement = settings.sleeping.point_velocity_sleep_threshold * time_before_sleep;
        const bool sleepy = sleep::update_sleep_state(*body, sim, delta_time, max_movement, time_before_sleep);
        Island &island = islands.list[body->island.island];
        if (!sleepy) {
            __atomic_store_n(&island.awake_stamp, islands.stamp, __ATOMIC_RELAXED);
            return;
        }
        out.num_sleepy++;
        if (island.constraint_remove_count > 0) out.split_candidates.push(body->island.island);
    }
}

void merge_finish(Islands &islands, FinishOutput &out) {
    islands.num_sleepy += out.num_sleepy;
    for (uint32_t i = 0; i < out.split_candidates.length; i++) {
        const uint32_t id = out.split_candidates[i];
        Island &island = islands.list[id];
        if (island.split_stamp == islands.stamp) continue;
        island.split_stamp = islands.stamp;
        islands.split_candidates.push(id);
    }
    out.num_sleepy = 0;
    out.split_candidates.length = 0;
}

static void split_candidates(void *context) {
    World &world = *static_cast<World *>(context);
    TempAllocator &temp = world.split_allocator;
    Islands &islands = world.islands;
    const uint32_t count = islands.split_candidates.length;
    uint64_t *keys = temp_allocator::allocate<uint64_t>(temp, count);
    uint64_t *scratch = temp_allocator::allocate<uint64_t>(temp, count);
    for (uint32_t i = 0; i < count; i++) keys[i] = islands.split_candidates[i];
    const uint64_t *sorted = sort::radix_sort(keys, scratch, count);
    for (uint32_t i = 0; i < count; i++) {
        const uint32_t id = (uint32_t)sorted[i];
        const Island &island = islands.list[id];
        if (island.split_stamp == islands.stamp && island.set_index == solver_set::AWAKE && island.constraint_remove_count > 0) split(world, id, temp);
    }
    temp_allocator::free(temp, scratch, count);
    temp_allocator::free(temp, keys, count);
}

void *enqueue_split(World &world) {
    if (world.islands.split_candidates.length == 0 || !world.settings.sleeping.allow_sleeping) return nullptr;
    temp_allocator::grow(world.split_allocator);
    const WorldSettings::Tasks &tasks = world.settings.tasks;
    if (world.workers.length > 1 && tasks.enqueue_task && tasks.finish_task)
        return tasks.enqueue_task(split_candidates, &world, tasks.user_task_context);
    split_candidates(&world);
    return nullptr;
}

void sleep_islands(World &world) {
    Islands &islands = world.islands;
    if (!world.settings.sleeping.allow_sleeping) return;
    if (islands.num_sleepy == 0) return;

    for (uint32_t i = world.bodies.sets.sets[solver_set::AWAKE].islands.length; i-- > 0;) {
        const uint32_t id = world.bodies.sets.sets[solver_set::AWAKE].islands[i];
        if (islands.list[id].awake_stamp == islands.stamp) continue;
        sleep_island(world, id);
    }
}

template <typename LinksOf, typename Check>
static bool list_holds(const IslandList &list, uint32_t island_id, LinksOf links_of, Check check) {
    uint32_t count = 0;
    uint32_t prev = NONE;
    for (uint32_t id = list.head; id != NONE; id = links_of(id).next) {
        const IslandLinks &links = links_of(id);
        if (links.island != island_id || links.prev != prev || !check(id)) return false;
        prev = id;
        if (++count > list.count) return false;
    }
    return count == list.count && prev == list.tail;
}

bool validate(World &world) {
    Bodies &bodies = world.bodies;
    Contacts &contacts = world.contacts;
    Constraints &constraints = world.constraints;
    const Islands &islands = world.islands;

    uint32_t live_islands = 0;
    uint32_t listed_bodies = 0;
    for (uint32_t id = 0; id < islands.list.length; id++) {
        const Island &island = islands.list[id];
        if (island.set_index == solver_set::NONE) continue;
        live_islands++;
        const SolverSet &set = bodies.sets.sets[island.set_index];
        if (island.set_index == solver_set::AWAKE) {
            if (island.local_index >= set.islands.length || set.islands[island.local_index] != id) return false;
        } else if (island.set_index < solver_set::FIRST_SLEEPING || set.island != id) {
            return false;
        }
        if (island.bodies.count == 0) return false;
        const uint32_t set_index = island.set_index;
        if (!list_holds(island.bodies, id, [&](uint32_t i) -> IslandLinks & { return body_links(bodies, i); },
                        [&](uint32_t i) { return bodies.pool[i]->set_index == set_index && bodies.pool[i]->motion_type == MotionType::DYNAMIC; })) {
            return false;
        }
        if (!list_holds(island.contacts, id, [&](uint32_t i) -> IslandLinks & { return contact_links(contacts, i); },
                        [&](uint32_t i) {
                            const Contacts::Contact &contact = contacts.contacts[i];
                            return bodies.pool[(uint32_t)contact.body_index[0]]->island.island == id &&
                                   bodies.pool[(uint32_t)contact.body_index[1]]->island.island == id;
                        })) {
            return false;
        }
        if (!list_holds(island.joints, id, [&](uint32_t i) -> IslandLinks & { return joint_links(constraints, i); },
                        [&](uint32_t i) {
                            const ConstraintBase &joint = joint_at(constraints, i);
                            return joint.set_index == set_index && set.joints[joint.local_index] == joint.id &&
                                   (bodies.pool[joint.body_index_a]->island.island == id || bodies.pool[joint.body_index_b]->island.island == id);
                        })) {
            return false;
        }
        listed_bodies += island.bodies.count;
    }
    if (live_islands + islands.free_ids.length != islands.list.length) return false;

    uint32_t dynamic_bodies = 0;
    for (uint32_t i = 0; i < bodies.pool.length; i++) {
        if (bodies.sequences[i] == bodies::SLOT_FREE) continue;
        const RigidBody &body = *bodies.pool[i];
        if ((body.motion_type == MotionType::DYNAMIC) != (body.island.island != NONE)) return false;
        dynamic_bodies += body.motion_type == MotionType::DYNAMIC ? 1 : 0;
    }
    if (dynamic_bodies != listed_bodies) return false;

    for (uint32_t set_index = 0; set_index < bodies.sets.sets.length; set_index++) {
        const SolverSet &set = bodies.sets.sets[set_index];
        for (uint32_t i = 0; i < set.joints.length; i++) {
            const ConstraintBase *joint = constraints::get(constraints, set.joints[i]);
            if (joint == nullptr || joint->set_index != set_index || joint->local_index != i || joint->island.island == NONE) return false;
        }
    }
    for (uint32_t i = 0; i < contacts.contacts.length; i++) {
        const Contacts::Contact &contact = contacts.contacts[i];
        const uint32_t island_id = contacts.contact_islands[i].island;
        if (contact.body_index[0] == contacts::INVALID_CONTACT_KEY || island_id == NONE) continue;
        if (islands.list[island_id].set_index == solver_set::NONE) return false;
    }
    return true;
}

}  // namespace islands

TUMBLE_NAMESPACE_END
