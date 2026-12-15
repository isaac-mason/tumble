#include "tumble/physics/islands.h"

#include "tumble/physics/body/motion_type.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/physics/task_dispatch.h"
#include "tumble/util/assert.h"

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

static void add_edge(collections::Array<IslandEdge> &edges, IslandLinks &links, uint32_t id, uint32_t a, uint32_t b) {
    links.index = edges.length;
    edges.push({id, a, b});
}

template <typename LinksOf>
static void remove_edge(collections::Array<IslandEdge> &edges, uint32_t index, LinksOf links_of) {
    edges.swap_remove(index);
    if (index < edges.length) links_of(edges[index].id).index = index;
}

template <typename LinksOf>
static void merge_edges(collections::Array<IslandEdge> &target, const collections::Array<IslandEdge> &source, LinksOf links_of) {
    target.reserve(target.length + source.length);
    for (uint32_t i = 0; i < source.length; i++) {
        const IslandEdge &edge = source[i];
        add_edge(target, links_of(edge.id), edge.id, edge.a, edge.b);
    }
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
    merge_edges(big.contact_edges, small.contact_edges, [&](uint32_t i) -> IslandLinks & { return contact_links(contacts, i); });
    merge_edges(big.joint_edges, small.joint_edges, [&](uint32_t i) -> IslandLinks & { return joint_links(constraints, i); });
    big.constraint_remove_count += small.constraint_remove_count;
    big.awake_stamp = big.awake_stamp > small.awake_stamp ? big.awake_stamp : small.awake_stamp;
    small.constraint_remove_count = 0;
    destroy_island(world, small_id);
    return big_id;
}

void add_body(World &world, RigidBody &body) {
    TUMBLE_ASSERT(body.motion_type == MotionType::DYNAMIC && body.set_index == solver_set::AWAKE && body.island.island == NONE);
    auto &parents = world.islands.parents;
    if (parents.length <= body.index) parents.resize(body.index + 1);
    parents[body.index] = body.index;
    const uint32_t id = create_island(world);
    Bodies &bodies = world.bodies;
    append(world.islands.list[id].bodies, id, body.index, [&](uint32_t i) -> IslandLinks & { return body_links(bodies, i); });
}

void remove_body(World &world, RigidBody &body) {
    TUMBLE_ASSERT(body.head_pair_key == contacts::INVALID_CONTACT_KEY);
    if (body.island.island == NONE) return;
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
    if (body_a.motion_type == MotionType::DYNAMIC && bodies::is_sleeping(body_a)) wake_set(world, body_a.set_index);
    if (body_b.motion_type == MotionType::DYNAMIC && bodies::is_sleeping(body_b)) wake_set(world, body_b.set_index);
    contact.touching = true;
    constraint_graph::add_contact(world.islands.graph, world.contacts, world.bodies, contact_index);
    TUMBLE_ASSERT(body_a.island.island != NONE || body_b.island.island != NONE);

    const uint32_t id = merge(world, body_a.island.island, body_b.island.island);
    Contacts &contacts = world.contacts;
    if (body_a.island.island != NONE && body_b.island.island != NONE) {
        add_edge(world.islands.list[id].contact_edges, contact_links(contacts, contact_index), contact_index, body_a.index, body_b.index);
    }
    append(world.islands.list[id].contacts, id, (uint32_t)contact_index, [&](uint32_t i) -> IslandLinks & { return contact_links(contacts, i); });
}

static void mark_removal(Islands &islands, Island &island) {
    island.constraint_remove_count++;
    if (island.set_index == solver_set::AWAKE) islands.split_pending = true;
}

void unlink_contact(Islands &islands, Contacts &contacts, int32_t contact_index) {
    constraint_graph::remove_contact(islands.graph, contacts, contact_index);
    contacts.contacts[contact_index].touching = false;
    const uint32_t island_id = contacts.contact_islands[(uint32_t)contact_index].island;
    if (island_id == NONE) return;
    Island &island = islands.list[island_id];
    IslandLinks &links = contact_links(contacts, contact_index);
    if (links.index != NONE) {
        remove_edge(island.contact_edges, links.index, [&](uint32_t i) -> IslandLinks & { return contact_links(contacts, i); });
        mark_removal(islands, island);
    }
    remove(island.contacts, (uint32_t)contact_index, [&](uint32_t i) -> IslandLinks & { return contact_links(contacts, i); });
}

static void remove_joint_from_set(World &world, ConstraintBase &joint) {
    if (joint.set_index == solver_set::AWAKE) constraint_graph::remove_joint(world.islands.graph, world.constraints, joint);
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
    if (set_index == solver_set::AWAKE) constraint_graph::add_joint(world.islands.graph, joint, world.bodies);
}

void link_joint(World &world, ConstraintBase &joint) {
    if (!joint.enabled) return;
    TUMBLE_ASSERT(joint.island.island == NONE && joint.set_index == solver_set::NONE);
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
    if (body_a.island.island != NONE && body_b.island.island != NONE) {
        add_edge(island.joint_edges, joint.island, joint.id, body_a.index, body_b.index);
    }
    append(island.joints, id, joint.id, [&](uint32_t i) -> IslandLinks & { return joint_links(constraints, i); });
    add_joint_to_set(world, joint, island.set_index);
}

void unlink_joint(World &world, ConstraintBase &joint) {
    if (joint.island.island == NONE) return;
    Constraints &constraints = world.constraints;
    Island &island = world.islands.list[joint.island.island];
    if (joint.island.index != NONE) {
        remove_edge(island.joint_edges, joint.island.index, [&](uint32_t i) -> IslandLinks & { return joint_links(constraints, i); });
    }
    remove(island.joints, joint.id, [&](uint32_t i) -> IslandLinks & { return joint_links(constraints, i); });
    mark_removal(world.islands, island);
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
    SolverSet &awake = bodies.sets.sets[solver_set::AWAKE];
    island.set_index = solver_set::AWAKE;
    island.local_index = awake.islands.length;
    island.awake_stamp = islands.stamp;
    if (island.constraint_remove_count > 0) islands.split_pending = true;
    awake.islands.push(island_id);

    uint32_t next;
    for (uint32_t id = island.bodies.head; id != NONE; id = next) {
        RigidBody &body = *bodies.pool[id];
        next = body.island.next;
        body.keep_awake = true;
        sleep::reset_sleep_timer(bodies, body);
        solver_sets::move_body(bodies, body, solver_set::AWAKE);
        sleep::notify_activated(bodies, body);
    }
    for (uint32_t id = island.contacts.head; id != NONE; id = contact_links(world.contacts, id).next) {
        constraint_graph::add_contact(islands.graph, world.contacts, bodies, id);
    }
    for (uint32_t id = island.joints.head; id != NONE; id = joint_links(world.constraints, id).next) {
        add_joint_to_set(world, joint_at(world.constraints, id), solver_set::AWAKE);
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

    for (uint32_t id = island.contacts.head; id != NONE; id = contact_links(world.contacts, id).next) {
        constraint_graph::remove_contact(islands.graph, world.contacts, id);
    }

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

static void unite(uint32_t *parents, const collections::Array<IslandEdge> &edges, uint32_t *changed, uint32_t &count) {
    for (uint32_t i = 0; i < edges.length; i++) {
        const uint32_t a = find_root(parents, edges[i].a);
        const uint32_t b = find_root(parents, edges[i].b);
        if (a == b) continue;
        const uint32_t child = a < b ? b : a;
        parents[child] = a < b ? a : b;
        changed[count++] = child;
    }
}

static uint32_t find_components(World &world, uint32_t island_id, uint32_t *changed) {
    const Island &island = world.islands.list[island_id];
    uint32_t *parents = world.islands.parents.data;
    uint32_t count = 0;
    unite(parents, island.contact_edges, changed, count);
    unite(parents, island.joint_edges, changed, count);
    const uint32_t components = island.bodies.count - count;
    if (components > 1) {
        Bodies &bodies = world.bodies;
        uint32_t *sizes = changed + count;
        uint32_t next = 0;
        for (uint32_t id = island.bodies.head; id != NONE; id = body_links(bodies, id).next) {
            uint32_t &component = bodies.pool[find_root(parents, id)]->island.index;
            if (component == NONE) {
                component = next++;
                sizes[component] = 0;
            }
            sizes[component]++;
            bodies.pool[id]->island.index = component;
        }
        TUMBLE_ASSERT(next == components);
    }
    for (uint32_t i = 0; i < count; i++) parents[changed[i]] = changed[i];
    return components;
}

template <typename LinksOf>
static void move_edge(IslandList &source, IslandList &target, collections::Array<IslandEdge> &source_edges,
                      collections::Array<IslandEdge> &target_edges, uint32_t target_id, uint32_t id, LinksOf links_of) {
    IslandLinks &links = links_of(id);
    const uint32_t index = links.index;
    remove(source, id, links_of);
    append(target, target_id, id, links_of);
    if (index != NONE) {
        const IslandEdge edge = source_edges[index];
        remove_edge(source_edges, index, links_of);
        add_edge(target_edges, links, id, edge.a, edge.b);
    }
}

/** the largest component keeps its island. the others take their bodies and incident edges in body order */
static void relink(World &world, const SplitCandidate &candidate, bool finishing) {
    Islands &islands = world.islands;
    const uint32_t island_id = candidate.id;
    islands.list[island_id].constraint_remove_count = 0;
    const uint32_t count = candidate.components;
    if (count == 1) return;

    Bodies &bodies = world.bodies;
    Contacts &contacts = world.contacts;
    Constraints &constraints = world.constraints;
    const auto body_of = [&](uint32_t i) -> IslandLinks & { return body_links(bodies, i); };
    const auto contact_of = [&](uint32_t i) -> IslandLinks & { return contact_links(contacts, i); };
    const auto joint_of = [&](uint32_t i) -> IslandLinks & { return joint_links(constraints, i); };

    uint32_t *ids = candidate.scratch;
    const uint32_t *sizes = ids + (islands.list[island_id].bodies.count - count);
    uint32_t largest = 0;
    for (uint32_t i = 1; i < count; i++) {
        if (sizes[i] > sizes[largest]) largest = i;
    }
    for (uint32_t i = 0; i + 1 < count; i++) ids[i] = create_island(world);
    ids[count - 1] = island_id;
    if (largest != count - 1) {
        const uint32_t moved = ids[largest];
        ids[largest] = island_id;
        ids[count - 1] = moved;
        auto &awake = bodies.sets.sets[solver_set::AWAKE].islands;
        Island &a = islands.list[island_id];
        Island &b = islands.list[moved];
        awake[a.local_index] = moved;
        awake[b.local_index] = island_id;
        const uint32_t index = a.local_index;
        a.local_index = b.local_index;
        b.local_index = index;
    }

    Island &base = islands.list[island_id];
    if (finishing) base.awake_stamp = 0;
    uint32_t next;
    for (uint32_t id = base.bodies.head; id != NONE; id = next) {
        RigidBody &body = *bodies.pool[id];
        next = body.island.next;
        const uint32_t target_id = ids[body.island.index];
        body.island.index = NONE;
        Island &target = islands.list[target_id];
        if (finishing && body.keep_awake) target.awake_stamp = islands.stamp;
        if (target_id == island_id) continue;
        remove(base.bodies, id, body_of);
        append(target.bodies, target_id, id, body_of);
        for (int32_t key = body.head_pair_key; key != contacts::INVALID_CONTACT_KEY;) {
            const uint32_t slot = contacts::edge_contact(key);
            key = contacts.contacts[slot].edges[contacts::edge_side(key)].next;
            if (contact_of(slot).island == island_id) {
                move_edge(base.contacts, target.contacts, base.contact_edges, target.contact_edges, target_id, slot, contact_of);
            }
        }
        for (uint32_t i = 0; i < body.constraint_ids.length; i++) {
            const ConstraintId joint = body.constraint_ids[i];
            if (joint_of(joint).island == island_id) {
                move_edge(base.joints, target.joints, base.joint_edges, target.joint_edges, target_id, joint, joint_of);
            }
        }
    }
}

static void split(World &world, uint32_t island_id, TempAllocator &temp) {
    const uint32_t size = world.islands.list[island_id].bodies.count;
    auto *scratch = temp_allocator::allocate<uint32_t>(temp, size);
    relink(world, {island_id, find_components(world, island_id, scratch), scratch}, false);
    temp_allocator::free(temp, scratch, size);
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
    if (++islands.stamp == 0) {
        islands.stamp = 1;
        for (uint32_t i = 0; i < islands.list.length; i++) islands.list[i].awake_stamp = 0;
    }
    islands.sleepy.clear();
    islands.finish_split_requested = false;
}

void finish_body(FinishOutput &out, Islands &islands, RigidBody *body, BodySim &sim, const WorldSettings &settings, float delta_time) {
    bodies::clear_forces(sim);

    if (settings.sleeping.allow_sleeping && body->motion_type == MotionType::DYNAMIC) {
        const float time_before_sleep = settings.sleeping.time_before_sleep;
        const float max_movement = settings.sleeping.point_velocity_sleep_threshold * time_before_sleep;
        const bool sleepy = sleep::update_sleep_state(*body, sim, delta_time, max_movement, time_before_sleep);
        Island &island = islands.list[body->island.island];
        if (!sleepy || body->keep_awake) {
            body->keep_awake = true;
            __atomic_store_n(&island.awake_stamp, islands.stamp, __ATOMIC_RELAXED);
            return;
        }
        out.sleepy.push(body->id);
        out.split_requested |= island.constraint_remove_count != 0;
    }
}

void merge_finish(Islands &islands, FinishOutput &out) {
    islands.finish_split_requested |= out.split_requested;
    out.split_requested = false;
    if (out.sleepy.length) {
        auto &ids = islands.sleepy;
        ids.reserve(ids.length + out.sleepy.length);
        util::copy(ids.data + ids.length, out.sleepy.data, out.sleepy.length * sizeof(BodyId));
        ids.length += out.sleepy.length;
    }
    out.sleepy.clear();
}

static bool collect_candidates(World &world) {
    Islands &islands = world.islands;
    islands.candidates.clear();
    for (uint32_t i = 0; i < islands.sleepy.length; i++) {
        const RigidBody *body = bodies::get(world.bodies, islands.sleepy[i]);
        if (!body || !bodies::is_active(*body) || body->island.island == NONE) continue;
        Island &island = islands.list[body->island.island];
        if (island.constraint_remove_count == 0) continue;
        const auto &motion = bodies::sim(world.bodies, *body).motion;
        if (!motion.allow_sleeping || body->sensor || motion.sleep_test_timer < world.settings.sleeping.time_before_sleep) continue;
        island.constraint_remove_count = 0;
        if (island.bodies.count > 1) islands.candidates.push({body->island.island, 0, nullptr});
    }
    return islands.candidates.length != 0;
}

static void split_task(void *context) {
    auto &tasks = *static_cast<SplitTasks *>(context);
    World &world = *tasks.world;
    auto &candidates = world.islands.candidates;
    uint32_t completed = 0;
    for (;;) {
        const uint32_t index = __atomic_fetch_add(&tasks.next, 1u, __ATOMIC_RELAXED);
        if (index >= candidates.length) break;
        SplitCandidate &candidate = candidates[index];
        candidate.components = find_components(world, candidate.id, candidate.scratch);
        completed++;
    }
    if (completed && __atomic_fetch_sub(&tasks.remaining, completed, __ATOMIC_ACQ_REL) == completed) {
        for (uint32_t i = 0; i < candidates.length; i++) relink(world, candidates[i], tasks.finishing);
    }
}

static void start_tasks(World &world, SplitTasks &tasks, bool finishing) {
    auto &candidates = world.islands.candidates;
    temp_allocator::grow(world.split_allocator);
    uint32_t size = 0;
    for (uint32_t i = 0; i < candidates.length; i++) size += world.islands.list[candidates[i].id].bodies.count;
    tasks.scratch = temp_allocator::allocate_span<uint32_t>(world.split_allocator, size);
    auto *scratch = tasks.scratch.data;
    for (uint32_t i = 0; i < candidates.length; i++) {
        candidates[i].scratch = scratch;
        scratch += world.islands.list[candidates[i].id].bodies.count;
    }
    tasks.world = &world;
    tasks.next = 0;
    tasks.remaining = candidates.length;
    tasks.finishing = finishing;
    const uint32_t workers = task_dispatch::worker_count(world);
    tasks.count = candidates.length < workers ? candidates.length : workers;
    for (uint32_t i = finishing ? 1 : 0; i < tasks.count; i++) tasks.handles[i] = task_dispatch::submit(world, split_task, &tasks);
    if (finishing) {
        tasks.handles[0] = nullptr;
        split_task(&tasks);
    }
}

static void join_tasks(SplitTasks &tasks) {
    World &world = *tasks.world;
    for (uint32_t i = 0; i < tasks.count; i++) task_dispatch::join(world, tasks.handles[i]);
    temp_allocator::free_span(world.split_allocator, tasks.scratch);
}

void enqueue_split(World &world, SplitTasks &tasks) {
    tasks.count = 0;
    if (!world.settings.sleeping.allow_sleeping || !world.islands.split_pending) return;
    world.islands.split_pending = false;
    if (collect_candidates(world)) start_tasks(world, tasks, false);
}

void finish_split(SplitTasks &tasks) {
    if (tasks.count) join_tasks(tasks);
}

void sleep_islands(World &world) {
    Islands &islands = world.islands;
    if (!world.settings.sleeping.allow_sleeping || !islands.sleepy.length) return;
    if (islands.finish_split_requested && collect_candidates(world)) {
        SplitTasks tasks;
        start_tasks(world, tasks, true);
        join_tasks(tasks);
    }

    for (uint32_t i = world.bodies.sets.sets[solver_set::AWAKE].islands.length; i-- > 0;) {
        const uint32_t id = world.bodies.sets.sets[solver_set::AWAKE].islands[i];
        if (islands.list[id].awake_stamp == islands.stamp) continue;
        sleep_island(world, id);
    }
}

}  // namespace islands

TUMBLE_NAMESPACE_END
