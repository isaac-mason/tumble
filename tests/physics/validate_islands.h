#pragma once

#include "tumble/physics/world.h"

TUMBLE_NAMESPACE_BEGIN

namespace islands {

template <typename LinksOf, typename Check>
inline bool list_holds(const IslandList &list, uint32_t island_id, LinksOf links_of, Check check) {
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

inline bool valid_edge(const collections::Array<IslandEdge> &edges, const IslandLinks &links, uint32_t id, uint32_t a, uint32_t b,
                       const Bodies &bodies) {
    if (bodies.pool[a]->island.island == NONE || bodies.pool[b]->island.island == NONE) return links.index == NONE;
    if (links.index >= edges.length) return false;
    const IslandEdge &edge = edges[links.index];
    return edge.id == id && edge.a == a && edge.b == b;
}

inline bool validate(World &world) {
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
        if (!list_holds(island.bodies, id, [&](uint32_t i) -> IslandLinks & { return bodies.pool[i]->island; },
                        [&](uint32_t i) { return bodies.pool[i]->set_index == set_index && bodies.pool[i]->motion_type == MotionType::DYNAMIC &&
                                   islands.parents[i] == i && bodies.pool[i]->island.index == NONE; })) {
            return false;
        }
        uint32_t contact_edges = 0, joint_edges = 0;
        if (!list_holds(island.contacts, id, [&](uint32_t i) -> IslandLinks & { return contacts.contact_islands[i]; },
                        [&](uint32_t i) {
                            const Contacts::Contact &contact = contacts.contacts[i];
                            const uint32_t a = bodies.pool[contact.body_index[0]]->island.island;
                            const uint32_t b = bodies.pool[contact.body_index[1]]->island.island;
                            contact_edges += a != NONE && b != NONE;
                            if (!valid_edge(island.contact_edges, contacts.contact_islands[i], i, contact.body_index[0], contact.body_index[1], bodies)) return false;
                            return contact.touching && (contact.colour != contacts::NO_COLOUR) == (set_index == solver_set::AWAKE) &&
                                   (a == id || b == id) && (a == NONE || a == id) && (b == NONE || b == id);
                        })) {
            return false;
        }
        if (!list_holds(island.joints, id, [&](uint32_t i) -> IslandLinks & { return constraints::get(constraints, i)->island; },
                        [&](uint32_t i) {
                            const ConstraintBase &joint = *constraints::get(constraints, i);
                            if (!valid_edge(island.joint_edges, joint.island, i, joint.body_index_a, joint.body_index_b, bodies)) return false;
                            joint_edges += joint.island.index != NONE;
                            return joint.enabled && joint.set_index == set_index && set.joints[joint.local_index] == joint.id &&
                                   (bodies.pool[joint.body_index_a]->island.island == id || bodies.pool[joint.body_index_b]->island.island == id);
                        })) {
            return false;
        }
        if (contact_edges != island.contact_edges.length || joint_edges != island.joint_edges.length) return false;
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

}

TUMBLE_NAMESPACE_END
