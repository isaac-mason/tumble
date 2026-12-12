#include "tumble/physics/constraints/constraint_graph.h"

#include "tumble/physics/contacts.h"
#include "tumble/util/bits.h"

TUMBLE_NAMESPACE_BEGIN

namespace constraint_graph {

static uint32_t assign(ConstraintGraph &graph, const Bodies &bodies, uint32_t a, uint32_t b) {
    auto &used = graph.body_colours;
    if (used.length < bodies.pool.length) used.resize(bodies.pool.length);
    const bool dynamic_a = bodies.pool[a]->motion_type == MotionType::DYNAMIC;
    const bool dynamic_b = bodies.pool[b]->motion_type == MotionType::DYNAMIC;
    TUMBLE_ASSERT(dynamic_a || dynamic_b);
    if (dynamic_a && dynamic_b) {
        const uint32_t available = ~(used[a] | used[b]) & ((1u << DYNAMIC_COUNT) - 1);
        if (available == 0) return OVERFLOW_COLOUR;
        const uint32_t colour = bits::count_trailing_zeros(available);
        used[a] |= 1u << colour;
        used[b] |= 1u << colour;
        return colour;
    }
    uint32_t &mask = used[dynamic_a ? a : b];
    const uint32_t available = ~mask & ((1u << OVERFLOW_COLOUR) - 2);
    if (available == 0) return OVERFLOW_COLOUR;
    const uint32_t colour = 31u - bits::count_leading_zeros(available);
    mask |= 1u << colour;
    return colour;
}

static void release(ConstraintGraph &graph, uint32_t colour, uint32_t a, uint32_t b) {
    if (colour == OVERFLOW_COLOUR) return;
    const uint32_t keep = ~(1u << colour);
    graph.body_colours[a] &= keep;
    graph.body_colours[b] &= keep;
}

void add_contact(ConstraintGraph &graph, Contacts &contacts, const Bodies &bodies, uint32_t index) {
    Contacts::Contact &contact = contacts.contacts[index];
    TUMBLE_ASSERT(contact.colour == contacts::NO_COLOUR);
    contact.colour = assign(graph, bodies, contact.body_index[0], contact.body_index[1]);
    auto &list = graph.colours[contact.colour].contacts;
    contact.graph_index = list.length;
    list.push(index);
}

void remove_contact(ConstraintGraph &graph, Contacts &contacts, uint32_t index) {
    Contacts::Contact &contact = contacts.contacts[index];
    if (contact.colour == contacts::NO_COLOUR) return;
    release(graph, contact.colour, contact.body_index[0], contact.body_index[1]);
    auto &list = graph.colours[contact.colour].contacts;
    TUMBLE_ASSERT(list[contact.graph_index] == index);
    list.swap_remove(contact.graph_index);
    if (contact.graph_index < list.length) contacts.contacts[list[contact.graph_index]].graph_index = contact.graph_index;
    contact.colour = contacts::NO_COLOUR;
}

void add_joint(ConstraintGraph &graph, ConstraintBase &joint, const Bodies &bodies) {
    joint.colour = assign(graph, bodies, joint.body_index_a, joint.body_index_b);
    auto &list = graph.colours[joint.colour].joints;
    joint.graph_index = list.length;
    list.push({&joint, constraint_id::type(joint.id), joint.id});
}

void remove_joint(ConstraintGraph &graph, Constraints &constraints, ConstraintBase &joint) {
    release(graph, joint.colour, joint.body_index_a, joint.body_index_b);
    auto &list = graph.colours[joint.colour].joints;
    TUMBLE_ASSERT(list[joint.graph_index].id == joint.id);
    list.swap_remove(joint.graph_index);
    if (joint.graph_index < list.length) constraints::get(constraints, list[joint.graph_index].id)->graph_index = joint.graph_index;
    joint.colour = ~0u;
}

}

TUMBLE_NAMESPACE_END
