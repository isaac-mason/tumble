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

static void append_contact(ConstraintGraph &graph, Contacts &contacts, uint32_t index) {
    Contacts::Contact &contact = contacts.contacts[index];
    contact.graph_list = contact_list(contacts.row_ranges[index], contact.colour);
    contact.graph_restitution = contacts.row_ranges[index].has_restitution;
    auto &colour = graph.colours[contact.colour];
    colour.restitution_count += contact.graph_restitution;
    colour.occupied |= 1u << contact.graph_list;
    auto &list = colour.list(contact.graph_list);
    contact.graph_index = list.length;
    list.push(index);
}

static void erase_contact(ConstraintGraph &graph, Contacts &contacts, uint32_t index) {
    Contacts::Contact &contact = contacts.contacts[index];
    auto &colour = graph.colours[contact.colour];
    colour.restitution_count -= contact.graph_restitution;
    auto &list = colour.list(contact.graph_list);
    TUMBLE_ASSERT(list[contact.graph_index] == index);
    list.swap_remove(contact.graph_index);
    if (!list.length) colour.occupied &= ~(1u << contact.graph_list);
    if (contact.graph_index < list.length) contacts.contacts[list[contact.graph_index]].graph_index = contact.graph_index;
}

void add_contact(ConstraintGraph &graph, Contacts &contacts, const Bodies &bodies, uint32_t index) {
    Contacts::Contact &contact = contacts.contacts[index];
    TUMBLE_ASSERT(contact.colour == contacts::NO_COLOUR);
    contact.colour = assign(graph, bodies, contact.body_index[0], contact.body_index[1]);
    append_contact(graph, contacts, index);
}

void regroup_contact(ConstraintGraph &graph, Contacts &contacts, uint32_t index) {
    auto &contact = contacts.contacts[index];
    const auto &range = contacts.row_ranges[index];
    if (contact.graph_list != contact_list(range, contact.colour)) {
        erase_contact(graph, contacts, index);
        append_contact(graph, contacts, index);
    } else {
        graph.colours[contact.colour].restitution_count += (uint32_t)range.has_restitution - contact.graph_restitution;
        contact.graph_restitution = range.has_restitution;
    }
}

void remove_contact(ConstraintGraph &graph, Contacts &contacts, uint32_t index) {
    Contacts::Contact &contact = contacts.contacts[index];
    if (contact.colour == contacts::NO_COLOUR) return;
    release(graph, contact.colour, contact.body_index[0], contact.body_index[1]);
    erase_contact(graph, contacts, index);
    contact.colour = contacts::NO_COLOUR;
}

void add_joint(ConstraintGraph &graph, ConstraintBase &joint, const Bodies &bodies) {
    joint.colour = assign(graph, bodies, joint.body_index_a, joint.body_index_b);
    auto &list = graph.colours[joint.colour].joints;
    joint.graph_index = list.length;
    list.push(joint.id);
}

void remove_joint(ConstraintGraph &graph, Constraints &constraints, ConstraintBase &joint) {
    release(graph, joint.colour, joint.body_index_a, joint.body_index_b);
    auto &list = graph.colours[joint.colour].joints;
    TUMBLE_ASSERT(list[joint.graph_index] == joint.id);
    list.swap_remove(joint.graph_index);
    if (joint.graph_index < list.length) constraints::get(constraints, list[joint.graph_index])->graph_index = joint.graph_index;
    joint.colour = ~0u;
}

}

TUMBLE_NAMESPACE_END
