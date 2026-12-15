#pragma once

#include "tumble/physics/constraints/constraints.h"
#include "tumble/physics/contacts.h"

TUMBLE_NAMESPACE_BEGIN

namespace constraint_graph {

constexpr uint32_t COLOUR_COUNT = 24;
constexpr uint32_t OVERFLOW_COLOUR = COLOUR_COUNT - 1;
constexpr uint32_t DYNAMIC_COUNT = COLOUR_COUNT - 4;

inline uint32_t colour_of_group(uint32_t group) { return group == 0 ? OVERFLOW_COLOUR : group - 1; }

constexpr uint32_t SIDE_COUNT = 3;
constexpr uint32_t SINGLE_LISTS = SIDE_COUNT * manifold::MAX_CONTACT_POINTS;

inline uint8_t contact_list(const Contacts::RowRange &range, uint32_t colour) {
    if (colour == OVERFLOW_COLOUR || range.count == 0) return 0;
    return (uint8_t)(1 + (uint32_t)range.side + (range.count == 1 ? (range.points - 1) * SIDE_COUNT : SINGLE_LISTS));
}

inline bool needs_regroup(const Contacts &contacts, uint32_t index) {
    const auto &contact = contacts.contacts[index];
    const auto &range = contacts.row_ranges[index];
    return contact.graph_list != contact_list(range, contact.colour) || contact.graph_restitution != range.has_restitution;
}

struct Colour {
    uint32_t occupied = 0;
    uint32_t restitution_count = 0;
    collections::Array<uint32_t> contacts;
    collections::Array<uint32_t> singles[SINGLE_LISTS];
    collections::Array<uint32_t> multiple[SIDE_COUNT];
    collections::Array<ConstraintId> joints;

    collections::Array<uint32_t> &list(uint32_t index) {
        if (!index) return contacts;
        return index <= SINGLE_LISTS ? singles[index - 1] : multiple[index - 1 - SINGLE_LISTS];
    }
};

}

struct ConstraintGraph {
    collections::Array<uint32_t> body_colours;
    constraint_graph::Colour colours[constraint_graph::COLOUR_COUNT];

    const constraint_graph::Colour &group(uint32_t index) const {
        return colours[constraint_graph::colour_of_group(index)];
    }
};

namespace constraint_graph {

void add_contact(ConstraintGraph &graph, Contacts &contacts, const Bodies &bodies, uint32_t index);
void regroup_contact(ConstraintGraph &graph, Contacts &contacts, uint32_t index);
void remove_contact(ConstraintGraph &graph, Contacts &contacts, uint32_t index);
void add_joint(ConstraintGraph &graph, ConstraintBase &joint, const Bodies &bodies);
void remove_joint(ConstraintGraph &graph, Constraints &constraints, ConstraintBase &joint);

}

TUMBLE_NAMESPACE_END
