#pragma once

#include "tumble/physics/constraints/constraints.h"

TUMBLE_NAMESPACE_BEGIN

struct Contacts;

namespace constraint_graph {

constexpr uint32_t COLOUR_COUNT = 24;
constexpr uint32_t OVERFLOW_COLOUR = COLOUR_COUNT - 1;
constexpr uint32_t DYNAMIC_COUNT = COLOUR_COUNT - 4;

inline uint32_t colour_of_group(uint32_t group) { return group == 0 ? OVERFLOW_COLOUR : group - 1; }

struct Colour {
    collections::Array<uint32_t> contacts;
    collections::Array<ConstraintId> joints;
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
void remove_contact(ConstraintGraph &graph, Contacts &contacts, uint32_t index);
void add_joint(ConstraintGraph &graph, ConstraintBase &joint, const Bodies &bodies);
void remove_joint(ConstraintGraph &graph, Constraints &constraints, ConstraintBase &joint);

}

TUMBLE_NAMESPACE_END
