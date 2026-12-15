#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/broadphase/broadphase.h"
#include "tumble/physics/constraints/constraint_graph.h"
#include "tumble/physics/contacts.h"
#include "tumble/physics/island_links.h"
#include "tumble/physics/pairs.h"
#include "tumble/physics/worker.h"
#include "tumble/physics/world_settings.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct World;

/** the ends and length of the bodies, contacts or joints of an island, in the order they joined it */
struct IslandList {
    uint32_t head = islands::NONE;
    uint32_t tail = islands::NONE;
    uint32_t count = 0;
};

struct IslandEdge {
    uint32_t id;
    uint32_t a;
    uint32_t b;
};

/**
 * the dynamic bodies that touch or are jointed, directly or through each other, with the contacts that make constraints
 * between them and the joints. a contact or joint to a static or kinematic body belongs to the island of its dynamic
 * body. disconnected parts can stay together until a body is ready to sleep. an island sleeps and wakes as a whole
 */
struct Island {
    /** the awake set or the sleeping set holding it; solver_set::NONE for a free record */
    uint32_t set_index = solver_set::NONE;
    /** its place in the awake set's islands */
    uint32_t local_index = 0;
    IslandList bodies;
    IslandList contacts;
    IslandList joints;
    /** dynamic pairs for union-find, independent of the order in the wake lists */
    collections::Array<IslandEdge> contact_edges;
    collections::Array<IslandEdge> joint_edges;
    /** the contacts and joints that left it since it was last split, so it may have come apart */
    uint32_t constraint_remove_count = 0;
    /** Islands::stamp of the last step a body of it stayed awake in */
    uint32_t awake_stamp = 0;
};

struct SplitCandidate {
    uint32_t id;
    uint32_t components;
    uint32_t *scratch;
};

struct Islands {
    ConstraintGraph graph;
    /** by island id; a free record is kept for the next island to take */
    collections::Array<Island> list;
    collections::Array<uint32_t> free_ids;
    /** union-find by body index, each dynamic body its own root outside a split */
    collections::Array<uint32_t> parents;
    /** the step whose end is in progress, which an island's awake_stamp is compared with */
    uint32_t stamp;
    /** the dynamic bodies that ended the step ready to sleep */
    collections::Array<BodyId> sleepy;
    collections::Array<SplitCandidate> candidates;
    bool split_pending;
    bool finish_split_requested;
};

namespace islands {

Islands create();

void add_body(World &world, RigidBody &body);
void remove_body(World &world, RigidBody &body);

void link_contact(World &world, int32_t contact_index);
/** the contact out of its island, if in one, which may now have come apart */
void unlink_contact(Islands &islands, Contacts &contacts, int32_t contact_index);

/**
 * the joint joins the island of its dynamic body, or the islands of its two, which merge. a sleeping body is woken
 * when the joint's other body is awake or sleeping apart from it. a joint with no dynamic body joins none
 */
void link_joint(World &world, ConstraintBase &joint);
/** the joint out of its island and set, if in one, which may now have come apart */
void unlink_joint(World &world, ConstraintBase &joint);

/** the sleeping set woken: its bodies, joints and island moved to the awake set, and each body's sleep timer reset */
void wake_set(World &world, uint32_t set_index);
/** a body that made no island (a kinematic one) in its own sleeping set; a body out of the awake set is left as it is */
void sleep_lone_body(World &world, RigidBody &body);
/**
 * the dynamic body's island asleep whole, split first when it may have come apart; false when it is not in the awake set
 * or its island has a joint to a kinematic body, which keeps it awake
 */
bool sleep_body(World &world, RigidBody &body);

void begin_finish(Islands &islands);
void finish_body(FinishOutput &out, Islands &islands, RigidBody *body, BodySim &sim, const WorldSettings &settings, float delta_time);
void merge_finish(Islands &islands, FinishOutput &out);
struct SplitTasks {
    World *world;
    collections::Span<uint32_t> scratch;
    uint32_t next;
    uint32_t remaining;
    bool finishing;
    uint32_t count;
    void *handles[MAX_WORKER_COUNT];
};

void enqueue_split(World &world, SplitTasks &tasks);
void finish_split(SplitTasks &tasks);
/** puts to sleep each awake island no body kept awake */
void sleep_islands(World &world);

}  // namespace islands

TUMBLE_NAMESPACE_END
