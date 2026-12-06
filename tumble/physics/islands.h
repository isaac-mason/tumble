#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/broadphase/broadphase.h"
#include "tumble/physics/constraints/constraints.h"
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

/**
 * the dynamic bodies that touch or are jointed, directly or through each other, with the contacts that make constraints
 * between them and the joints. a contact or joint to a static or kinematic body belongs to the island of its dynamic
 * body. an island sleeps and wakes as a whole
 */
struct Island {
    /** the awake set or the sleeping set holding it; solver_set::NONE for a free record */
    uint32_t set_index = solver_set::NONE;
    /** its place in the awake set's islands */
    uint32_t local_index = 0;
    IslandList bodies;
    IslandList contacts;
    IslandList joints;
    /** the contacts and joints that left it since it was last split, so it may have come apart */
    uint32_t constraint_remove_count = 0;
    /** Islands::stamp of the last step a body of it stayed awake in */
    uint32_t awake_stamp = 0;
    /** Islands::stamp of the step that listed it to be split, so it is listed once */
    uint32_t split_stamp = 0;
};

struct Islands {
    /** by island id; a free record is kept for the next island to take */
    collections::Array<Island> list;
    collections::Array<uint32_t> free_ids;
    /** the step whose end is in progress, which an island's awake_stamp is compared with */
    uint32_t stamp;
    /** the dynamic bodies that ended the step ready to sleep */
    uint32_t num_sleepy;
    /** the islands the step's end found a body ready to sleep in that may have come apart, in the order found */
    collections::Array<uint32_t> split_candidates;
};

namespace islands {

Islands create();

/** a new island of the awake set holding the dynamic body, and its joints linked */
void add_body(World &world, RigidBody &body);
/** links each of the body's joints in no island, which a body that stopped being dynamic left them in */
void link_joints_of(World &world, RigidBody &body);
/** the dynamic body out of its island, which goes if empty, with its contacts and joints unlinked */
void remove_body(World &world, RigidBody &body);

/**
 * the contact joins the islands of its two dynamic bodies, which merge, its sleeping body or bodies woken. it makes
 * constraints, and is in no island
 */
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

/** the end of a step begins: no body found ready to sleep yet, no island to split */
void begin_finish(Islands &islands);
/**
 * a moved awake body's forces cleared and its sleep test advanced, which keeps its island awake or not, and the ready
 * body counted and its island listed in the output when it may have come apart. only the island's awake stamp is written
 * to the world, the same value by every body of it, so workers may finish their own bodies at once
 */
void finish_body(FinishOutput &out, Islands &islands, RigidBody *body, BodySim &sim, const WorldSettings &settings, float delta_time);
/** the output's ready bodies and islands to split taken into the islands, then emptied of them */
void merge_finish(Islands &islands, FinishOutput &out);
/**
 * splits each island the last step listed that has come apart, in id order, on a task beside the solve when the world has
 * workers and a task system, else here; the handle to finish before bodies are finished, or nullptr when it ran here or there was none
 */
void *enqueue_split(World &world);
/** puts to sleep each awake island no body kept awake */
void sleep_islands(World &world);

/** whether every island's lists, set and links agree with its bodies, contacts and joints, for tests */
bool validate(World &world);

}  // namespace islands

TUMBLE_NAMESPACE_END
