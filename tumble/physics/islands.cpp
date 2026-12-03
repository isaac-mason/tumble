#include "tumble/physics/islands.h"

#include "tumble/physics/body/motion_type.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/rigid_body_step.h"
#include "tumble/physics/body/sleep.h"
#include "tumble/util/assert.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace islands {

using sleep::INACTIVE_BODY_INDEX;

Islands create() {
    Islands islands = {};
    return islands;
}

template <typename T>
static void fill(collections::Array<T> &array, uint32_t length, T value) {
    array.reserve(length);
    for (uint32_t i = 0; i < length; i++) array.data[i] = value;
    array.length = length;
}

void prepare(Islands &islands, const Bodies &bodies, const Constraints &constraints, uint32_t num_contact_constraints) {
    // body.island_index is assigned for every active body in finalize and cleared when a body leaves the active set
    // (sleep::remove_body_from_active_bodies), so there is no pool-wide reset here
    release(islands);

    const uint32_t num_active_bodies = bodies::awake_count(bodies);
    islands.body_links.reserve(num_active_bodies);
    for (uint32_t i = 0; i < num_active_bodies; i++) islands.body_links.data[i] = i;
    islands.body_links.length = num_active_bodies;
    fill(islands.body_islands, num_active_bodies, 0u);

    // contact_links is indexed by contact constraint index, every entry unlinked until link_contact
    fill(islands.contact_links, num_contact_constraints, INACTIVE_BODY_INDEX);

    // filled by link_constraint
    islands.constraint_links.reserve(constraints.list.length);
    islands.constraint_ids.reserve(constraints.list.length);
}

void release(Islands &islands) {
    islands.body_links.length = 0;
    islands.body_islands.length = 0;
    islands.contact_links.length = 0;
    islands.constraint_links.length = 0;
    islands.constraint_ids.length = 0;
    islands.islands.length = 0;
    islands.island_bodies.length = 0;
    islands.island_contacts.length = 0;
    islands.island_constraints.length = 0;
    islands.sorted.length = 0;
    islands.awake.length = 0;
    islands.sleeping_bodies.length = 0;
}

/** the lowest body index in an island chain; follows the chain without path compression, which link_bodies does */
static uint32_t get_lowest_body_index(const Islands &islands, uint32_t body_index) {
    uint32_t index = body_index;
    while (islands.body_links[index] != index) index = islands.body_links[index];
    return index;
}

void link_bodies(Islands &islands, const Bodies &bodies, uint32_t active_index_a, uint32_t active_index_b) {
    // both need to be active, we don't want to create an island with static objects
    const uint32_t max_active_bodies = bodies::awake_count(bodies);
    if (active_index_a >= max_active_bodies || active_index_b >= max_active_bodies) return;

    // follow the chains until we get to the bodies with the lowest index
    const uint32_t first_link_to = get_lowest_body_index(islands, active_index_a);
    const uint32_t second_link_to = get_lowest_body_index(islands, active_index_b);

    // if the targets are the same, the bodies are already connected
    if (first_link_to == second_link_to) return;

    // we always link the highest to the lowest
    if (first_link_to < second_link_to) {
        islands.body_links[second_link_to] = first_link_to;
    } else {
        islands.body_links[first_link_to] = second_link_to;
    }

    // path compression: chains of bodies can become really long, an O(n) loop. point the bodies that were passed in
    // straight at the lowest index found (only if lower than their current link)
    const uint32_t lowest_link_to = first_link_to < second_link_to ? first_link_to : second_link_to;
    if (islands.body_links[active_index_a] > lowest_link_to) islands.body_links[active_index_a] = lowest_link_to;
    if (islands.body_links[active_index_b] > lowest_link_to) islands.body_links[active_index_b] = lowest_link_to;
}

/** the body a constraint or contact goes into the island of: the first dynamic one, as only a dynamic body's velocity it changes */
static const RigidBody &first_dynamic(const RigidBody &body_a, const RigidBody &body_b) {
    return body_a.motion_type == MotionType::DYNAMIC ? body_a : body_b;
}

void link_contact(Islands &islands, uint32_t contact_index, const RigidBody &body_a, const RigidBody &body_b) {
    // no union here: that is link_bodies'
    islands.contact_links[contact_index] = bodies::active_index(first_dynamic(body_a, body_b));
}

void link_constraint(Islands &islands, const Bodies &bodies, ConstraintId id, const RigidBody &body_a, const RigidBody &body_b) {
    // the bodies go into one island only when both are dynamic: a constraint cannot change a kinematic body's velocity, so
    // one needs no island with what it is jointed to
    if (body_a.motion_type == MotionType::DYNAMIC && body_b.motion_type == MotionType::DYNAMIC) {
        link_bodies(islands, bodies, bodies::active_index(body_a), bodies::active_index(body_b));
    }

    // the id and its dynamic body's active index, the two arrays grow together
    islands.constraint_ids.push(id);
    islands.constraint_links.push(bodies::active_index(first_dynamic(body_a, body_b)));
}

[[gnu::noinline]] void link_contact_constraints(Islands &islands, const ContactConstraints &contact_constraints, const Contacts &contacts,
                                                const Bodies &bodies) {
    for (uint32_t constraint_index = 0; constraint_index < contact_constraints.contact_indices.length; constraint_index++) {
        const Contacts::Contact &contact = contact_constraints::contact_at(contact_constraints, contacts, constraint_index);
        const RigidBody &body_a = *bodies.pool[contact.body_index[0]];
        const RigidBody &body_b = *bodies.pool[contact.body_index[1]];

        // the bodies go into one island only when both are dynamic: a contact cannot change a kinematic body's velocity,
        // so one needs no island with what it touches
        if (body_a.motion_type == MotionType::DYNAMIC && body_b.motion_type == MotionType::DYNAMIC) {
            link_bodies(islands, bodies, bodies::active_index(body_a), bodies::active_index(body_b));
        }

        link_contact(islands, constraint_index, body_a, body_b);
    }
}

void link_joints(Islands &islands, const Constraints &constraints, const Bodies &bodies) {
    for (uint32_t i = 0; i < islands.joints.length; i++) {
        const ConstraintBase &constraint = *constraints::get(constraints, islands.joints[i]);
        link_constraint(islands, bodies, constraint.id, *bodies.pool[constraint.body_index_a], *bodies.pool[constraint.body_index_b]);
    }
}

static uint32_t island_constraint_count(const Islands::Island &island) { return island.num_contacts + island.num_constraints; }

/**
 * islands.sorted: the island indices by constraint count, largest first, stable, as jolt's IslandBuilder::SortIslands
 * orders them. with no constraints in any island the order stays as built
 */
static void sort_islands_by_size(Islands &islands, TempAllocator &temp) {
    const uint32_t count = islands.islands.length;
    islands.sorted.reserve(count);
    islands.sorted.length = count;
    bool any_constraints = false;
    for (uint32_t i = 0; i < count; i++) {
        islands.sorted[i] = i;
        if (island_constraint_count(islands.islands[i]) != 0) any_constraints = true;
    }
    if (!any_constraints) return;
    uint32_t *scratch = temp_allocator::allocate<uint32_t>(temp, count);
    const Islands::Island *list = islands.islands.data;
    sort::merge_sort(
        islands.sorted.data, islands.sorted.data + count,
        [list](uint32_t a, uint32_t b) { return island_constraint_count(list[a]) > island_constraint_count(list[b]); }, scratch);
    temp_allocator::free(temp, scratch, count);
}

/** a counting sort of `count` items into each island's run of `out`, in index order */
template <typename T, typename IslandOf, typename Item>
static void group_by_island(collections::Span<Islands::Island> list, uint32_t Islands::Island::*first, uint32_t Islands::Island::*num,
                            collections::Array<T> &out, uint32_t count, IslandOf island_of, Item item) {
    for (uint32_t i = 0; i < list.length; i++) list[i].*num = 0;
    uint32_t grouped = 0;
    for (uint32_t i = 0; i < count; i++) {
        const uint32_t island = island_of(i);
        if (island == INACTIVE_BODY_INDEX) continue;
        TUMBLE_ASSERT(island < list.length);
        list[island].*num += 1;
        grouped++;
    }

    uint32_t start = 0;
    for (uint32_t i = 0; i < list.length; i++) {
        list[i].*first = start;
        start += list[i].*num;
        list[i].*num = 0;
    }

    out.reserve(grouped);
    out.length = grouped;
    for (uint32_t i = 0; i < count; i++) {
        const uint32_t island = island_of(i);
        if (island == INACTIVE_BODY_INDEX) continue;
        Islands::Island &target = list[island];
        out[target.*first + target.*num] = item(i);
        target.*num += 1;
    }
}

[[gnu::noinline]] void finalize(Islands &islands, TempAllocator &temp, const Bodies &bodies,
              const WorldSettings &settings) {
    const uint32_t num_active_bodies = bodies::awake_count(bodies);

    // an island index for every active body from the union-find
    uint32_t num_islands = 0;
    for (uint32_t i = 0; i < num_active_bodies; i++) {
        const uint32_t link_to = islands.body_links[i];
        if (link_to != i) {
            // links to another body: take its island (filled in already, as we loop from low to high)
            TUMBLE_ASSERT(link_to < i);
            islands.body_islands[i] = islands.body_islands[link_to];
        } else {
            // links to no other body: the start of a new island
            islands.body_islands[i] = num_islands;
            num_islands++;
        }
    }

    islands.islands.reserve(num_islands);
    islands.islands.length = num_islands;
    const collections::Span<Islands::Island> list = islands.islands;
    // bodies by island, through the awake set (which never holds a pooled slot)
    const uint32_t *body_islands = islands.body_islands.data;
    group_by_island(list, &Islands::Island::first_body, &Islands::Island::num_bodies, islands.island_bodies, num_active_bodies,
                    [body_islands](uint32_t active_index) { return body_islands[active_index]; },
                    [](uint32_t active_index) { return active_index; });

    // contacts by the island of the active body they link to; none when both bodies are static, or the contact never linked
    const uint32_t *contact_links = islands.contact_links.data;
    group_by_island(list, &Islands::Island::first_contact, &Islands::Island::num_contacts, islands.island_contacts,
                    islands.contact_links.length,
                    [contact_links, body_islands](uint32_t contact_index) {
                        const uint32_t active_body_index = contact_links[contact_index];
                        return active_body_index == INACTIVE_BODY_INDEX ? INACTIVE_BODY_INDEX : body_islands[active_body_index];
                    },
                    [](uint32_t contact_index) { return contact_index; });

    // constraints likewise; the island keeps the id, which carries the type, index and sequence
    const uint32_t *constraint_links = islands.constraint_links.data;
    const ConstraintId *constraint_ids = islands.constraint_ids.data;
    group_by_island(list, &Islands::Island::first_constraint, &Islands::Island::num_constraints, islands.island_constraints,
                    islands.constraint_ids.length,
                    [constraint_links, body_islands](uint32_t active_constraint_index) {
                        const uint32_t active_body_index = constraint_links[active_constraint_index];
                        return active_body_index == INACTIVE_BODY_INDEX ? INACTIVE_BODY_INDEX : body_islands[active_body_index];
                    },
                    [constraint_ids](uint32_t active_constraint_index) { return constraint_ids[active_constraint_index]; });

    // the biggest islands first
    sort_islands_by_size(islands, temp);

    // each body's island by its place in the sorted order
    for (uint32_t i = 0; i < list.length; i++) {
        const collections::Span<uint32_t> island_bodies = bodies_of(islands, sorted_island(islands, i));
        for (uint32_t b = 0; b < island_bodies.length; b++) {
            bodies::awake_body(bodies, island_bodies[b]).island_index = (int32_t)i;
        }
    }
    fill(islands.awake, list.length, (uint8_t)(settings.sleeping.allow_sleeping ? 0 : 1));
}

void begin_finish(Islands &islands, const Bodies &bodies) {
    fill(islands.body_awake, bodies::awake_count(bodies), (uint8_t)0);
    islands.num_sleepy = 0;
}

void finish_body(Islands &islands, RigidBody *body, BodySim &sim, Broadphase &broadphase, Pairs &pairs, const WorldSettings &settings,
                 float delta_time, bool refit_after) {
    if (refit_after ? broadphase::escape_body(broadphase, body, sim) : broadphase::update_body(broadphase, body, sim)) pairs::mark_moved(pairs, *body);
    bodies::clear_forces(sim);

    if (settings.sleeping.allow_sleeping && body->motion_type == MotionType::DYNAMIC) {
        const float time_before_sleep = settings.sleeping.time_before_sleep;
        const float max_movement = settings.sleeping.point_velocity_sleep_threshold * time_before_sleep;
        const bool sleepy = sleep::update_sleep_state(*body, sim, delta_time, max_movement, time_before_sleep);
        islands.body_awake[body->local_index] = sleepy ? 0 : 1;
        islands.num_sleepy += sleepy ? 1 : 0;
    }
}

void mark_awake(Islands &islands) {
    for (uint32_t i = 0; i < islands.islands.length; i++) {
        const collections::Span<uint32_t> island_bodies = bodies_of(islands, sorted_island(islands, i));
        for (uint32_t b = 0; b < island_bodies.length; b++) {
            const uint32_t active_index = island_bodies[b];
            if (active_index >= islands.body_awake.length || islands.body_awake[active_index]) {
                islands.awake[i] = 1;
                break;
            }
        }
    }
}

void sleep_islands(Islands &islands, Bodies &bodies, const WorldSettings &settings) {
    if (!settings.sleeping.allow_sleeping) return;

    collections::Array<uint32_t> &sleeping = islands.sleeping_bodies;
    sleeping.length = 0;
    for (uint32_t i = 0; i < islands.islands.length; i++) {
        if (islands.awake[i]) continue;
        const collections::Span<uint32_t> island_bodies = bodies_of(islands, sorted_island(islands, i));
        const uint32_t count_at = sleeping.length;
        sleeping.push(0);
        for (uint32_t b = 0; b < island_bodies.length; b++) {
            const uint32_t body_index = bodies::awake_sims(bodies).data[island_bodies[b]].body_index;
            if (bodies.pool[body_index]->motion_type != MotionType::DYNAMIC) continue;
            sleeping.push(body_index);
            sleeping[count_at]++;
        }
    }

    for (uint32_t next = 0; next < sleeping.length;) {
        const uint32_t count = sleeping[next++];
        if (count == 0) continue;
        const uint32_t set_index = solver_sets::acquire_sleeping_set(bodies.sets);
        bodies.sets.sets[set_index].sims.reserve(count);
        for (uint32_t b = 0; b < count; b++) sleep::sleep_into(bodies, bodies.pool[sleeping[next++]], set_index);
    }
}

}  // namespace islands

TUMBLE_NAMESPACE_END
