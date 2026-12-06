#include "tumble/physics/world.h"

#include "tumble/physics/update.h"
#include "tumble/util/assert.h"
#include "tumble/util/object.h"

TUMBLE_NAMESPACE_BEGIN

namespace world {

// the bodies a world can hold all have an index the id has bits for, and no id is the invalid one
static_assert(body_id::MAX_BODIES - 1 == body_id::MAX_BODY_INDEX, "every body index fits the id's index bits");
static_assert(((body_id::MAX_SEQUENCE << body_id::SEQUENCE_SHIFT) & body_id::BROADPHASE_BIT) == 0, "no sequence reaches the broadphase bit");

World *create(const WorldSettings &settings) {
    World *world = util::create<World>();
    world->settings = settings;
    broadphase::init(world->broadphase, world->settings.layers);
    world->pairs = pairs::create();
    // the pool grows only as far as body_id::MAX_BODIES (bodies::add_slot refuses past it)
    TUMBLE_ASSERT(world->bodies.pool.length <= body_id::MAX_BODIES);
    world->contact_constraints = contact_constraints::create();
    world->constraints = constraints::create();
#ifdef TUMBLE_DEBUG
    world->constraints.owner = world;
#endif
    world->contacts = contacts::create();
    world->islands = islands::create();
    world->ccd = ccd::create();
    uint32_t &worker_count = world->settings.tasks.worker_count;
    if (worker_count < 1) worker_count = 1;
    if (worker_count > MAX_WORKER_COUNT) worker_count = MAX_WORKER_COUNT;
    world->workers.resize(worker_count);
    world->events = events::create_events();
    world->step_index = 0;
    world->delta_time = 0.0f;
    world->previous_time_step = 0.0f;
    return world;
}

void destroy(World *world) {
    TUMBLE_ASSERT(!world::is_stepping(*world));
    ccd::clear(world->ccd, world->bodies, world->temp_allocator);
    util::destroy(world);
}

void set_materials(World &world, const WorldMaterial *materials, uint32_t count) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    collections::Array<WorldMaterial> &table = world.contact_constraints.materials;
    table.length = 0;
    table.reserve(count);
    for (uint32_t i = 0; i < count; i++) table.data[i] = materials[i];
    table.length = count;
    contacts::invalidate_all_recycling(world.contacts);
}

void set_worker_count(World &world, uint32_t count) {
    TUMBLE_ASSERT(!world::is_stepping(world));
    TUMBLE_ASSERT(count >= 1 && count <= MAX_WORKER_COUNT);
    world.workers.resize(count);
    world.settings.tasks.worker_count = count;
}

void step(World &world, float delta_time) { update::step(world, delta_time); }

}  // namespace world

TUMBLE_NAMESPACE_END
