#pragma once

#include "tumble/config.h"
#include "tumble/physics/world.h"

TUMBLE_NAMESPACE_BEGIN

namespace update {

/**
 * integrates, finds pairs and contacts, finding pairs again while the contacts wake bodies, solves and updates sleep,
 * telling the world's contact listener as it goes
 */
void step(World &world, float delta_time);

/** the islands of the last step's active bodies, contact constraints and joints */
void build_islands(World &world);

}  // namespace update

TUMBLE_NAMESPACE_END
