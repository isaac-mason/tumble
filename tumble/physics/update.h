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

}  // namespace update

TUMBLE_NAMESPACE_END
