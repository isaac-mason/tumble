#pragma once

#include "tumble/config.h"
#include "tumble/physics/world.h"

TUMBLE_NAMESPACE_BEGIN

namespace update {

/**
 * finds pairs and contacts, links the islands of the contacts that start touching and wakes the sleeping islands they
 * reach, solves the awake set and puts to sleep the islands at rest, telling the world's contact listener as it goes
 */
void step(World &world, float delta_time);

}  // namespace update

TUMBLE_NAMESPACE_END
