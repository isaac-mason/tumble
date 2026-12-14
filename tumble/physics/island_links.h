#pragma once

#include <stdint.h>

#include "tumble/config.h"

TUMBLE_NAMESPACE_BEGIN

namespace islands {

/** the end of an island's list, a body, contact or joint in no island, and the id of no island */
constexpr uint32_t NONE = 0xffffffffu;

}  // namespace islands

/** what a body, contact or joint keeps of its island: which one, and its neighbours in the island's list of its kind */
struct IslandLinks {
    uint32_t island = islands::NONE;
    uint32_t prev = islands::NONE;
    uint32_t next = islands::NONE;
    /** a dynamic edge's index or a body's component during a split */
    uint32_t index = islands::NONE;
};

TUMBLE_NAMESPACE_END
