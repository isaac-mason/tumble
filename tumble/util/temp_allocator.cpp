#include "tumble/util/temp_allocator.h"

#include "tumble/util/assert.h"
#include "tumble/util/mem.h"

TUMBLE_NAMESPACE_BEGIN

TempAllocator::~TempAllocator() {
    TUMBLE_ASSERT(demand == 0);
    util::free_bytes(block, capacity);
}

namespace temp_allocator {

static uint32_t aligned_size(uint32_t bytes) { return (uint32_t)util::align_up(bytes, util::MIN_ALIGNMENT); }

void *allocate(TempAllocator &temp, uint32_t bytes) {
    if (bytes == 0) return nullptr;
    const uint32_t aligned = aligned_size(bytes);
    temp.demand += aligned;
    if (temp.demand > temp.peak_demand) temp.peak_demand = temp.demand;
    if (temp.top + aligned > temp.capacity) return util::alloc_bytes(aligned);
    void *data = temp.block + temp.top;
    temp.top += aligned;
    return data;
}

void free(TempAllocator &temp, void *data, uint32_t bytes) {
    if (data == nullptr) {
        TUMBLE_ASSERT(bytes == 0);
        return;
    }
    const uint32_t aligned = aligned_size(bytes);
    TUMBLE_ASSERT(temp.demand >= aligned);
    temp.demand -= aligned;
    uint8_t *const at = static_cast<uint8_t *>(data);
    if (at < temp.block || at >= temp.block + temp.capacity) {
        util::free_bytes(data, aligned);
        return;
    }
    TUMBLE_ASSERT(at + aligned == temp.block + temp.top);
    temp.top -= aligned;
}

void grow(TempAllocator &temp) {
    TUMBLE_ASSERT(temp.demand == 0);
    if (temp.peak_demand <= temp.capacity) return;
    util::free_bytes(temp.block, temp.capacity);
    temp.capacity = temp.peak_demand + temp.peak_demand / 2;
    temp.block = static_cast<uint8_t *>(util::alloc_bytes(temp.capacity));
}

}  // namespace temp_allocator

TUMBLE_NAMESPACE_END
