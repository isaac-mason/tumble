#include "tumble/util/temp_allocator.h"

#include "tumble/util/assert.h"
#include "tumble/util/mem.h"

TUMBLE_NAMESPACE_BEGIN

TempAllocator::~TempAllocator() {
    temp_allocator::rewind(*this, 0);
    util::free_bytes(block, capacity);
}

namespace temp_allocator {

void *allocate(TempAllocator &temp, uint32_t bytes) {
    TUMBLE_ASSERT(temp.count < TempAllocator::MAX_ALLOCATIONS);
    const uint32_t aligned = (uint32_t)util::align_up(bytes == 0 ? 1 : bytes, util::MIN_ALIGNMENT);
    TempAllocator::Allocation &allocation = temp.allocations[temp.count++];
    allocation.bytes = aligned;
    allocation.heap = temp.top + aligned > temp.capacity;
    if (allocation.heap) {
        allocation.data = static_cast<uint8_t *>(util::alloc_bytes(aligned));
    } else {
        allocation.data = temp.block + temp.top;
        temp.top += aligned;
    }
    temp.demand += aligned;
    if (temp.demand > temp.peak_demand) temp.peak_demand = temp.demand;
    return allocation.data;
}

void rewind(TempAllocator &temp, Mark mark) {
    TUMBLE_ASSERT(mark <= temp.count);
    while (temp.count > mark) {
        const TempAllocator::Allocation &allocation = temp.allocations[--temp.count];
        if (allocation.heap) {
            util::free_bytes(allocation.data, allocation.bytes);
        } else {
            temp.top -= allocation.bytes;
        }
        temp.demand -= allocation.bytes;
    }
}

void grow(TempAllocator &temp) {
    TUMBLE_ASSERT(temp.count == 0);
    if (temp.peak_demand <= temp.capacity) return;
    util::free_bytes(temp.block, temp.capacity);
    temp.capacity = temp.peak_demand + temp.peak_demand / 2;
    temp.block = static_cast<uint8_t *>(util::alloc_bytes(temp.capacity));
}

}  // namespace temp_allocator

TUMBLE_NAMESPACE_END
