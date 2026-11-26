#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/util/alloc.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct TempAllocator {
    static constexpr uint32_t MAX_ALLOCATIONS = 32;

    struct Allocation {
        uint8_t *data;
        uint32_t bytes;
        bool heap;
    };

    uint8_t *block = nullptr;
    uint32_t capacity = 0;
    uint32_t top = 0;
    uint32_t demand = 0;
    uint32_t peak_demand = 0;
    Allocation allocations[MAX_ALLOCATIONS];
    uint32_t count = 0;

    TempAllocator() = default;
    TempAllocator(const TempAllocator &) = delete;
    TempAllocator &operator=(const TempAllocator &) = delete;
    ~TempAllocator();
};

namespace temp_allocator {

using Mark = uint32_t;

/** from the block when it fits, else from the heap until the next grow */
void *allocate(TempAllocator &temp, uint32_t bytes);
void rewind(TempAllocator &temp, Mark mark);
/** with nothing allocated: the block resized to 1.5x the peak demand when that has outgrown it */
void grow(TempAllocator &temp);

inline Mark mark(const TempAllocator &temp) { return temp.count; }

template <typename T>
inline T *allocate(TempAllocator &temp, uint32_t count) {
    static_assert(__is_trivially_copyable(T));
    static_assert(alignof(T) <= util::MIN_ALIGNMENT);
    return static_cast<T *>(allocate(temp, count * (uint32_t)sizeof(T)));
}

template <typename T>
inline collections::Span<T> allocate_span(TempAllocator &temp, uint32_t length) {
    return {allocate<T>(temp, length), length};
}

}  // namespace temp_allocator

TUMBLE_NAMESPACE_END
