#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/util/alloc.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct TempAllocator {
    uint8_t *block = nullptr;
    uint32_t capacity = 0;
    uint32_t top = 0;
    uint32_t demand = 0;
    uint32_t peak_demand = 0;

    TempAllocator() = default;
    TempAllocator(const TempAllocator &) = delete;
    TempAllocator &operator=(const TempAllocator &) = delete;
    ~TempAllocator();
};

namespace temp_allocator {

/** from the block when it fits, else from the heap until the next grow; nullptr for 0 bytes */
void *allocate(TempAllocator &temp, uint32_t bytes);
/** the most recent allocation still out, with the bytes it asked for */
void free(TempAllocator &temp, void *data, uint32_t bytes);
/** with nothing allocated: the block resized to 1.5x the peak demand when that has outgrown it */
void grow(TempAllocator &temp);

template <typename T>
inline T *allocate(TempAllocator &temp, uint32_t count) {
    static_assert(__is_trivially_copyable(T));
    static_assert(alignof(T) <= util::MIN_ALIGNMENT);
    return static_cast<T *>(allocate(temp, count * (uint32_t)sizeof(T)));
}

template <typename T>
inline void free(TempAllocator &temp, T *data, uint32_t count) {
    free(temp, static_cast<void *>(data), count * (uint32_t)sizeof(T));
}

template <typename T>
inline collections::Span<T> allocate_span(TempAllocator &temp, uint32_t length) {
    return {allocate<T>(temp, length), length};
}

template <typename T>
inline void free_span(TempAllocator &temp, collections::Span<T> span) {
    free(temp, span.data, span.length);
}

}  // namespace temp_allocator

TUMBLE_NAMESPACE_END
