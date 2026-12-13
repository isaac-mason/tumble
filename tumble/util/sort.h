#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/util/construct.h"
#include "tumble/util/mem.h"

TUMBLE_NAMESPACE_BEGIN

namespace sort {

/** an element moved, which for plain data is a copy */
template <typename T>
inline void assign(T &out, T &value) {
    out = util::move(value);
}

/** stable, in place; `before` is a strict weak ordering, `copy(out, value)` moves an element */
template <typename T, typename Before, typename Copy>
inline void insertion_sort(T *begin, T *end, Before before, Copy copy) {
    if (end - begin < 2) return;
    for (T *i = begin + 1; i < end; i++) {
        if (!before(*i, *(i - 1))) continue;
        T moving;
        copy(moving, *i);
        T *j = i;
        do {
            copy(*j, *(j - 1));
            j--;
        } while (j > begin && before(moving, *(j - 1)));
        copy(*j, moving);
    }
}

template <typename T, typename Before>
inline void insertion_sort(T *begin, T *end, Before before) {
    insertion_sort(begin, end, before, assign<T>);
}

/** runs of this many are insertion sorted before the merges start */
constexpr uint32_t MERGE_RUN = 8;

/** ranges of at most this many are insertion sorted instead of radix sorted */
constexpr uint32_t INSERTION_SORT_LIMIT = 32;

/** stable, bottom-up over insertion-sorted runs, through `scratch` (room for the range); the result is in place */
template <typename T, typename Before>
inline void merge_sort(T *begin, T *end, Before before, T *scratch) {
    const uint32_t count = (uint32_t)(end - begin);
    if (count < 2) return;
    for (uint32_t start = 0; start < count; start += MERGE_RUN)
        insertion_sort(begin + start, begin + (start + MERGE_RUN < count ? start + MERGE_RUN : count), before);
    T *source = begin;
    T *target = scratch;
    for (uint32_t width = MERGE_RUN; width < count; width *= 2) {
        for (uint32_t start = 0; start < count; start += 2 * width) {
            const uint32_t middle = start + width < count ? start + width : count;
            const uint32_t stop = start + 2 * width < count ? start + 2 * width : count;
            uint32_t left = start;
            uint32_t right = middle;
            for (uint32_t out = start; out < stop; out++) {
                // the left run wins ties, which keeps the sort stable
                if (left < middle && (right >= stop || !before(source[right], source[left]))) {
                    target[out] = util::move(source[left++]);
                } else {
                    target[out] = util::move(source[right++]);
                }
            }
        }
        T *swap = source;
        source = target;
        target = swap;
    }
    if (source == begin) return;
    if constexpr (__is_trivially_copyable(T)) {
        util::copy(begin, source, count * sizeof(T));
    } else {
        for (uint32_t i = 0; i < count; i++) begin[i] = util::move(source[i]);
    }
}

/** lsd over the bytes the keys don't all share, through `scratch`; returns whichever of the two holds the result */
template <typename T, typename Key>
inline T *radix_sort_by(T *items, T *scratch, uint32_t count, Key key) {
    if (count <= INSERTION_SORT_LIMIT) {
        insertion_sort(items, items + count, [&key](const T &a, const T &b) { return key(a) < key(b); });
        return items;
    }
    uint32_t counts[8][256];
    util::zero(counts, sizeof(counts));
    for (uint32_t i = 0; i < count; i++) {
        const uint64_t k = key(items[i]);
        for (uint32_t digit = 0; digit < 8; digit++) counts[digit][(k >> (digit * 8)) & 0xff]++;
    }
    T *from = items;
    T *to = scratch;
    for (uint32_t digit = 0; digit < 8; digit++) {
        const uint32_t shift = digit * 8;
        uint32_t *digit_counts = counts[digit];
        if (digit_counts[(key(from[0]) >> shift) & 0xff] == count) continue;
        uint32_t sum = 0;
        for (uint32_t b = 0; b < 256; b++) {
            const uint32_t offset = sum;
            sum += digit_counts[b];
            digit_counts[b] = offset;
        }
        for (uint32_t i = 0; i < count; i++) to[digit_counts[(key(from[i]) >> shift) & 0xff]++] = from[i];
        T *swap = from;
        from = to;
        to = swap;
    }
    return from;
}

}  // namespace sort

TUMBLE_NAMESPACE_END
