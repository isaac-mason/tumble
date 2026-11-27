#include "test.h"
#include "tumble/util/alloc.h"
#include "tumble/util/temp_allocator.h"

void test_temp_allocator_overflows_to_the_heap_then_grows_to_fit(TestCtx &ctx) {
    TempAllocator temp;

    const size_t before = util::allocation_count();
    uint32_t *a = temp_allocator::allocate<uint32_t>(temp, 10);
    uint32_t *b = temp_allocator::allocate<uint32_t>(temp, 30);
    CHECK(ctx, util::allocation_count() == before + 2);
    CHECK(ctx, temp.demand == 48 + 128 && temp.peak_demand == 176);
    a[9] = 1;
    b[29] = 2;

    temp_allocator::free(temp, b, 30);
    CHECK(ctx, temp.demand == 48);
    temp_allocator::free(temp, a, 10);
    CHECK(ctx, temp.demand == 0);

    temp_allocator::grow(temp);
    CHECK(ctx, temp.capacity == 264 && temp.block != nullptr);

    const size_t grown = util::allocation_count();
    uint32_t *c = temp_allocator::allocate<uint32_t>(temp, 10);
    uint32_t *d = temp_allocator::allocate<uint32_t>(temp, 30);
    CHECK(ctx, util::allocation_count() == grown);
    CHECK(ctx, (uint8_t *)c == temp.block && (uint8_t *)d == temp.block + 48 && temp.top == 176);
    CHECK(ctx, ((uintptr_t)d & (util::MIN_ALIGNMENT - 1)) == 0);

    temp_allocator::free(temp, d, 30);
    CHECK(ctx, temp.top == 48);
    temp_allocator::free(temp, c, 10);
    CHECK(ctx, temp.top == 0);
    temp_allocator::grow(temp);
    CHECK(ctx, util::allocation_count() == grown && temp.capacity == 264);
}

void test_temp_allocator_frees_the_heap_past_the_block(TestCtx &ctx) {
    const size_t blocks = util::allocated_blocks();
    {
        TempAllocator temp;
        temp_allocator::free(temp, temp_allocator::allocate<float>(temp, 100), 100);
        temp_allocator::grow(temp);
        float *inside = temp_allocator::allocate<float>(temp, 50);
        float *past = temp_allocator::allocate<float>(temp, 1000);
        CHECK(ctx, temp_allocator::allocate<float>(temp, 0) == nullptr);
        CHECK(ctx, (uint8_t *)inside == temp.block && (uint8_t *)past != temp.block + temp.top);
        temp_allocator::free(temp, past, 1000);
        temp_allocator::free(temp, inside, 50);
        CHECK(ctx, temp.top == 0 && temp.demand == 0);
    }
    CHECK(ctx, util::allocated_blocks() == blocks);
}
