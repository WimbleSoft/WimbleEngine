#include "bench.h"
#include "wimble/core/assert.h"
#include "wimble/memory/arena.h"

#include <cstdlib>
#include <vector>

using namespace wimble;

namespace {

// Between 16 and 128 bytes, the same sequence in both measurements.
constexpr usize size_of_allocation(usize i) {
    return 16 + (i % 8) * 16;
}

} // namespace

// Time per allocation, including the single reset at the end of the round.
WIMBLE_BENCHMARK(arena_alloc, {.count = 1'000}, {.count = 10'000}) {
    const usize count = state.count();
    std::vector<void*> pointers(count);
    void** const out = pointers.data();
    Arena arena;
    WIMBLE_CHECK(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 16 * mib}));
    state.measure(count, [&] {
        for (usize i = 0; i < count; ++i) {
            out[i] = arena.alloc(size_of_allocation(i));
        }
        bench::keep(*out);
        arena.reset();
    });
}

// Baseline: time per allocate and free pair. In the arena, reset is the counterpart of free.
WIMBLE_BENCHMARK(arena_baseline_malloc_free, {.count = 1'000}, {.count = 10'000}) {
    const usize count = state.count();
    std::vector<void*> pointers(count);
    void** const out = pointers.data();
    state.measure(count, [&] {
        for (usize i = 0; i < count; ++i) {
            out[i] = std::malloc(size_of_allocation(i));
        }
        bench::keep(*out);
        for (usize i = 0; i < count; ++i) {
            std::free(out[i]);
        }
    });
}
