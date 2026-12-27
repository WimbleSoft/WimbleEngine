#include "bench.h"
#include "wimble/core/assert.h"
#include "wimble/memory/arena.h"

#include <cstdlib>
#include <vector>

using namespace wimble;

namespace {

// 16 ile 128 bayt arası, iki ölçümde de aynı dizi.
constexpr usize size_of_allocation(usize i) {
    return 16 + (i % 8) * 16;
}

} // namespace

// Ayırma başına süre, tur sonundaki tek reset dahil.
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

// Temel: ayırma ve geri verme çifti başına süre. Arena'da geri vermenin karşılığı reset'tir.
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
