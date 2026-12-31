#include "memory/budget_scope.h"
#include "memory/no_heap.h"
#include "support/test.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/memory/arena.h"

#include <cstring>
#include <limits>
#include <vector>

using namespace wimble;

namespace {

constexpr usize step = 64 * kib;

[[maybe_unused]] constexpr u8 live_byte = 0x5A;

} // namespace

TEST_CASE(arena_aligns_without_overlap) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    struct Piece {
        u8* data;
        usize bytes;
        u8 stamp;
    };
    std::vector<Piece> pieces;
    u8 stamp = 1;
    for (int turn = 0; turn < 3; ++turn) {
        for (usize alignment = 1; alignment <= 4096; alignment *= 2) {
            const usize bytes = alignment + 3;
            u8* const data = static_cast<u8*>(arena.alloc(bytes, alignment));
            REQUIRE(data != nullptr);
            REQUIRE_EQ(reinterpret_cast<std::uintptr_t>(data) % alignment, 0);
            std::memset(data, stamp, bytes);
            pieces.push_back({data, bytes, stamp});
            ++stamp;
        }
    }
    for (const Piece& piece : pieces) {
        for (usize i = 0; i < piece.bytes; ++i) {
            REQUIRE_EQ(piece.data[i], piece.stamp);
        }
    }
}

TEST_CASE(arena_default_alignment_is_16_and_arrays_use_their_type) {
    struct alignas(64) Line {
        u8 bytes[64];
    };
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    REQUIRE(arena.alloc(1, 1) != nullptr);
    void* const plain = arena.alloc(8);
    REQUIRE(plain != nullptr);
    REQUIRE_EQ(reinterpret_cast<std::uintptr_t>(plain) % 16, 0);
    REQUIRE(arena.alloc(1, 1) != nullptr);
    Line* const line = arena.alloc_array<Line>(1);
    REQUIRE(line != nullptr);
    REQUIRE_EQ(reinterpret_cast<std::uintptr_t>(line) % 64, 0);
}

TEST_CASE(arena_commits_in_steps_on_demand) {
    Arena arena;
    const u64 calls = platform::vm_commit_call_count();
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    REQUIRE_EQ(platform::vm_commit_call_count() - calls, 0);

    REQUIRE(arena.alloc(100) != nullptr);
    REQUIRE_EQ(arena.committed(), step);
    REQUIRE(arena.alloc(step - 200) != nullptr);
    REQUIRE_EQ(platform::vm_commit_call_count() - calls, 1);

    // A request larger than the step is met in a single call.
    void* const large = arena.alloc(3 * step);
    REQUIRE(large != nullptr);
    REQUIRE_EQ(arena.committed(), 4 * step);
    REQUIRE_EQ(platform::vm_commit_call_count() - calls, 2);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current, 4 * step);
    // It crashes here if a page was left uncommitted.
    std::memset(large, 0xAB, 3 * step);
}

TEST_CASE(arena_commits_when_only_padding_crosses_the_limit) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    REQUIRE(arena.alloc(step - 8, 1) != nullptr);
    REQUIRE(arena.alloc(8, 64) != nullptr);
    REQUIRE_EQ(arena.committed(), 2 * step);
}

TEST_CASE(arena_commit_step_is_used_and_clipped_to_the_reserve) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 3 * step, .commit_step = 2 * step}));
    REQUIRE(arena.alloc(1) != nullptr);
    REQUIRE_EQ(arena.committed(), 2 * step);
    REQUIRE(arena.alloc(2 * step) != nullptr);
    REQUIRE_EQ(arena.committed(), 3 * step);
}

TEST_CASE(arena_initial_commit_is_rounded_to_a_page) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib, .initial_commit = 100}));
    REQUIRE_EQ(arena.committed(), platform::page_size);
}

TEST_CASE(arena_rewind_reuses_and_keeps_older_data) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    u32* const kept = arena.alloc_array<u32>(10);
    REQUIRE(kept != nullptr);
    for (u32 i = 0; i < 10; ++i) {
        kept[i] = i * 7;
    }
    const ArenaMark mark = arena.mark();
    void* const first = arena.alloc(1000);
    REQUIRE(first != nullptr);
    std::memset(first, 0xFF, 1000);
    arena.rewind(mark);
    REQUIRE(arena.alloc(1000) == first);
    for (u32 i = 0; i < 10; ++i) {
        REQUIRE_EQ(kept[i], i * 7);
    }
}

TEST_CASE(arena_reset_keeps_commit) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    void* const first = arena.alloc(5 * step);
    REQUIRE(first != nullptr);
    const usize committed = arena.committed();
    const u64 calls = platform::vm_commit_call_count();
    arena.reset();
    REQUIRE_EQ(arena.used(), 0);
    REQUIRE_EQ(arena.committed(), committed);
    REQUIRE(arena.alloc(5 * step) == first);
    REQUIRE_EQ(platform::vm_commit_call_count(), calls);
}

TEST_CASE(arena_returns_null_when_reserve_is_full) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 2 * step}));
    REQUIRE(arena.alloc(step) != nullptr);
    const usize used = arena.used();
    REQUIRE(arena.alloc(step + 1) == nullptr);
    // If start + bytes overflowed it would wrap to a small number and be accepted by mistake.
    REQUIRE(arena.alloc(std::numeric_limits<usize>::max() - 8) == nullptr);
    REQUIRE(arena.alloc_array<u64>(std::numeric_limits<usize>::max() / 8 + 2) == nullptr);
    REQUIRE_EQ(arena.used(), used);
    REQUIRE(arena.alloc(step) != nullptr);
    REQUIRE(arena.alloc(1) == nullptr);
}

TEST_CASE(arena_returns_null_when_budget_is_full) {
    const test::BudgetScope scope(MemoryTag::tests, 2 * step);
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    REQUIRE(arena.alloc(step + 100) != nullptr);
    REQUIRE(arena.alloc(step) == nullptr);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current, 2 * step);
    REQUIRE(arena.alloc(1000) != nullptr);
}

TEST_CASE(arena_refused_growth_changes_nothing) {
    const test::BudgetScope scope(MemoryTag::tests, step);
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    REQUIRE(arena.alloc(100, 1) != nullptr);
    REQUIRE(arena.alloc(step, 64) == nullptr);
    REQUIRE_EQ(arena.used(), 100);
}

TEST_CASE(arena_init_fails_cleanly_over_budget) {
    const test::BudgetScope scope(MemoryTag::tests, step);
    Arena arena;
    REQUIRE(!arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib, .initial_commit = 2 * step}));
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current, 0);
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib, .initial_commit = step}));
    REQUIRE_EQ(arena.committed(), step);
}

TEST_CASE(arena_init_fails_when_address_space_is_not_enough) {
    Arena arena;
    REQUIRE(!arena.init({.tag = MemoryTag::tests, .reserve_bytes = usize{1} << 50}));
}

TEST_CASE(arena_failed_init_returns_address_space) {
    const test::BudgetScope scope(MemoryTag::tests, 64 * kib);
    for (int i = 0; i < 200; ++i) {
        Arena arena;
        REQUIRE(!arena.init(
            {.tag = MemoryTag::tests, .reserve_bytes = usize{1} << 40, .initial_commit = 128 * kib}));
    }
    test::require_address_space_left();
}

TEST_CASE(arena_does_not_touch_the_heap) {
    test::require_no_heap([] {
        Arena arena;
        bool ok = arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib});
        for (int i = 0; i < 1000; ++i) {
            ok = ok && arena.alloc(500) != nullptr;
        }
        return ok;
    });
}

#if defined(WIMBLE_ASSERTS)

CHILD_CASE(child_arena_rewinds_forward) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    const ArenaMark older = arena.mark();
    REQUIRE(arena.alloc(64) != nullptr);
    const ArenaMark newer = arena.mark();
    arena.rewind(older);
    arena.rewind(newer);
}

TEST_CASE(arena_stops_on_rewind_to_a_newer_mark) {
    test::require_child_stops("child_arena_rewinds_forward", "target.offset <= offset_");
}

CHILD_CASE(child_arena_bad_alignment) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    (void)arena.alloc(8, test::opaque(usize{24}));
}

TEST_CASE(arena_stops_on_alignment_that_is_not_a_power_of_two) {
    test::require_child_stops("child_arena_bad_alignment", "has_single_bit(alignment)");
}

#endif

#if defined(WIMBLE_ASAN)

TEST_CASE(arena_poisons_unallocated_memory) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    u8* const first = static_cast<u8*>(arena.alloc(64));
    REQUIRE(first != nullptr);
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(first));
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(first + 63));
    REQUIRE(WIMBLE_ASAN_IS_POISONED(first + 64));
    REQUIRE(WIMBLE_ASAN_IS_POISONED(first + step - 1));

    const ArenaMark mark = arena.mark();
    u8* const second = static_cast<u8*>(arena.alloc(64));
    REQUIRE(second != nullptr);
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(second));
    arena.rewind(mark);
    REQUIRE(WIMBLE_ASAN_IS_POISONED(second));
    REQUIRE(WIMBLE_ASAN_IS_POISONED(second + 63));
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(first));

    arena.reset();
    REQUIRE(WIMBLE_ASAN_IS_POISONED(first));
    REQUIRE(WIMBLE_ASAN_IS_POISONED(first + 63));
    arena.destroy();
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(first));
}

#elif defined(WIMBLE_ASSERTS)

TEST_CASE(arena_fills_returned_memory) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    u8* const kept = static_cast<u8*>(arena.alloc(64));
    REQUIRE(kept != nullptr);
    std::memset(kept, live_byte, 64);
    const ArenaMark mark = arena.mark();
    u8* const returned = static_cast<u8*>(arena.alloc(64));
    REQUIRE(returned != nullptr);
    std::memset(returned, live_byte, 64);
    arena.rewind(mark);
    REQUIRE_EQ(kept[63], live_byte);
    REQUIRE_EQ(returned[0], retired_byte);
    REQUIRE_EQ(returned[63], retired_byte);
}

#endif
