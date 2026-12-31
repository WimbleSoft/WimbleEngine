#include "memory/budget_scope.h"
#include "support/test.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/memory/budget.h"

#include <algorithm>
#include <barrier>
#include <thread>
#include <vector>

using namespace wimble;

namespace {

constexpr usize page = platform::page_size;

} // namespace

TEST_CASE(budget_tracks_current_and_peak) {
    const test::BudgetScope scope(MemoryTag::tests, 16 * page);
    u8* const base = static_cast<u8*>(platform::vm_reserve(16 * page));
    REQUIRE(base != nullptr);

    REQUIRE(memory_commit(MemoryTag::tests, base, 4 * page));
    REQUIRE(memory_commit(MemoryTag::tests, base + 4 * page, 2 * page));
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current, 6 * page);
    memory_decommit(MemoryTag::tests, base + 4 * page, 2 * page);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current, 4 * page);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).peak, 6 * page);
    memory_release(MemoryTag::tests, base, 16 * page, 4 * page);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current, 0);
}

TEST_CASE(budget_refuses_commit_over_limit) {
    const test::BudgetScope scope(MemoryTag::tests, 4 * page);
    u8* const base = static_cast<u8*>(platform::vm_reserve(16 * page));
    REQUIRE(base != nullptr);

    REQUIRE(memory_commit(MemoryTag::tests, base, 3 * page));
    const u64 calls = platform::vm_commit_call_count();
    REQUIRE(!memory_commit(MemoryTag::tests, base + 3 * page, 2 * page));
    REQUIRE_EQ(platform::vm_commit_call_count(), calls);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current, 3 * page);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).peak, 3 * page);
    REQUIRE(memory_commit(MemoryTag::tests, base + 3 * page, page));
    memory_release(MemoryTag::tests, base, 16 * page, 4 * page);
}

TEST_CASE(budget_is_returned_when_the_system_refuses) {
    const test::BudgetScope scope(MemoryTag::tests, 64 * mib);
    const usize bytes = platform::reserve_granularity;
    u8* const base = static_cast<u8*>(platform::vm_reserve(bytes));
    REQUIRE(base != nullptr);
    // Windows rejects a commit past the end of the reserved range.
    const u64 calls = platform::vm_commit_call_count();
    REQUIRE(!memory_commit(MemoryTag::tests, base + bytes - page, 2 * page));
    REQUIRE_EQ(platform::vm_commit_call_count() - calls, 1);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current, 0);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).peak, 0);
    memory_release(MemoryTag::tests, base, bytes, 0);
}

TEST_CASE(budget_gives_memory_back_to_the_system) {
    const test::BudgetScope scope(MemoryTag::tests, page);
    u8* const base = static_cast<u8*>(platform::vm_reserve(page));
    REQUIRE(base != nullptr);
    REQUIRE(memory_commit(MemoryTag::tests, base, page));
    base[0] = 1;
    memory_decommit(MemoryTag::tests, base, page);
    REQUIRE(memory_commit(MemoryTag::tests, base, page));
    REQUIRE_EQ(base[0], 0);
    memory_release(MemoryTag::tests, base, page, page);
    // A released range cannot be committed.
    REQUIRE(!platform::vm_commit(base, page));
}

TEST_CASE(budget_limit_holds_across_threads) {
    constexpr u32 thread_count = 8;
    constexpr usize limit = 7 * page;
    const test::BudgetScope scope(MemoryTag::tests, limit);
    u8* const base = static_cast<u8*>(platform::vm_reserve(thread_count * page));
    REQUIRE(base != nullptr);

    // In each round 8 threads race for 7 pages: exactly one must be refused.
    bool taken[thread_count] = {};
    std::barrier gate(thread_count); // waiting by spinning takes seconds on a loaded machine
    std::vector<std::thread> threads;
    for (u32 t = 0; t < thread_count; ++t) {
        threads.emplace_back([&, t] {
            for (int turn = 0; turn < 3000; ++turn) {
                gate.arrive_and_wait();
                taken[t] = memory_commit(MemoryTag::tests, base + t * page, page);
                gate.arrive_and_wait();
                if (t == 0) {
                    REQUIRE_EQ(std::count(taken, taken + thread_count, true), 7);
                    REQUIRE_EQ(memory_usage(MemoryTag::tests).peak, limit);
                    for (u32 i = 0; i < thread_count; ++i) {
                        if (taken[i]) {
                            memory_decommit(MemoryTag::tests, base + i * page, page);
                        }
                    }
                    set_memory_budget(MemoryTag::tests, limit); // resets the peak value
                    test::progress();
                }
            }
        });
    }
    for (std::thread& thread : threads) {
        thread.join();
    }
    memory_release(MemoryTag::tests, base, thread_count * page, 0);
}

CHILD_CASE(child_budget_changed_in_use) {
    void* const base = platform::vm_reserve(page);
    REQUIRE(base != nullptr);
    REQUIRE(memory_commit(MemoryTag::tests, base, page));
    set_memory_budget(MemoryTag::tests, 2 * page);
}

TEST_CASE(budget_cannot_change_while_in_use) {
    test::require_child_stops("child_budget_changed_in_use", "tag=tests");
}

CHILD_CASE(child_check_memory_fails) {
    check_memory(false, MemoryTag::ecs, 1);
}

TEST_CASE(budget_names_follow_the_tag_order) {
    test::require_child_stops("child_check_memory_fails", "tag=ecs");
}

TEST_CASE(budget_physics_limits) {
    REQUIRE_EQ(memory_usage(MemoryTag::physics).limit, 64 * mib);
    REQUIRE_EQ(memory_usage(MemoryTag::physics_geometry).limit, 128 * mib);
}

#if defined(WIMBLE_ASSERTS)

CHILD_CASE(child_budget_returns_too_much) {
    void* const base = platform::vm_reserve(2 * page);
    REQUIRE(base != nullptr);
    REQUIRE(memory_commit(MemoryTag::tests, base, page));
    memory_decommit(MemoryTag::tests, base, 2 * page);
}

TEST_CASE(budget_stops_when_more_is_returned_than_committed) {
    test::require_child_stops("child_budget_returns_too_much", "more memory returned than committed");
}

CHILD_CASE(child_budget_commits_partial_page) {
    void* const base = platform::vm_reserve(page);
    REQUIRE(base != nullptr);
    (void)memory_commit(MemoryTag::tests, base, 100);
}

TEST_CASE(budget_stops_on_partial_page) {
    test::require_child_stops("child_budget_commits_partial_page", "bytes % platform::page_size == 0");
}

#endif

#if defined(WIMBLE_ASAN)

TEST_CASE(budget_decommit_and_release_remove_poison) {
    const test::BudgetScope scope(MemoryTag::tests, 16 * page);
    u8* const base = static_cast<u8*>(platform::vm_reserve(4 * page));
    REQUIRE(base != nullptr);
    REQUIRE(memory_commit(MemoryTag::tests, base, 4 * page));
    WIMBLE_ASAN_POISON(base, 4 * page);
    memory_decommit(MemoryTag::tests, base + 2 * page, 2 * page);
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(base + 2 * page));
    REQUIRE(WIMBLE_ASAN_IS_POISONED(base));
    memory_release(MemoryTag::tests, base, 4 * page, 2 * page);
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(base));
}

#endif
