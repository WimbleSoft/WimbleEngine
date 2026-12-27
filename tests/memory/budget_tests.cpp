#include "memory/budget_scope.h"
#include "support/test.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/memory/budget.h"

#include <atomic>
#include <string>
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
    memory_release(MemoryTag::tests, base, 4 * page);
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
    memory_release(MemoryTag::tests, base, 4 * page);
}

TEST_CASE(budget_is_returned_when_the_system_refuses) {
    const test::BudgetScope scope(MemoryTag::tests, 64 * mib);
    const usize bytes = platform::reserve_granularity;
    u8* const base = static_cast<u8*>(platform::vm_reserve(bytes));
    REQUIRE(base != nullptr);
    // Ayrılmış aralığın sonunu aşan commit'i Windows reddeder.
    REQUIRE(!memory_commit(MemoryTag::tests, base + bytes - page, 2 * page));
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current, 0);
    memory_release(MemoryTag::tests, base, 0);
}

TEST_CASE(budget_limit_holds_across_threads) {
    constexpr usize limit_pages = 1000;
    constexpr usize thread_count = 8;
    constexpr usize pages_per_thread = 500;
    const test::BudgetScope scope(MemoryTag::tests, limit_pages * page);
    u8* const base = static_cast<u8*>(platform::vm_reserve(thread_count * pages_per_thread * page));
    REQUIRE(base != nullptr);

    std::atomic<usize> committed{0};
    std::vector<std::thread> threads;
    for (usize t = 0; t < thread_count; ++t) {
        threads.emplace_back([&committed, base, t] {
            u8* const own = base + t * pages_per_thread * page;
            for (usize i = 0; i < pages_per_thread; ++i) {
                if (memory_commit(MemoryTag::tests, own + i * page, page)) {
                    committed.fetch_add(1);
                }
            }
        });
    }
    for (std::thread& thread : threads) {
        thread.join();
    }
    REQUIRE_EQ(committed.load(), limit_pages);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current, limit_pages * page);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).peak, limit_pages * page);
    // Burada zehirli bellek yok, aralığın delikli olması sorun değil.
    memory_release(MemoryTag::tests, base, limit_pages * page);
}

CHILD_CASE(child_budget_changed_in_use) {
    void* const base = platform::vm_reserve(page);
    REQUIRE(base != nullptr);
    REQUIRE(memory_commit(MemoryTag::tests, base, page));
    set_memory_budget(MemoryTag::tests, 2 * page);
}

TEST_CASE(budget_cannot_change_while_in_use) {
    const test::ChildResult result = test::run_child("child_budget_changed_in_use");
    REQUIRE_EQ(result.exit_code, 3);
    REQUIRE(result.error.find("tag=tests") != std::string::npos);
}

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
    memory_release(MemoryTag::tests, base, 2 * page);
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(base));
}

#endif
