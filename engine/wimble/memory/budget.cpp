#include "wimble/memory/budget.h"

#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"

#include <atomic>

namespace wimble {

namespace {

struct alignas(64) Budget {
    constexpr Budget(const char* tag_name, usize initial_limit) : name(tag_name), limit(initial_limit) {}

    const char* name;
    std::atomic<usize> limit;
    std::atomic<usize> current{0};
    std::atomic<usize> peak{0};
};

static_assert(std::atomic<usize>::is_always_lock_free);

// In MemoryTag order.
constinit Budget g_budgets[] = {
    {"jobs", 64 * mib},     {"ecs", 1024 * mib},    {"commands", 256 * mib},
    {"frame", 256 * mib},   {"gpu", 64 * mib},      {"physics", 72 * mib},
    {"physics_geometry", 128 * mib}, {"samples", 512 * mib}, {"tests", 1024 * mib},
};
static_assert(sizeof(g_budgets) / sizeof(g_budgets[0]) == static_cast<usize>(MemoryTag::count));

Budget& budget_of(MemoryTag tag) {
    WIMBLE_ASSERT(tag < MemoryTag::count);
    return g_budgets[static_cast<usize>(tag)];
}

void give_back(MemoryTag tag, usize bytes) {
    const usize before = budget_of(tag).current.fetch_sub(bytes, std::memory_order_relaxed);
    WIMBLE_ASSERT(before >= bytes, "more memory returned than committed");
}

} // namespace

void set_memory_budget(MemoryTag tag, usize limit) {
    Budget& budget = budget_of(tag);
    const usize current = budget.current.load(std::memory_order_relaxed);
    WIMBLE_CHECK(current == 0, "budget changed while in use: tag=%s committed=%zu", budget.name, current);
    budget.limit.store(limit, std::memory_order_relaxed);
    budget.peak.store(0, std::memory_order_relaxed);
}

MemoryUsage memory_usage(MemoryTag tag) {
    const Budget& budget = budget_of(tag);
    return {budget.limit.load(std::memory_order_relaxed), budget.current.load(std::memory_order_relaxed),
            budget.peak.load(std::memory_order_relaxed)};
}

bool memory_commit(MemoryTag tag, void* address, usize bytes) {
    WIMBLE_ASSERT(bytes % platform::page_size == 0);
    Budget& budget = budget_of(tag);
    const usize limit = budget.limit.load(std::memory_order_relaxed);
    // The space is taken from the budget first: two threads cannot exceed the limit together.
    usize current = budget.current.load(std::memory_order_relaxed);
    do {
        if (bytes > limit - current) {
            return false;
        }
    } while (!budget.current.compare_exchange_weak(current, current + bytes, std::memory_order_relaxed));

    if (!platform::vm_commit(address, bytes)) {
        give_back(tag, bytes);
        return false;
    }

    const usize reached = current + bytes;
    usize peak = budget.peak.load(std::memory_order_relaxed);
    while (peak < reached && !budget.peak.compare_exchange_weak(peak, reached, std::memory_order_relaxed)) {
    }
    return true;
}

void memory_decommit(MemoryTag tag, void* address, usize bytes) {
    WIMBLE_ASSERT(bytes % platform::page_size == 0);
    WIMBLE_ASAN_UNPOISON(address, bytes);
    platform::vm_decommit(address, bytes);
    give_back(tag, bytes);
}

void memory_release(MemoryTag tag, void* base, usize reserved_bytes, usize committed_bytes) {
    WIMBLE_ASAN_UNPOISON(base, committed_bytes);
    platform::vm_release(base, reserved_bytes);
    give_back(tag, committed_bytes);
}

void check_memory(bool ok, MemoryTag tag, usize requested) {
    const MemoryUsage usage = memory_usage(tag);
    WIMBLE_CHECK(ok, "out of memory: tag=%s requested=%zu committed=%zu limit=%zu", budget_of(tag).name, requested,
                 usage.current, usage.limit);
}

} // namespace wimble
