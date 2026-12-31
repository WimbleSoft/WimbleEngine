#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/race_point.h"
#include "wimble/core/types.h"

#include <atomic>

namespace wimble {

// Counts unfinished jobs. Usually lives on the waiter's stack and can be reused after wait returns. Only one worker can
// wait at a time. While the counter is zero only its owner adds jobs; while one of its jobs runs, that job can add to
// the same counter too.
//
// A job waits only on the counter of the jobs it submitted itself and those they submitted, the reason is in JobSystem.
//
// It sits in its own cache line: every finishing job writes it, and workers reading fields next to it would wait.
class alignas(64) JobCounter {
public:
    JobCounter() = default;
    ~JobCounter() { WIMBLE_ASSERT(done(), "job counter destroyed before its jobs finished"); }
    JobCounter(const JobCounter&) = delete;
    JobCounter& operator=(const JobCounter&) = delete;

private:
    friend class JobSystem;

    static constexpr u32 waiter_shift = 32;

    static constexpr u32 remaining(u64 value) { return static_cast<u32>(value & 0xFFFFFFFF); }
    static constexpr u32 waiter(u64 value) { return static_cast<u32>(value >> waiter_shift); }

    // Relaxed is enough: the job is published from the queue with release, and whoever adds is either the owner or
    // keeps the counter above zero.
    void add(u32 count = 1) { value_.fetch_add(count, std::memory_order_relaxed); }

    // The number of the worker to wake + 1, or 0 if there is none. After the decrement the counter's memory may be
    // gone, so the information is read only from the returned value.
    [[nodiscard]] u32 complete() {
        const u64 before = value_.fetch_sub(1, std::memory_order_acq_rel);
        WIMBLE_ASSERT(remaining(before) != 0);
        return remaining(before) == 1 ? waiter(before) : 0;
    }

    // Acquire pairs with the complete of all jobs: every change in between is an RMW, so the chain does not break.
    [[nodiscard]] bool done() const { return remaining(value_.load(std::memory_order_acquire)) == 0; }

    // False if the counter is already zero. Registration and decrement are on the same atomic: either zero is seen here
    // or the one decrementing sees the registration. The registration stays until wait ends.
    [[nodiscard]] bool add_waiter(u32 worker) {
        const u64 current = value_.load(std::memory_order_acquire);
        if (waiter(current) == worker + 1) {
            return remaining(current) != 0;
        }
        WIMBLE_RACE_POINT();
        // Release: the waiter's read of the wake value comes before the decrementer's increment of it.
        const u64 before = value_.fetch_add(u64{worker + 1} << waiter_shift, std::memory_order_acq_rel);
        WIMBLE_CHECK(waiter(before) == 0, "workers %u and %u wait on the same counter", waiter(before) - 1, worker);
        return remaining(before) != 0;
    }

    // By the waiter, after it sees done(). At that moment nobody else touches the counter.
    void clear_waiter() {
        if (value_.load(std::memory_order_relaxed) != 0) {
            value_.store(0, std::memory_order_relaxed);
        }
    }

    static_assert(std::atomic<u64>::is_always_lock_free);

    // The low 32 bits are the remaining jobs, the high 32 bits the number of the waiting worker + 1.
    std::atomic<u64> value_{0};
};

} // namespace wimble
