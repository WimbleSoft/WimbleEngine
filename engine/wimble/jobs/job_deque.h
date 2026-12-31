#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/race_point.h"
#include "wimble/core/types.h"
#include "wimble/jobs/job.h"

#include <atomic>
#include <bit>
#include <cstring>

namespace wimble {

enum class StealResult : u8 {
    taken,
    empty,
    lost, // there was an item and someone else took it; can be retried
};

// A Chase-Lev queue with fixed capacity. The owner adds and takes at the bottom, other threads steal from the top.
// Memory orders: Lê et al., 2013. The indices are numbers that never decrease, the slot index is found with a mask.
class JobDeque {
public:
    static constexpr usize words_per_slot = sizeof(Job) / sizeof(u64);

    // Words are accessed only with load_relaxed and store_relaxed: a slot that wrapped around can be written while a
    // lagging thief reads it. Since it is plain u64 it does not have to be touched at setup, unused pages stay empty.
    struct alignas(64) Slot {
        u64 words[words_per_slot];
    };

    // Called before other threads see the queue.
    void init(Slot* slots, u32 capacity) {
        WIMBLE_ASSERT(std::has_single_bit(capacity));
        slots_ = slots;
        capacity_ = capacity;
    }

    // Owner only. Thieves can make room but cannot fill it, so true stays valid until the next push.
    [[nodiscard]] bool has_room() const {
        // Acquire pairs with the thief's CAS: its read of the slot ends before our rewrite of the slot.
        return bottom_.load(std::memory_order_relaxed) - top_.load(std::memory_order_acquire) < capacity_;
    }

    // Owner only, while has_room() is true.
    void push(const Job& job) {
        WIMBLE_ASSERT(has_room());
        const i64 bottom = bottom_.load(std::memory_order_relaxed);
        write_slot(bottom, job);
        WIMBLE_RACE_POINT();
        // The fence cannot be replaced by a release store: pop also writes bottom with relaxed, and a thief must see
        // the slots when it reads that value too. A fence covers all writes after it.
        std::atomic_thread_fence(std::memory_order_release);
        bottom_.store(bottom + 1, std::memory_order_relaxed);
    }

    // Owner only. Takes the one added last.
    [[nodiscard]] bool pop(Job& job) {
        const i64 old_bottom = bottom_.load(std::memory_order_relaxed);
        // top never goes back: a queue that looks empty here really is empty, no fence is needed.
        if (top_.load(std::memory_order_relaxed) >= old_bottom) {
            return false;
        }
        const i64 index = old_bottom - 1;
        bottom_.store(index, std::memory_order_relaxed);
        WIMBLE_RACE_POINT();
        // Pairs with the fence in steal: either the thief sees the reduced bottom or we see the top it saw.
        std::atomic_thread_fence(std::memory_order_seq_cst);
        i64 top = top_.load(std::memory_order_relaxed);
        if (top < index) {
            read_slot(index, job);
            return true;
        }
        bool taken = false;
        if (top == index) {
            // The last item: races with the thieves on the same CAS.
            read_slot(index, job);
            WIMBLE_RACE_POINT();
            taken = top_.compare_exchange_strong(top, top + 1, std::memory_order_seq_cst, std::memory_order_relaxed);
        }
        WIMBLE_RACE_POINT();
        bottom_.store(old_bottom, std::memory_order_relaxed);
        return taken;
    }

    // Any thread. Takes the oldest item. job is meaningful only if taken.
    [[nodiscard]] StealResult steal(Job& job) {
        // Most queues are empty, a cheap look before the fence.
        if (size() == 0) {
            return StealResult::empty;
        }
        i64 top = top_.load(std::memory_order_acquire);
        WIMBLE_RACE_POINT();
        std::atomic_thread_fence(std::memory_order_seq_cst);
        // Acquire pairs with the release fence in push.
        const i64 bottom = bottom_.load(std::memory_order_acquire);
        if (top >= bottom) {
            return StealResult::empty;
        }
        // If the slot wraps around and is rewritten meanwhile, the copy can be mixed. To rewrite it the owner has seen
        // top move forward, so the CAS fails and the copy is thrown away.
        read_slot(top, job);
        WIMBLE_RACE_POINT();
        if (!top_.compare_exchange_strong(top, top + 1, std::memory_order_seq_cst, std::memory_order_relaxed)) {
            return StealResult::lost;
        }
        return StealResult::taken;
    }

    // Any thread. Only a guess at that moment.
    [[nodiscard]] i64 size() const {
        const i64 top = top_.load(std::memory_order_relaxed);
        const i64 bottom = bottom_.load(std::memory_order_relaxed);
        return bottom > top ? bottom - top : 0;
    }

private:
    [[nodiscard]] u64* slot_words(i64 index) const { return slots_[index & (capacity_ - 1)].words; }

    void write_slot(i64 index, const Job& job) {
        u64 words[words_per_slot];
        std::memcpy(words, &job, sizeof(Job));
        u64* const target = slot_words(index);
        for (usize i = 0; i < words_per_slot; ++i) {
            store_relaxed(target[i], words[i]);
        }
    }

    void read_slot(i64 index, Job& job) const {
        u64 words[words_per_slot];
        u64* const source = slot_words(index);
        for (usize i = 0; i < words_per_slot; ++i) {
            words[i] = load_relaxed(source[i]);
        }
        std::memcpy(&job, words, sizeof(Job));
    }

    static_assert(std::atomic<i64>::is_always_lock_free);
    static_assert(std::atomic<u64>::is_always_lock_free);

    // The fields written by thieves, written by the owner and never written are on separate lines.
    alignas(64) std::atomic<i64> top_{0};
    alignas(64) std::atomic<i64> bottom_{0};
    alignas(64) Slot* slots_ = nullptr;
    i64 capacity_ = 0;
};

} // namespace wimble
