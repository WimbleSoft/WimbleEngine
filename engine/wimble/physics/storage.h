#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"
#include "wimble/memory/budget.h"

#include <atomic>
#include <bit>
#include <new>

namespace wimble::physics {

// WIMBLE_CHECK if there is no space. The memory does not come zeroed.
template <class T>
[[nodiscard]] T* require_array(Arena& arena, usize count) {
    T* const result = arena.alloc_array<T>(count);
    check_memory(result != nullptr, MemoryTag::physics, count * sizeof(T));
    return result;
}

// A fixed number of numbers. The order they are given in depends only on the order of the calls.
class IndexPool {
public:
    void init(Arena& arena, u32 capacity) {
        free_ = require_array<u32>(arena, capacity);
        free_count_ = 0;
        end_ = 0;
        capacity_ = capacity;
    }
    [[nodiscard]] u32 available() const { return free_count_ + (capacity_ - end_); }
    // All numbers given out are smaller than this.
    [[nodiscard]] u32 end() const { return end_; }
    [[nodiscard]] u32 used() const { return end_ - free_count_; }
    [[nodiscard]] u32 take() {
        WIMBLE_ASSERT(available() != 0);
        return free_count_ != 0 ? free_[--free_count_] : end_++;
    }
    void give_back(u32 index) {
        WIMBLE_ASSERT(index < end_ && free_count_ < capacity_);
        free_[free_count_++] = index;
    }

    // Numbers taken one after another: item i is what take number i will give. Any thread can read until the next
    // give_back.
    struct Batch {
        const u32* free;
        u32 free_count;
        u32 first_new;

        [[nodiscard]] u32 operator[](u32 i) const {
            return i < free_count ? free[free_count - 1 - i] : first_new + (i - free_count);
        }
    };
    [[nodiscard]] Batch take_batch(u32 count) {
        WIMBLE_ASSERT(count <= available());
        const Batch batch{free_, free_count_, end_};
        const u32 reused = count < free_count_ ? count : free_count_;
        free_count_ -= reused;
        end_ += count - reused;
        return batch;
    }

private:
    u32* free_ = nullptr;
    u32 free_count_ = 0;
    u32 end_ = 0;
    u32 capacity_ = 0;
};

// Bits that the workers mark together. The set does not depend on the order of writing, the reader walks it in number
// order. There is no separate set per worker: marks are rare, while merging would take longer with more workers.
class AtomicBits {
public:
    [[nodiscard]] static u32 words_for(u32 count) { return count / 64 + (count % 64 != 0 ? 1u : 0u); }

    void init(Arena& arena, u32 capacity) {
        const u32 words = words_for(capacity);
        words_ = require_array<std::atomic<u64>>(arena, words);
        for (u32 i = 0; i < words; ++i) {
            new (&words_[i]) std::atomic<u64>(0);
        }
    }
    void set(u32 index) { words_[index / 64].fetch_or(u64{1} << (index % 64), std::memory_order_relaxed); }
    // For those who mark the same bit from many places: a bit already set is not written again.
    void set_once(u32 index) {
        if (!test(index)) {
            set(index);
        }
    }
    void reset(u32 index) { words_[index / 64].fetch_and(~(u64{1} << (index % 64)), std::memory_order_relaxed); }
    [[nodiscard]] bool test(u32 index) const {
        return ((words_[index / 64].load(std::memory_order_relaxed) >> (index % 64)) & 1) != 0;
    }
    // Word i covers 64 i to 64 i + 63.
    [[nodiscard]] u64 word(u32 i) const { return words_[i].load(std::memory_order_relaxed); }
    // Reads and clears the word. Nobody else may write to the same word at that time.
    [[nodiscard]] u64 take_word(u32 i) {
        const u64 taken = word(i);
        words_[i].store(0, std::memory_order_relaxed);
        return taken;
    }
    // Clears those in [0, end).
    void clear(u32 end) {
        for (u32 i = 0; i < words_for(end); ++i) {
            words_[i].store(0, std::memory_order_relaxed);
        }
    }
    // Moves those in [0, end) to target, target's old ones are cleared. Only from one thread.
    void move_to(AtomicBits& target, u32 end) {
        for (u32 i = 0; i < words_for(end); ++i) {
            target.words_[i].store(take_word(i), std::memory_order_relaxed);
        }
    }
    // If a bit other than the one visited changes inside visit, those in the same word are still visited in their old
    // state.
    template <class F>
    void for_each(u32 end, const F& visit) const {
        for (u32 i = 0; i < words_for(end); ++i) {
            for (u64 left = word(i); left != 0; left &= left - 1) {
                visit(i * 64 + static_cast<u32>(std::countr_zero(left)));
            }
        }
    }

private:
    static_assert(std::atomic<u64>::is_always_lock_free);

    std::atomic<u64>* words_ = nullptr;
};

} // namespace wimble::physics
