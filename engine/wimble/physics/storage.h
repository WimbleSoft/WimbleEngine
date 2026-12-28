#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"
#include "wimble/memory/budget.h"

#include <atomic>
#include <bit>
#include <new>

namespace wimble::physics {

// Yer yoksa WIMBLE_CHECK. Bellek sıfırlanmış gelmez.
template <class T>
[[nodiscard]] T* require_array(Arena& arena, usize count) {
    T* const result = arena.alloc_array<T>(count);
    check_memory(result != nullptr, MemoryTag::physics, count * sizeof(T));
    return result;
}

// Sabit sayıda numara. Verilen sıra yalnızca çağrı sırasına bağlıdır.
class IndexPool {
public:
    void init(Arena& arena, u32 capacity) {
        free_ = require_array<u32>(arena, capacity);
        free_count_ = 0;
        end_ = 0;
        capacity_ = capacity;
    }
    [[nodiscard]] u32 available() const { return free_count_ + (capacity_ - end_); }
    // Verilmiş bütün numaralar bundan küçüktür.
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

private:
    u32* free_ = nullptr;
    u32 free_count_ = 0;
    u32 end_ = 0;
    u32 capacity_ = 0;
};

// Worker'ların birlikte işaretlediği bitler. Küme yazılma sırasından bağımsızdır, okuyan numara sırasıyla gezer.
// Worker başına ayrı küme yok: işaret seyrek, birleştirme ise worker sayısıyla uzardı.
class AtomicBits {
public:
    void init(Arena& arena, u32 capacity) {
        const usize words = words_for(capacity);
        words_ = require_array<std::atomic<u64>>(arena, words);
        for (usize i = 0; i < words; ++i) {
            new (&words_[i]) std::atomic<u64>(0);
        }
    }
    void set(u32 index) { words_[index / 64].fetch_or(u64{1} << (index % 64), std::memory_order_relaxed); }
    void reset(u32 index) { words_[index / 64].fetch_and(~(u64{1} << (index % 64)), std::memory_order_relaxed); }
    [[nodiscard]] bool test(u32 index) const {
        return ((words_[index / 64].load(std::memory_order_relaxed) >> (index % 64)) & 1) != 0;
    }
    // [0, end) içindekileri siler.
    void clear(u32 end) {
        for (usize i = 0; i < words_for(end); ++i) {
            words_[i].store(0, std::memory_order_relaxed);
        }
    }
    // [0, end) içindekileri target'a taşır, target'ın eskileri silinir. Yalnızca tek thread'den.
    void move_to(AtomicBits& target, u32 end) {
        for (usize i = 0; i < words_for(end); ++i) {
            target.words_[i].store(words_[i].load(std::memory_order_relaxed), std::memory_order_relaxed);
            words_[i].store(0, std::memory_order_relaxed);
        }
    }
    // visit içinde yalnızca gezilen bit değiştirilebilir.
    template <class F>
    void for_each(u32 end, const F& visit) const {
        for (usize i = 0; i < words_for(end); ++i) {
            u64 word = words_[i].load(std::memory_order_relaxed);
            while (word != 0) {
                visit(static_cast<u32>(i * 64) + static_cast<u32>(std::countr_zero(word)));
                word &= word - 1;
            }
        }
    }

private:
    [[nodiscard]] static usize words_for(u32 count) { return (static_cast<usize>(count) + 63) / 64; }

    static_assert(std::atomic<u64>::is_always_lock_free);

    std::atomic<u64>* words_ = nullptr;
};

} // namespace wimble::physics
