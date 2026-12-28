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

    // Arka arkaya alınan numaralar: i. öğe, i. take'in vereceğidir. Sonraki give_back'e kadar her thread okuyabilir.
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

// Worker'ların birlikte işaretlediği bitler. Küme yazılma sırasından bağımsızdır, okuyan numara sırasıyla gezer.
// Worker başına ayrı küme yok: işaret seyrek, birleştirme ise worker sayısıyla uzardı.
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
    // Aynı biti birçok yerden işaretleyenler için: işaretli bite yeniden yazılmaz.
    void set_once(u32 index) {
        if (!test(index)) {
            set(index);
        }
    }
    void reset(u32 index) { words_[index / 64].fetch_and(~(u64{1} << (index % 64)), std::memory_order_relaxed); }
    [[nodiscard]] bool test(u32 index) const {
        return ((words_[index / 64].load(std::memory_order_relaxed) >> (index % 64)) & 1) != 0;
    }
    // i. kelime 64 i ile 64 i + 63 arasıdır.
    [[nodiscard]] u64 word(u32 i) const { return words_[i].load(std::memory_order_relaxed); }
    // Kelimeyi okuyup boşaltır. O sırada aynı kelimeye başkası yazmamalı.
    [[nodiscard]] u64 take_word(u32 i) {
        const u64 taken = word(i);
        words_[i].store(0, std::memory_order_relaxed);
        return taken;
    }
    // [0, end) içindekileri siler.
    void clear(u32 end) {
        for (u32 i = 0; i < words_for(end); ++i) {
            words_[i].store(0, std::memory_order_relaxed);
        }
    }
    // [0, end) içindekileri target'a taşır, target'ın eskileri silinir. Yalnızca tek thread'den.
    void move_to(AtomicBits& target, u32 end) {
        for (u32 i = 0; i < words_for(end); ++i) {
            target.words_[i].store(take_word(i), std::memory_order_relaxed);
        }
    }
    // visit içinde gezilenden başka bir bit değişirse, aynı kelimedekiler yine eski halleriyle gezilir.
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
