#pragma once

#include "wimble/core/assert.h"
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
    lost, // öğe vardı, başkası aldı; yeniden denenebilir
};

// Sabit kapasiteli Chase-Lev kuyruğu. Sahibi alttan ekler ve alır, diğer thread'ler üstten çalar.
// Bellek sıraları: Lê ve diğerleri, 2013. İndeksler hiç azalmayan sayılardır, yuva indeksi maskeyle bulunur.
class JobDeque {
public:
    static constexpr usize words_per_slot = sizeof(Job) / sizeof(u64);

    // Kelimelere yalnızca atomic_ref ile erişilir: sarılan yuva, geride kalmış bir hırsız okurken yazılabilir.
    // Düz u64 olduğu için kurulumda dokunulması gerekmez, kullanılmayan sayfalar boş kalır.
    struct alignas(64) Slot {
        u64 words[words_per_slot];
    };

    // Diğer thread'ler kuyruğu görmeden önce çağrılır.
    void init(Slot* slots, u32 capacity) {
        WIMBLE_ASSERT(std::has_single_bit(capacity));
        slots_ = slots;
        capacity_ = capacity;
    }

    // Yalnızca sahibi. Hırsızlar yer açabilir ama dolduramaz, bu yüzden true sonraki push'a kadar geçerlidir.
    [[nodiscard]] bool has_room() const {
        // Acquire, çalanın CAS'iyle eşleşir: onun yuvayı okuması, bizim yuvayı yeniden yazmamızdan önce biter.
        return bottom_.load(std::memory_order_relaxed) - top_.load(std::memory_order_acquire) < capacity_;
    }

    // Yalnızca sahibi, has_room() true iken.
    void push(const Job& job) {
        WIMBLE_ASSERT(has_room());
        const i64 bottom = bottom_.load(std::memory_order_relaxed);
        write_slot(bottom, job);
        WIMBLE_RACE_POINT();
        // Çit, release store ile değiştirilemez: pop da bottom'a relaxed yazar ve hırsız o değeri
        // okuduğunda da yuvaları görmelidir. Çit, kendisinden sonraki bütün yazmaları kapsar.
        std::atomic_thread_fence(std::memory_order_release);
        bottom_.store(bottom + 1, std::memory_order_relaxed);
    }

    // Yalnızca sahibi. En son ekleneni alır.
    [[nodiscard]] bool pop(Job& job) {
        const i64 old_bottom = bottom_.load(std::memory_order_relaxed);
        // top geri gitmez: burada boş görünen kuyruk gerçekten boştur, çite gerek kalmaz.
        if (top_.load(std::memory_order_relaxed) >= old_bottom) {
            return false;
        }
        const i64 index = old_bottom - 1;
        bottom_.store(index, std::memory_order_relaxed);
        WIMBLE_RACE_POINT();
        // steal'deki çitle eşleşir: ya hırsız azalan bottom'ı görür ya da biz onun gördüğü top'ı.
        std::atomic_thread_fence(std::memory_order_seq_cst);
        i64 top = top_.load(std::memory_order_relaxed);
        if (top < index) {
            read_slot(index, job);
            return true;
        }
        bool taken = false;
        if (top == index) {
            // Son öğe: hırsızlarla aynı CAS'te yarışılır.
            read_slot(index, job);
            WIMBLE_RACE_POINT();
            taken = top_.compare_exchange_strong(top, top + 1, std::memory_order_seq_cst, std::memory_order_relaxed);
        }
        WIMBLE_RACE_POINT();
        bottom_.store(old_bottom, std::memory_order_relaxed);
        return taken;
    }

    // Her thread. En eski öğeyi alır. job yalnızca taken ise anlamlıdır.
    [[nodiscard]] StealResult steal(Job& job) {
        // Boş kuyruklar çoğunlukta, çitten önce ucuz bir bakış.
        if (size() == 0) {
            return StealResult::empty;
        }
        i64 top = top_.load(std::memory_order_acquire);
        WIMBLE_RACE_POINT();
        std::atomic_thread_fence(std::memory_order_seq_cst);
        // Acquire, push'taki release çitiyle eşleşir.
        const i64 bottom = bottom_.load(std::memory_order_acquire);
        if (top >= bottom) {
            return StealResult::empty;
        }
        // Yuva bu sırada sarılıp yeniden yazılıyorsa kopya karışık olabilir. Sahibi yeniden yazmak için
        // top'ın ilerlediğini görmüştür, o zaman CAS düşer ve kopya atılır.
        read_slot(top, job);
        WIMBLE_RACE_POINT();
        if (!top_.compare_exchange_strong(top, top + 1, std::memory_order_seq_cst, std::memory_order_relaxed)) {
            return StealResult::lost;
        }
        return StealResult::taken;
    }

    // Her thread. Yalnızca o anki tahmin.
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
            std::atomic_ref<u64>(target[i]).store(words[i], std::memory_order_relaxed);
        }
    }

    void read_slot(i64 index, Job& job) const {
        u64 words[words_per_slot];
        u64* const source = slot_words(index);
        for (usize i = 0; i < words_per_slot; ++i) {
            words[i] = std::atomic_ref<u64>(source[i]).load(std::memory_order_relaxed);
        }
        std::memcpy(&job, words, sizeof(Job));
    }

    static_assert(std::atomic<i64>::is_always_lock_free);
    static_assert(std::atomic_ref<u64>::is_always_lock_free);

    // Hırsızların yazdığı, sahibinin yazdığı ve hiç yazılmayan alanlar ayrı satırlarda.
    alignas(64) std::atomic<i64> top_{0};
    alignas(64) std::atomic<i64> bottom_{0};
    alignas(64) Slot* slots_ = nullptr;
    i64 capacity_ = 0;
};

} // namespace wimble
