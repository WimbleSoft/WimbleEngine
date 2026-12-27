#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/race_point.h"
#include "wimble/core/types.h"

#include <atomic>

namespace wimble {

// Bitmemiş işleri sayar. Genellikle bekleyenin yığınında durur, wait döndükten sonra yeniden kullanılabilir.
// Aynı anda tek worker bekleyebilir. Sayaç sıfırken yalnızca sahibi iş ekler, sayacın bir işi çalışırken
// o iş de aynı sayaca ekleyebilir.
//
// Bir iş yalnızca kendi gönderdiği işlerin ve onların gönderdiklerinin sayacını bekler, nedeni JobSystem'de.
//
// Kendi önbellek satırında durur: her biten iş onu yazar, yanındaki alanları okuyan worker'lar beklerdi.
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

    // Relaxed yeter: iş kuyruktan release ile yayınlanır, ekleyen ya sahibidir ya da sayacı sıfırdan yukarıda tutar.
    void add(u32 count = 1) { value_.fetch_add(count, std::memory_order_relaxed); }

    // Uyandırılacak worker'ın numarası + 1, yoksa 0. Azaltmadan sonra sayacın belleği yok olmuş olabilir,
    // bilgi yalnızca dönen değerden okunur.
    [[nodiscard]] u32 complete() {
        const u64 before = value_.fetch_sub(1, std::memory_order_acq_rel);
        WIMBLE_ASSERT(remaining(before) != 0);
        return remaining(before) == 1 ? waiter(before) : 0;
    }

    // Acquire, bütün işlerin complete'iyle eşleşir: aradaki her değişiklik RMW olduğundan zincir kopmaz.
    [[nodiscard]] bool done() const { return remaining(value_.load(std::memory_order_acquire)) == 0; }

    // Sayaç zaten sıfırsa false. Kayıt ve azaltma aynı atomikte: ya burada sıfır görülür ya da azaltan kaydı görür.
    // Kayıt wait bitene kadar kalır.
    [[nodiscard]] bool add_waiter(u32 worker) {
        const u64 current = value_.load(std::memory_order_acquire);
        if (waiter(current) == worker + 1) {
            return remaining(current) != 0;
        }
        WIMBLE_RACE_POINT();
        // Release: bekleyenin uyandırma değerini okuması, azaltanın onu artırmasından önce gelir.
        const u64 before = value_.fetch_add(u64{worker + 1} << waiter_shift, std::memory_order_acq_rel);
        WIMBLE_CHECK(waiter(before) == 0, "workers %u and %u wait on the same counter", waiter(before) - 1, worker);
        return remaining(before) != 0;
    }

    // Bekleyen, done() gördükten sonra. O anda sayaca başka dokunan yoktur.
    void clear_waiter() {
        if (value_.load(std::memory_order_relaxed) != 0) {
            value_.store(0, std::memory_order_relaxed);
        }
    }

    static_assert(std::atomic<u64>::is_always_lock_free);

    // Alt 32 bit kalan iş, üst 32 bit bekleyen worker'ın numarası + 1.
    std::atomic<u64> value_{0};
};

} // namespace wimble
