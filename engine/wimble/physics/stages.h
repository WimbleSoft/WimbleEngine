#pragma once

#include "wimble/core/types.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"

#include <atomic>

namespace wimble::physics {

// [begin, end), aşamanın bir parçası. İçinden submit, wait ya da parallel_for çağrılmaz: diğer worker'lar bu parçayı
// beklerken iş çalıştırmaz.
using StageFunction = void (*)(void* context, u32 begin, u32 end, u32 worker);

// Bir adımın paralel döngüleri. Her worker adım boyunca tek bir işin içinde kalır ve aşamaları sırayla birlikte
// bitirir; bir aşama, öncekinin bütün parçaları bitmeden başlamaz.
//
// Aşamayı bitiren son worker sıradakini açar, sabit bir yönetici yoktur. Hiç gelmeyen worker'ın parçalarını diğerleri
// alır. Tek parçalı aşama açılmaz, öncekini bitiren worker onu hemen kendisi çalıştırır.
class StageRunner {
public:
    static constexpr u32 max_phases = 16;

    // Yer yoksa WIMBLE_CHECK.
    void init(Arena& arena, u32 max_stages);

    // Listeyi boşaltır. worker_count kadar iş gönderilir, parçalar da bu sayıya bölünür.
    void begin(u32 worker_count);
    // Sonra eklenen aşamaların süresi phase_ns(phase) içinde toplanır.
    void set_phase(u32 phase);
    // Dönen: aşamanın sırası. Parçalar items_per_part'ın katlarında başlar. run sürerken yalnızca tek parçalı bir
    // aşamanın içinden çağrılabilir, eklenen aşama listenin sonuna girer.
    u32 add(StageFunction function, void* context, u32 item_count, u32 items_per_part);
    // Bütün aşamalar bitince ve hiçbir worker bu nesneye dokunmaz olunca döner.
    void run(JobSystem& jobs);

    // Son run'ın ölçümü. Saat yalnızca evre değişirken okunur.
    [[nodiscard]] u64 phase_ns(u32 phase) const { return phase_ns_[phase]; }
    // Uzun bekleyen worker'ların işletim sistemine yol verme sayısı.
    [[nodiscard]] u64 yields() const { return yields_.load(std::memory_order_relaxed); }

private:
    friend struct StageTesting;

    static constexpr u32 part_bits = 24;
    static constexpr u64 ticket_limit = u64{1} << (64 - part_bits); // biletler bundan küçüktür
    static constexpr u32 no_phase = max_phases;
    static constexpr u64 not_open = 0;
    static constexpr u64 closed = ~u64{0};

    struct Stage {
        StageFunction function;
        void* context;
        u32 item_count;
        u32 items_per_part;
        u32 part_count;
        u32 phase;
    };

    // Bir worker'a ayrılan parçalardan sıradaki: üstte biletin numarası, altta parça. Bilet run sürerken hiç küçülmez.
    // Yeni aşamanın ilk alıcısı eski değeri değiştirir, geç kalmış worker ise güncel değerde kendi biletini bulamaz.
    struct alignas(64) Cursor {
        std::atomic<u64> next;
    };

    static_assert(std::atomic<u64>::is_always_lock_free);

    void work(u32 worker);
    [[nodiscard]] u64 wait_for_change(u64 ticket, u64& yields) const;
    [[nodiscard]] u32 run_parts(const Stage& stage, u64 ticket, u32 owner, u32 worker);
    void finish_parts(u64 ticket, u32 done, u32 worker);
    void open_from(u32 index, u32 worker);
    void enter_phase(u32 phase);

    // run sürerken yalnızca okunur.
    Stage* stages_ = nullptr;
    u32 capacity_ = 0;
    u32 worker_count_ = 0;
    u64 first_ticket_ = 1; // 0. aşamanın bileti

    // Yalnızca sıradaki aşamayı açan worker'ın.
    alignas(64) u32 stage_count_ = 0;
    u32 added_phase_ = 0;
    u32 phase_ = no_phase;
    u64 phase_start_ = 0;
    u64 phase_ns_[max_phases] = {};

    alignas(64) std::atomic<u64> open_{not_open}; // açık aşamanın bileti
    alignas(64) std::atomic<u32> remaining_{0}; // açık aşamanın bitmemiş parçaları
    alignas(64) std::atomic<u64> yields_{0};
    std::atomic<u32> started_{0}; // bu run'a giren oldu mu
    Cursor cursors_[JobSystem::max_workers] = {};
};

} // namespace wimble::physics
