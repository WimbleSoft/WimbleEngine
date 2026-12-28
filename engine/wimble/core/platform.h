#pragma once

#include "wimble/core/config.h"
#include "wimble/core/types.h"

#include <atomic>

namespace wimble::platform {

// --- Sanal bellek ---

inline constexpr usize page_size = 4096;
inline constexpr usize reserve_granularity = 64 * kib;

// Dönen adres reserve_granularity'ye hizalıdır.
[[nodiscard]] void* vm_reserve(usize bytes);
// Yeni commit edilen sayfalar sıfırdır.
[[nodiscard]] bool vm_commit(void* address, usize bytes);
void vm_decommit(void* address, usize bytes);
// reserved_bytes, vm_reserve'e verilen boyuttur.
void vm_release(void* base, usize reserved_bytes);
// Süreç başından beri yapılan vm_commit çağrıları, başarısızlar dahil.
[[nodiscard]] u64 vm_commit_call_count();

// --- Thread ---

using ThreadFunction = void (*)(void* argument);

// thread_create ile thread_join arasında adresi değişmemeli: yeni thread buradan okur.
struct Thread {
    Thread() = default;
    Thread(const Thread&) = delete;
    Thread& operator=(const Thread&) = delete;

    void* handle = nullptr;
    ThreadFunction function = nullptr;
    void* argument = nullptr;
};

[[nodiscard]] bool thread_create(Thread& thread, const char* name, usize stack_bytes, ThreadFunction function,
                                 void* argument);
void thread_join(Thread& thread);
// Çağıran thread'i bağlar, önceki maskeyi döndürür. Makinede olmayan işlemcilerin bitleri sessizce atılır.
// Geriye bit kalmazsa ya da süreç maskesinin dışında var olan bir işlemci istenirse 0 döner, maske değişmez.
[[nodiscard]] u64 set_current_thread_affinity(u64 logical_mask);

// --- Bekletme ve uyandırma ---

// Değer expected iken uyur. Sebepsiz de dönebilir, çağıran koşulu döngüde denetler.
void wait_on_address(std::atomic<u32>& address, u32 expected);
// Süre dolduysa false. Süre milisaniyeye yukarı yuvarlanır.
[[nodiscard]] bool wait_on_address_for(std::atomic<u32>& address, u32 expected, u64 timeout_ns);
void wake_one(std::atomic<u32>& address);
void wake_all(std::atomic<u32>& address);
// Uyumadan dönerek bekleyen thread, çekirdeğini bekleyen başka bir thread varsa ona bırakır.
void yield_thread();

// --- Saat ---

[[nodiscard]] u64 now_ns();

// --- İşlemci topolojisi ---

inline constexpr u32 max_logical_cores = 64;

struct CacheGroup {
    u64 logical_mask;
    u64 l3_bytes; // L3 bilgisi yoksa 0
    u32 first_core; // CpuTopology::core_masks içinde
    u32 core_count;
};

// Her şey süreç maskesiyle kesiştirilmiştir. Çekirdekler grup sırasıyla dizilir.
struct CpuTopology {
    u64 process_mask;
    u32 logical_count;
    u32 core_count;
    u32 group_count;
    u64 core_masks[max_logical_cores];
    CacheGroup groups[max_logical_cores];
};

[[nodiscard]] CpuTopology query_cpu_topology();

#if defined(WIMBLE_X64)

struct CpuFeatures {
    bool avx2;
    bool fma;
    bool ymm_enabled; // işletim sistemi YMM yazmaçlarını thread değişiminde saklıyor
};

[[nodiscard]] CpuFeatures query_cpu_features();

#endif

// --- Süreç ---

[[nodiscard]] u64 process_private_bytes();
[[nodiscard]] u64 process_cycles();
// Çıkış işleyicilerini çalıştırmaz, tamponları boşaltmaz.
[[noreturn]] void terminate_process(u32 exit_code);

} // namespace wimble::platform
