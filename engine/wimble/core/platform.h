#pragma once

#include "wimble/core/config.h"
#include "wimble/core/types.h"

#include <atomic>

namespace wimble::platform {

// --- Virtual memory ---

inline constexpr usize page_size = 4096;
inline constexpr usize reserve_granularity = 64 * kib;

// The returned address is aligned to reserve_granularity.
[[nodiscard]] void* vm_reserve(usize bytes);
// Newly committed pages are zero.
[[nodiscard]] bool vm_commit(void* address, usize bytes);
void vm_decommit(void* address, usize bytes);
// reserved_bytes is the size given to vm_reserve.
void vm_release(void* base, usize reserved_bytes);
// vm_commit calls since the process started, failed ones included.
[[nodiscard]] u64 vm_commit_call_count();

// --- Thread ---

using ThreadFunction = void (*)(void* argument);

// Its address must not change between thread_create and thread_join: the new thread reads from here.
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
// Pins the calling thread and returns the previous mask. Bits of processors the machine does not have are silently
// dropped. If no bit remains, or an existing processor outside the process mask is requested, returns 0 and the mask
// does not change.
[[nodiscard]] u64 set_current_thread_affinity(u64 logical_mask);
// The priority the calling thread has now. The number only has a meaning for set_current_thread_priority.
[[nodiscard]] i32 current_thread_priority();
void set_current_thread_priority(i32 priority);
// Above everything a program normally runs: while it lasts the other programs get no time on that core. Only for work
// that is over in a few milliseconds.
[[nodiscard]] i32 urgent_thread_priority();

// --- Waiting and waking ---

// Sleeps while the value is expected. It can also return for no reason, the caller checks the condition in a loop.
void wait_on_address(std::atomic<u32>& address, u32 expected);
// False if the time ran out. The time is rounded up to milliseconds.
[[nodiscard]] bool wait_on_address_for(std::atomic<u32>& address, u32 expected, u64 timeout_ns);
void wake_one(std::atomic<u32>& address);
void wake_all(std::atomic<u32>& address);
// A thread that waits by spinning gives its core to another thread that is waiting for it, if there is one.
void yield_thread();

// --- Clock ---

[[nodiscard]] u64 now_ns();

// --- Processor topology ---

inline constexpr u32 max_logical_cores = 64;

struct CacheGroup {
    u64 logical_mask;
    u64 l3_bytes; // 0 if there is no L3 information
    u32 first_core; // in CpuTopology::core_masks
    u32 core_count;
};

// Everything is intersected with the process mask. Cores are laid out in group order.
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
    bool ymm_enabled; // the operating system saves the YMM registers on a thread switch
};

[[nodiscard]] CpuFeatures query_cpu_features();

#endif

// --- Process ---

[[nodiscard]] u64 process_private_bytes();
[[nodiscard]] u64 process_cycles();
// Does not run exit handlers and does not flush buffers.
[[noreturn]] void terminate_process(u32 exit_code);

} // namespace wimble::platform
