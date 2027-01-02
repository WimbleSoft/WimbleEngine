#include "wimble/core/platform.h"

#include "wimble/core/assert.h"

#include <bit>

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
// Must come after windows.h.
#include <psapi.h>

#include <intrin.h>

#pragma comment(lib, "Synchronization.lib")

namespace wimble::platform {

namespace {

std::atomic<u64> g_commit_calls{0};

static_assert(std::atomic<u32>::is_always_lock_free);
static_assert(sizeof(std::atomic<u32>) == sizeof(u32));
static_assert(sizeof(void*) == 8);

DWORD WINAPI thread_entry(LPVOID parameter) {
    const Thread* const thread = static_cast<const Thread*>(parameter);
    thread->function(thread->argument);
    return 0;
}

template <class Visit>
void for_each_relation(LOGICAL_PROCESSOR_RELATIONSHIP relation, const Visit& visit) {
    DWORD bytes = 0;
    GetLogicalProcessorInformationEx(relation, nullptr, &bytes);
    WIMBLE_CHECK(bytes != 0, "GetLogicalProcessorInformationEx error %lu", GetLastError());

    // The second call can change bytes.
    const usize reserved_bytes = bytes;
    void* const memory = vm_reserve(reserved_bytes);
    WIMBLE_CHECK(memory != nullptr && vm_commit(memory, reserved_bytes), "topology buffer, error %lu",
                 GetLastError());
    const BOOL ok = GetLogicalProcessorInformationEx(
        relation, static_cast<SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*>(memory), &bytes);
    WIMBLE_CHECK(ok != 0, "GetLogicalProcessorInformationEx error %lu", GetLastError());

    const u8* const data = static_cast<const u8*>(memory);
    for (usize offset = 0; offset < bytes;) {
        const auto* const info = reinterpret_cast<const SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*>(data + offset);
        visit(*info);
        offset += info->Size;
    }
    vm_release(memory, reserved_bytes);
}

} // namespace

void* vm_reserve(usize bytes) {
    WIMBLE_ASSERT(bytes != 0);
    return VirtualAlloc(nullptr, bytes, MEM_RESERVE, PAGE_READWRITE);
}

bool vm_commit(void* address, usize bytes) {
    // With a null address MEM_COMMIT would reserve a new range and hide the error.
    WIMBLE_ASSERT(address != nullptr && bytes != 0);
    g_commit_calls.fetch_add(1, std::memory_order_relaxed);
    return VirtualAlloc(address, bytes, MEM_COMMIT, PAGE_READWRITE) != nullptr;
}

void vm_decommit(void* address, usize bytes) {
    // 0 bytes would release the whole range.
    WIMBLE_ASSERT(bytes != 0);
    const BOOL ok = VirtualFree(address, bytes, MEM_DECOMMIT);
    WIMBLE_CHECK(ok != 0, "VirtualFree(MEM_DECOMMIT) error %lu", GetLastError());
}

void vm_release(void* base, [[maybe_unused]] usize reserved_bytes) {
    // Windows knows the size of the range itself, MEM_RELEASE wants 0.
    const BOOL ok = VirtualFree(base, 0, MEM_RELEASE);
    WIMBLE_CHECK(ok != 0, "VirtualFree(MEM_RELEASE) error %lu", GetLastError());
}

u64 vm_commit_call_count() {
    return g_commit_calls.load(std::memory_order_relaxed);
}

bool thread_create(Thread& thread, const char* name, usize stack_bytes, ThreadFunction function, void* argument) {
    WIMBLE_ASSERT(thread.handle == nullptr);
    thread.function = function;
    thread.argument = argument;
    const HANDLE handle =
        CreateThread(nullptr, stack_bytes, thread_entry, &thread, STACK_SIZE_PARAM_IS_A_RESERVATION, nullptr);
    if (handle == nullptr) {
        return false;
    }
    // The name is only for the debugger, it stays unnamed if it does not fit.
    wchar_t wide_name[64];
    if (MultiByteToWideChar(CP_UTF8, 0, name, -1, wide_name, 64) != 0) {
        (void)SetThreadDescription(handle, wide_name);
    }
    thread.handle = handle;
    return true;
}

void thread_join(Thread& thread) {
    const DWORD result = WaitForSingleObject(thread.handle, INFINITE);
    WIMBLE_CHECK(result == WAIT_OBJECT_0, "WaitForSingleObject error %lu", GetLastError());
    CloseHandle(thread.handle);
    thread.handle = nullptr;
}

u64 set_current_thread_affinity(u64 logical_mask) {
    return SetThreadAffinityMask(GetCurrentThread(), logical_mask);
}

i32 current_thread_priority() {
    return GetThreadPriority(GetCurrentThread());
}

void set_current_thread_priority(i32 priority) {
    // A refusal is not an error: the work is the same, only slower on a busy computer.
    (void)SetThreadPriority(GetCurrentThread(), priority);
}

i32 urgent_thread_priority() {
    // The next one down, THREAD_PRIORITY_HIGHEST, was measured and helps less.
    return THREAD_PRIORITY_TIME_CRITICAL;
}

void wait_on_address(std::atomic<u32>& address, u32 expected) {
    WaitOnAddress(&address, &expected, sizeof(expected), INFINITE);
}

bool wait_on_address_for(std::atomic<u32>& address, u32 expected, u64 timeout_ns) {
    constexpr u64 ns_per_ms = 1'000'000;
    const u64 whole = timeout_ns / ns_per_ms + (timeout_ns % ns_per_ms != 0 ? 1 : 0);
    // INFINITE is the largest DWORD value, a timed wait must not reach it.
    const DWORD milliseconds = whole < INFINITE ? static_cast<DWORD>(whole) : INFINITE - 1;
    return WaitOnAddress(&address, &expected, sizeof(expected), milliseconds) != 0 ||
           GetLastError() != ERROR_TIMEOUT;
}

void wake_one(std::atomic<u32>& address) {
    WakeByAddressSingle(&address);
}

void wake_all(std::atomic<u32>& address) {
    WakeByAddressAll(&address);
}

void yield_thread() {
    (void)SwitchToThread();
}

u64 now_ns() {
    static const u64 frequency = [] {
        LARGE_INTEGER value;
        QueryPerformanceFrequency(&value);
        return static_cast<u64>(value.QuadPart);
    }();
    LARGE_INTEGER counter;
    QueryPerformanceCounter(&counter);
    const u64 ticks = static_cast<u64>(counter.QuadPart);
    // A single multiplication overflows on a machine that has been on for long, seconds and remainder are converted
    // separately.
    constexpr u64 ns_per_second = 1'000'000'000;
    return ticks / frequency * ns_per_second + ticks % frequency * ns_per_second / frequency;
}

CpuTopology query_cpu_topology() {
    CpuTopology topology{};

    DWORD_PTR process_mask = 0;
    DWORD_PTR system_mask = 0;
    const BOOL mask_ok = GetProcessAffinityMask(GetCurrentProcess(), &process_mask, &system_mask);
    WIMBLE_CHECK(mask_ok != 0 && process_mask != 0, "GetProcessAffinityMask gave no mask, error %lu", GetLastError());
    topology.process_mask = process_mask;
    topology.logical_count = static_cast<u32>(std::popcount(topology.process_mask));

    // The process mask belongs to a single processor group, records of other groups are skipped.
    GROUP_AFFINITY thread_affinity{};
    const BOOL group_ok = GetThreadGroupAffinity(GetCurrentThread(), &thread_affinity);
    WIMBLE_CHECK(group_ok != 0, "GetThreadGroupAffinity error %lu", GetLastError());
    const WORD processor_group = thread_affinity.Group;

    u64 cores[max_logical_cores] = {};
    u32 core_count = 0;
    for_each_relation(RelationProcessorCore, [&](const SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX& info) {
        const GROUP_AFFINITY& affinity = info.Processor.GroupMask[0];
        const u64 mask = affinity.Mask & topology.process_mask;
        if (affinity.Group == processor_group && mask != 0) {
            WIMBLE_CHECK(core_count < max_logical_cores);
            cores[core_count++] = mask;
        }
    });

    // Cores are cleared from cores as they move into their groups.
    const auto add_group = [&](u64 mask, u64 l3_bytes) {
        CacheGroup group{0, l3_bytes, topology.core_count, 0};
        for (u32 i = 0; i < core_count; ++i) {
            if ((cores[i] & mask) != 0) {
                topology.core_masks[topology.core_count++] = cores[i];
                group.logical_mask |= cores[i];
                ++group.core_count;
                cores[i] = 0;
            }
        }
        if (group.core_count != 0) {
            topology.groups[topology.group_count++] = group;
        }
    };
    for_each_relation(RelationCache, [&](const SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX& info) {
        if (info.Cache.Level == 3 && info.Cache.GroupMask.Group == processor_group) {
            add_group(info.Cache.GroupMask.Mask, info.Cache.CacheSize);
        }
    });
    // Cores without an L3 are gathered in one group.
    add_group(~u64{0}, 0);
    return topology;
}

#if defined(WIMBLE_X64)

CpuFeatures query_cpu_features() {
    CpuFeatures features{};
    int registers[4] = {}; // eax, ebx, ecx, edx
    __cpuid(registers, 0);
    if (registers[0] < 7) {
        return features;
    }
    __cpuid(registers, 1);
    const u32 leaf1_ecx = static_cast<u32>(registers[2]);
    features.fma = (leaf1_ecx & (1u << 12)) != 0;
    // Without the OSXSAVE bit _xgetbv is an invalid instruction. In XCR0 bit 1 is XMM, bit 2 is YMM.
    const bool osxsave = (leaf1_ecx & (1u << 27)) != 0;
    features.ymm_enabled = osxsave && (_xgetbv(0) & 6) == 6;
    __cpuidex(registers, 7, 0);
    features.avx2 = (static_cast<u32>(registers[1]) & (1u << 5)) != 0;
    return features;
}

#endif

u64 process_private_bytes() {
    PROCESS_MEMORY_COUNTERS_EX counters{};
    counters.cb = sizeof(counters);
    const BOOL ok = GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&counters),
                                         sizeof(counters));
    WIMBLE_CHECK(ok != 0, "GetProcessMemoryInfo error %lu", GetLastError());
    return counters.PrivateUsage;
}

u64 process_cycles() {
    ULONG64 cycles = 0;
    const BOOL ok = QueryProcessCycleTime(GetCurrentProcess(), &cycles);
    WIMBLE_CHECK(ok != 0, "QueryProcessCycleTime error %lu", GetLastError());
    return cycles;
}

void terminate_process(u32 exit_code) {
    TerminateProcess(GetCurrentProcess(), exit_code);
    for (;;) {
        Sleep(INFINITE);
    }
}

} // namespace wimble::platform
