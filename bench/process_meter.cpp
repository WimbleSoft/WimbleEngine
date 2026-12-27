#include "process_meter.h"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
// windows.h'den sonra gelmeli.
#include <psapi.h>

namespace process_meter {

namespace {

std::uint64_t thread_cycles() {
    ULONG64 cycles = 0;
    return QueryThreadCycleTime(GetCurrentThread(), &cycles) != 0 ? cycles : 0;
}

} // namespace

std::uint64_t now_ns() {
    static const std::uint64_t frequency = [] {
        LARGE_INTEGER value;
        QueryPerformanceFrequency(&value);
        return static_cast<std::uint64_t>(value.QuadPart);
    }();
    LARGE_INTEGER counter;
    QueryPerformanceCounter(&counter);
    const std::uint64_t ticks = static_cast<std::uint64_t>(counter.QuadPart);
    // Tek çarpım uzun açık kalmış makinede taşar, saniye ve kalan ayrı çevrilir.
    constexpr std::uint64_t ns_per_second = 1'000'000'000;
    return ticks / frequency * ns_per_second + ticks % frequency * ns_per_second / frequency;
}

std::uint64_t process_cycles() {
    ULONG64 cycles = 0;
    return QueryProcessCycleTime(GetCurrentProcess(), &cycles) != 0 ? cycles : 0;
}

std::uint64_t private_bytes() {
    PROCESS_MEMORY_COUNTERS_EX counters{};
    counters.cb = sizeof(counters);
    const BOOL ok = GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&counters),
                                         sizeof(counters));
    return ok != 0 ? counters.PrivateUsage : 0;
}

std::uint64_t measure_cycles_per_second() {
    // Kısa pencereler: yüklü makinede uzun pencerelerin hepsi kesiliyor ve hız düşük çıkıyor.
    constexpr int window_count = 200;
    constexpr std::uint64_t window_ns = 1'000'000;
    double best = 0;
    for (int window = 0; window < window_count; ++window) {
        // Çevrim okumaları zaman okumalarının içinde kalır: hız olduğundan yüksek çıkamaz, en yükseği almak güvenlidir.
        const std::uint64_t start = now_ns();
        const std::uint64_t start_cycles = thread_cycles();
        while (now_ns() - start < window_ns) {
        }
        const std::uint64_t cycles = thread_cycles() - start_cycles;
        const std::uint64_t elapsed = now_ns() - start;
        // Thread'in kesildiği pencere düşük çıkar.
        const double rate = static_cast<double>(cycles) * 1e9 / static_cast<double>(elapsed);
        best = rate > best ? rate : best;
    }
    return static_cast<std::uint64_t>(best);
}

} // namespace process_meter
