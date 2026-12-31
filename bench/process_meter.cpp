#include "process_meter.h"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
// Must come after windows.h.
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
    // A single multiplication overflows on a machine that has been on for long, seconds and remainder are converted
    // separately.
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
    // Short windows: on a loaded machine all the long windows get interrupted and the rate comes out low.
    constexpr int window_count = 200;
    constexpr std::uint64_t window_ns = 1'000'000;
    double best = 0;
    for (int window = 0; window < window_count; ++window) {
        // The cycle reads stay inside the time reads: the rate cannot come out higher than it is, so taking the highest
        // is safe.
        const std::uint64_t start = now_ns();
        const std::uint64_t start_cycles = thread_cycles();
        while (now_ns() - start < window_ns) {
        }
        const std::uint64_t cycles = thread_cycles() - start_cycles;
        const std::uint64_t elapsed = now_ns() - start;
        // A window in which the thread was interrupted comes out low.
        const double rate = static_cast<double>(cycles) * 1e9 / static_cast<double>(elapsed);
        best = rate > best ? rate : best;
    }
    return static_cast<std::uint64_t>(best);
}

} // namespace process_meter
