#include "process_mask.h"

// Ayrı dosyada, çünkü windows.h makroları godot-cpp başlıklarıyla çakışıyor.
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

namespace crowd_bench {

std::uint64_t process_mask() {
    DWORD_PTR process_bits = 0;
    DWORD_PTR system_bits = 0;
    return GetProcessAffinityMask(GetCurrentProcess(), &process_bits, &system_bits) != 0 ? process_bits : 0;
}

} // namespace crowd_bench
