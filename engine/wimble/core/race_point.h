#pragma once

// Atomik adımların arasına konur. Yalnızca stress'te, dar yarış pencerelerini rastgele genişletir.
#if defined(WIMBLE_STRESS)

#include "wimble/core/config.h"
#include "wimble/core/types.h"

namespace wimble::detail {

inline void race_point() {
    thread_local u32 state = 0;
    if (state == 0) {
        // Değişkenin adresi her thread'de farklıdır. xorshift'in durumu sıfır olamaz.
        const u64 address = reinterpret_cast<std::uintptr_t>(&state);
        state = (static_cast<u32>(address >> 4) * 0x9E3779B1u) | 1u;
    }
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;

    const u32 pick = state >> 22; // 0..1023
    u32 pauses = 0;
    if (pick == 0) {
        pauses = 64 + (state & 1023); // yaklaşık 1-13 us
    } else if (pick < 128) {
        pauses = 1 + (state & 7);
    }
    for (u32 i = 0; i < pauses; ++i) {
        cpu_relax();
    }
}

} // namespace wimble::detail

#define WIMBLE_RACE_POINT() ::wimble::detail::race_point()

#else

#define WIMBLE_RACE_POINT() ((void)0)

#endif
