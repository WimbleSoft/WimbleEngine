#pragma once

#include "wimble/core/config.h"
#include "wimble/core/types.h"

#include <cstring>

namespace wimble {

inline constexpr u8 retired_byte = 0xDD;

// Sahibine geri verilen ama commit edilmiş kalan bellek: asan'da zehirlenir,
// diğer denetimli derlemelerde desenle doldurulur.
inline void retire_memory([[maybe_unused]] void* address, [[maybe_unused]] usize bytes) {
#if defined(WIMBLE_ASAN)
    WIMBLE_ASAN_POISON(address, bytes);
#elif defined(WIMBLE_ASSERTS)
    std::memset(address, retired_byte, bytes);
#endif
}

} // namespace wimble
