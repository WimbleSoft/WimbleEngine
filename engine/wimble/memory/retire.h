#pragma once

#include "wimble/core/config.h"
#include "wimble/core/types.h"

#include <cstring>

namespace wimble {

inline constexpr u8 retired_byte = 0xDD;

// Memory given back to its owner but still committed: poisoned in asan,
// filled with a pattern in the other checked builds.
inline void retire_memory([[maybe_unused]] void* address, [[maybe_unused]] usize bytes) {
#if defined(WIMBLE_ASAN)
    WIMBLE_ASAN_POISON(address, bytes);
#elif defined(WIMBLE_ASSERTS)
    std::memset(address, retired_byte, bytes);
#endif
}

} // namespace wimble
