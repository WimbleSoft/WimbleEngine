#pragma once

#include "wimble/core/types.h"

namespace wimble::test {

// splitmix64. The same seed gives the same sequence in every build.
struct Random {
    u64 state;

    u64 next() {
        state += 0x9E3779B97F4A7C15;
        u64 value = state;
        value = (value ^ (value >> 30)) * 0xBF58476D1CE4E5B9;
        value = (value ^ (value >> 27)) * 0x94D049BB133111EB;
        return value ^ (value >> 31);
    }

    // [0, limit)
    u32 below(u32 limit) { return static_cast<u32>(next() % limit); }
};

} // namespace wimble::test
