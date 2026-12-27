#pragma once

#include "wimble/core/types.h"

namespace wimble {

// Nesil 0 geçersizdir, varsayılan değer hiçbir entity'yi göstermez.
struct Entity {
    u32 index = 0;
    u32 generation = 0;

    bool operator==(const Entity&) const = default;
};

} // namespace wimble
