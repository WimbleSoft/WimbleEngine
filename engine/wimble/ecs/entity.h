#pragma once

#include "wimble/core/types.h"

namespace wimble {

// Generation 0 is invalid, the default value points to no entity.
struct Entity {
    u32 index = 0;
    u32 generation = 0;

    bool operator==(const Entity&) const = default;
};

} // namespace wimble
