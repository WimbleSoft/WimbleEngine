#pragma once

#include "wimble/core/types.h"

namespace wimble::crowd {

// The agent record in the state file, docs/godot-comparison.md.
struct StateRecord {
    f32 x;
    f32 z;
    f32 goal_x;
    f32 goal_z;
    u32 goal_count;
};
static_assert(sizeof(StateRecord) == 20);

struct StateComparison {
    usize deviating; // agents that deviate by more than 1 mm in x or z
    f64 max_deviation; // meters, x and z separately. Infinity for a position that is not a number.
    usize goal_mismatches; // agents whose goal counter or goal point differs
    bool valid;
};

// count cannot be zero.
[[nodiscard]] StateComparison compare_states(const StateRecord* a, const StateRecord* b, usize count);

} // namespace wimble::crowd
