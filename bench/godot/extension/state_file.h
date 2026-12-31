#pragma once

#include "wimble/core/types.h"

#include <godot_cpp/variant/string.hpp>

#include <vector>

namespace crowd_bench {

// The agent record in the state file, docs/godot-comparison.md.
struct StateRecord {
    wimble::f32 x;
    wimble::f32 z;
    wimble::f32 goal_x;
    wimble::f32 goal_z;
    wimble::u32 goal_count;
};
static_assert(sizeof(StateRecord) == 20);

[[nodiscard]] bool write_records(const godot::String& path, const std::vector<StateRecord>& records);

} // namespace crowd_bench
