#pragma once

#include "wimble/core/types.h"

namespace wimble {

enum class MemoryTag : u8 { jobs, ecs, commands, frame, gpu, physics, physics_geometry, samples, tests, count };

struct MemoryUsage {
    usize limit;
    usize current;
    usize peak;
};

// Called at startup, while the tag has no committed memory. Also resets the peak value.
// If it is not called, the default limits in budget.cpp apply.
void set_memory_budget(MemoryTag tag, usize limit);
[[nodiscard]] MemoryUsage memory_usage(MemoryTag tag);

// Commits inside a range reserved with platform::vm_reserve and charges it to the tag.
// If the limit would be exceeded or the operating system refuses, nothing changes and it returns false.
// Address and size must be multiples of the page, and the range must contain no page already committed.
[[nodiscard]] bool memory_commit(MemoryTag tag, void* address, usize bytes);
void memory_decommit(MemoryTag tag, void* address, usize bytes);
// Releases the reserved range. reserved_bytes is the size given to vm_reserve.
// The committed part must be the first committed_bytes bytes of the range.
void memory_release(MemoryTag tag, void* base, usize reserved_bytes, usize committed_bytes);

// For systems that do not report failure with null: if ok is false, WIMBLE_CHECK with the tag, the request and the
// limit.
void check_memory(bool ok, MemoryTag tag, usize requested);

} // namespace wimble
