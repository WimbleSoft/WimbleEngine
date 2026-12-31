#pragma once

#include "wimble/core/types.h"

#include <cstddef>
#include <type_traits>

namespace wimble {

class JobCounter;

// payload is the copy on the stack of the thread that runs it.
using JobFunction = void (*)(u32 worker, void* payload);

struct Job {
    static constexpr usize payload_bytes = 48;
    static constexpr usize payload_alignment = 16;

    JobFunction function;
    JobCounter* counter; // can be null
    alignas(payload_alignment) std::byte payload[payload_bytes];
};

static_assert(sizeof(Job) == 64);
static_assert(std::is_trivially_copyable_v<Job>);

} // namespace wimble
