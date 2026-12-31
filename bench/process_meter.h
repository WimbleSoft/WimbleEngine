#pragma once

#include <cstdint>

// Independent of the engine: the same file is compiled into the Godot extension too, both sides are measured with the
// same code.
namespace process_meter {

// QPC, nanoseconds.
[[nodiscard]] std::uint64_t now_ns();

// The ones below return 0 on failure.

// Total cycles of all threads of the process, QueryProcessCycleTime.
[[nodiscard]] std::uint64_t process_cycles();
[[nodiscard]] std::uint64_t private_bytes();
// Keeps the calling thread busy for 200 ms: the highest of 200 windows of 1 ms.
[[nodiscard]] std::uint64_t measure_cycles_per_second();

} // namespace process_meter
