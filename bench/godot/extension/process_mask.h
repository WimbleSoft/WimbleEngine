#pragma once

#include <cstdint>

namespace crowd_bench {

// 0 on failure.
[[nodiscard]] std::uint64_t process_mask();

} // namespace crowd_bench
