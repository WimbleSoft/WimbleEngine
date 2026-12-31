#pragma once

#include "wimble/core/types.h"

namespace wimble {

// Overwrites an existing file. False if it cannot be opened or not everything could be written.
[[nodiscard]] bool write_file(const char* path, const void* data, usize bytes);

} // namespace wimble
