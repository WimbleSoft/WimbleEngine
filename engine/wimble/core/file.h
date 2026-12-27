#pragma once

#include "wimble/core/types.h"

namespace wimble {

// Var olan dosyanın üstüne yazar. Açılamazsa ya da hepsi yazılamazsa false.
[[nodiscard]] bool write_file(const char* path, const void* data, usize bytes);

} // namespace wimble
