#pragma once

#include "wimble/core/types.h"

namespace wimble::physics {

// Küçükten büyüğe, kararlı. Anahtarın alttaki first_byte baytı karşılaştırılmaz. scratch da count uzunluğundadır.
void sort_keys(u64* keys, u64* scratch, u32 count, u32 first_byte);

} // namespace wimble::physics
