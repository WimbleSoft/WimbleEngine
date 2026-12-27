#pragma once

#include "wimble/core/types.h"

namespace wimble::test {

// Test ve benchmark main()'inin ilk işi: abort ve CRT raporlarını kutu açmayacak biçimde ayarlar,
// malloc sayacını kurar.
void configure_crt();

// Süreç başından beri operator new çağrıları.
[[nodiscard]] u64 heap_new_count();
// malloc, calloc ve realloc çağrıları. Yalnızca heap_malloc_counted() iken ilerler.
// operator new de malloc'a gittiği için iki sayaç toplanmaz.
[[nodiscard]] u64 heap_malloc_count();
[[nodiscard]] bool heap_malloc_counted();

} // namespace wimble::test
