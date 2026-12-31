#pragma once

#include "wimble/core/types.h"

namespace wimble::test {

// The first thing in the main() of tests and benchmarks: sets up abort and CRT reports so that they do not open a
// dialog,
// and installs the malloc counter.
void configure_crt();

// operator new calls since the start of the process.
[[nodiscard]] u64 heap_new_count();
// malloc, calloc and realloc calls. Advances only while heap_malloc_counted().
// operator new also goes to malloc, so the two counters are not added up.
[[nodiscard]] u64 heap_malloc_count();
[[nodiscard]] bool heap_malloc_counted();

} // namespace wimble::test
