#pragma once

#include "wimble/core/types.h"

#include <atomic>

#if defined(_M_X64) || defined(__x86_64__)
#define WIMBLE_X64
#include <emmintrin.h>
#elif defined(_M_ARM64) || defined(__aarch64__)
#define WIMBLE_ARM64
#if !defined(__clang__)
#include <intrin.h>
#endif
#else
#error "Unsupported architecture"
#endif

#define WIMBLE_STRINGIZE_IMPL(x) #x
#define WIMBLE_STRINGIZE(x) WIMBLE_STRINGIZE_IMPL(x)

// clang-cl defines _MSC_VER too, so Clang is checked first.
#if defined(__clang__)
#define WIMBLE_COMPILER "Clang " __clang_version__
#elif defined(_MSC_VER)
#define WIMBLE_COMPILER "MSVC " WIMBLE_STRINGIZE(_MSC_FULL_VER)
#else
#error "Unsupported compiler"
#endif

// Every call inside the function is inlined. MSVC otherwise leaves calls between the 8-wide operations of a large loop,
// and every value goes through memory there. Does not change results.
#if defined(__clang__)
#define WIMBLE_FLATTEN [[gnu::flatten]]
#else
#define WIMBLE_FLATTEN [[msvc::flatten]]
#endif

// For rarely taken code that would make a hot loop longer.
#if defined(__clang__)
#define WIMBLE_NOINLINE [[gnu::noinline]]
#else
#define WIMBLE_NOINLINE [[msvc::noinline]]
#endif

#if defined(__SANITIZE_ADDRESS__)
#define WIMBLE_ASAN
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define WIMBLE_ASAN
#endif
#endif

#if defined(WIMBLE_ASAN)
#include <sanitizer/asan_interface.h>
#define WIMBLE_ASAN_POISON(address, bytes) __asan_poison_memory_region((address), (bytes))
#define WIMBLE_ASAN_UNPOISON(address, bytes) __asan_unpoison_memory_region((address), (bytes))
#define WIMBLE_ASAN_IS_POISONED(address) (__asan_address_is_poisoned(address) != 0)
#else
// sizeof does not run the expression but counts the variables as used.
#define WIMBLE_ASAN_POISON(address, bytes) ((void)sizeof(address), (void)sizeof(bytes))
#define WIMBLE_ASAN_UNPOISON(address, bytes) ((void)sizeof(address), (void)sizeof(bytes))
#endif

namespace wimble {

inline void cpu_relax() {
#if defined(WIMBLE_X64)
    _mm_pause();
#elif defined(__clang__)
    __builtin_arm_yield();
#else
    __yield();
#endif
}

// Asks for a cache line that will be read soon. Any address is allowed.
inline void prefetch(const void* address) {
#if defined(WIMBLE_X64)
    _mm_prefetch(static_cast<const char*>(address), _MM_HINT_T0);
#elif defined(__clang__)
    __builtin_prefetch(address);
#else
    __prefetch(address);
#endif
}

// Relaxed atomic access to a plain word. libc++ got std::atomic_ref only with LLVM 19.
#if defined(__cpp_lib_atomic_ref)
[[nodiscard]] inline u64 load_relaxed(u64& word) {
    return std::atomic_ref<u64>(word).load(std::memory_order_relaxed);
}
inline void store_relaxed(u64& word, u64 value) {
    std::atomic_ref<u64>(word).store(value, std::memory_order_relaxed);
}
#else
[[nodiscard]] inline u64 load_relaxed(u64& word) {
    return __atomic_load_n(&word, __ATOMIC_RELAXED);
}
inline void store_relaxed(u64& word, u64 value) {
    __atomic_store_n(&word, value, __ATOMIC_RELAXED);
}
#endif

} // namespace wimble
