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

// clang-cl _MSC_VER'i de tanımlar, bu yüzden önce Clang'a bakılır.
#if defined(__clang__)
#define WIMBLE_COMPILER "Clang " __clang_version__
#elif defined(_MSC_VER)
#define WIMBLE_COMPILER "MSVC " WIMBLE_STRINGIZE(_MSC_FULL_VER)
#else
#error "Unsupported compiler"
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
// sizeof ifadeyi çalıştırmaz ama değişkenleri kullanılmış sayar.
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

// Düz bir kelimeye relaxed atomik erişim. libc++ std::atomic_ref'i ancak LLVM 19 ile getirdi.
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
