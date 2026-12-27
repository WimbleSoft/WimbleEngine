#pragma once

#include <emmintrin.h>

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
    _mm_pause();
}

} // namespace wimble
