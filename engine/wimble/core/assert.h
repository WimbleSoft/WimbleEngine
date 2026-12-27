#pragma once

namespace wimble::detail {

[[noreturn]] void check_failed(const char* expression, const char* file, int line, const char* format, ...);

} // namespace wimble::detail

// WIMBLE_CHECK(koşul) ya da WIMBLE_CHECK(koşul, "printf biçimi", ...). Biçim metin sabiti olmalı.
#define WIMBLE_CHECK(condition, ...) \
    ((condition) ? (void)0 : ::wimble::detail::check_failed(#condition, __FILE__, __LINE__, "" __VA_ARGS__))

#if defined(WIMBLE_ASSERTS)
#define WIMBLE_ASSERT(condition, ...) WIMBLE_CHECK(condition, __VA_ARGS__)
#else
// sizeof hiçbir şeyi çalıştırmaz ama koşuldaki ve mesajdaki değişkenleri kullanılmış sayar.
#define WIMBLE_ASSERT(condition, ...) ((void)sizeof((WIMBLE_CHECK(condition, __VA_ARGS__), 0)))
#endif
