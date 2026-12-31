#pragma once

namespace wimble::detail {

[[noreturn]] void check_failed(const char* expression, const char* file, int line, const char* format, ...);

} // namespace wimble::detail

// WIMBLE_CHECK(condition) or WIMBLE_CHECK(condition, "printf format", ...). The format must be a string literal.
#define WIMBLE_CHECK(condition, ...) \
    ((condition) ? (void)0 : ::wimble::detail::check_failed(#condition, __FILE__, __LINE__, "" __VA_ARGS__))

#if defined(WIMBLE_ASSERTS)
#define WIMBLE_ASSERT(condition, ...) WIMBLE_CHECK(condition, __VA_ARGS__)
#else
// sizeof runs nothing but counts the variables in the condition and the message as used.
#define WIMBLE_ASSERT(condition, ...) ((void)sizeof((WIMBLE_CHECK(condition, __VA_ARGS__), 0)))
#endif
