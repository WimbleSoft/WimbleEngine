#pragma once

#include "wimble/core/types.h"

#include <cstdio>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

namespace wimble::test {

using TestFunction = void (*)();

enum class CaseKind { test, child };

struct Registration {
    Registration(const char* case_name, TestFunction case_function, CaseKind case_kind);

    const char* name;
    TestFunction function;
    CaseKind kind;
    const Registration* next;
};

// The counter the watchdog looks at. Tests that can take longer than 30 seconds call it in their loops.
void progress();
// Only in --child cases, to try the watchdog itself.
void set_watchdog_limit(u64 limit_ns);

// Before the watchdog ends the process it prints every registered state from its own thread.
using WatchdogReport = void (*)(const void* context);
void add_watchdog_report(WatchdogReport report, const void* context);
void remove_watchdog_report(const void* context);

struct ChildResult {
    int exit_code;
    std::string output;
    std::string error;
};

// Starts the program again with --child <name> and waits for it to end. If affinity_mask is not 0 it becomes the
// process mask.
[[nodiscard]] ChildResult run_child(const char* name, u64 affinity_mask = 0);

// The child case must stop with WIMBLE_CHECK or WIMBLE_ASSERT: exit code 3, text in stderr.
void require_child_stops(const char* name, std::string_view text);

// Hides the value from the compiler. What follows a check known at compile time to fail counts as unreachable (C4702).
template <class T>
[[nodiscard]] T opaque(T value) {
    const volatile T hidden = value;
    return hidden;
}

// Prints the message and ends the process with code 1. Since there are no exceptions and it can be called from any
// thread,
// the first error ends the whole run.
[[noreturn]] void fail(const char* file, int line, const std::string& message);

template <class T>
[[nodiscard]] std::string to_text(const T& value) {
    if constexpr (std::is_same_v<T, bool>) {
        return value ? "true" : "false";
    } else if constexpr (std::is_enum_v<T>) {
        return to_text(static_cast<std::underlying_type_t<T>>(value));
    } else if constexpr (std::is_integral_v<T>) {
        return std::to_string(value);
    } else if constexpr (std::is_floating_point_v<T>) {
        char text[64];
        std::snprintf(text, sizeof(text), "%.17g", static_cast<double>(value));
        return text;
    } else if constexpr (std::is_null_pointer_v<T>) {
        return "nullptr";
    } else if constexpr (std::is_convertible_v<const T&, std::string_view>) {
        return "\"" + std::string(std::string_view(value)) + "\"";
    } else if constexpr (std::is_pointer_v<T>) {
        char text[32];
        std::snprintf(text, sizeof(text), "%p", static_cast<const void*>(value));
        return text;
    } else {
        return "<value>";
    }
}

template <class T>
inline constexpr bool is_plain_integer =
    std::is_integral_v<T> && !std::is_same_v<T, bool> && !std::is_same_v<T, char> && !std::is_same_v<T, wchar_t> &&
    !std::is_same_v<T, char8_t> && !std::is_same_v<T, char16_t> && !std::is_same_v<T, char32_t>;

// Signed and unsigned numbers are compared by their mathematical values.
template <class A, class B>
[[nodiscard]] bool is_equal(const A& a, const B& b) {
    if constexpr (is_plain_integer<A> && is_plain_integer<B>) {
        return std::cmp_equal(a, b);
    } else if constexpr (std::is_convertible_v<const A&, std::string_view> &&
                         std::is_convertible_v<const B&, std::string_view>) {
        return std::string_view(a) == std::string_view(b);
    } else {
        return a == b;
    }
}

template <class A, class B>
[[nodiscard]] bool is_less(const A& a, const B& b) {
    if constexpr (is_plain_integer<A> && is_plain_integer<B>) {
        return std::cmp_less(a, b);
    } else {
        return a < b;
    }
}

template <class A, class B>
void require_compare(bool ok, const A& a, const B& b, const char* expression, const char* file, int line) {
    if (!ok) {
        fail(file, line, std::string(expression) + "\n  left:  " + to_text(a) + "\n  right: " + to_text(b));
    }
}

struct Equal {
    template <class A, class B>
    static bool test(const A& a, const B& b) { return is_equal(a, b); }
};
struct NotEqual {
    template <class A, class B>
    static bool test(const A& a, const B& b) { return !is_equal(a, b); }
};
struct Less {
    template <class A, class B>
    static bool test(const A& a, const B& b) { return is_less(a, b); }
};
struct LessEqual {
    template <class A, class B>
    static bool test(const A& a, const B& b) { return is_less(a, b) || is_equal(a, b); }
};
struct Greater {
    template <class A, class B>
    static bool test(const A& a, const B& b) { return is_less(b, a); }
};
struct GreaterEqual {
    template <class A, class B>
    static bool test(const A& a, const B& b) { return is_less(b, a) || is_equal(a, b); }
};

template <class Comparison, class A, class B>
void require(const A& a, const B& b, const char* expression, const char* file, int line) {
    require_compare(Comparison::test(a, b), a, b, expression, file, line);
}

} // namespace wimble::test

#define WIMBLE_TEST_REGISTER(name, kind)                                                       \
    static void name();                                                                        \
    static const ::wimble::test::Registration name##_registration{#name, name, kind};          \
    static void name()

#define TEST_CASE(name) WIMBLE_TEST_REGISTER(name, ::wimble::test::CaseKind::test)
// Runs only with run_child, does not appear in the list.
#define CHILD_CASE(name) WIMBLE_TEST_REGISTER(name, ::wimble::test::CaseKind::child)

#define REQUIRE(condition) ((condition) ? (void)0 : ::wimble::test::fail(__FILE__, __LINE__, #condition))
#define WIMBLE_TEST_COMPARE(comparison, a, b, text) \
    ::wimble::test::require<::wimble::test::comparison>((a), (b), text, __FILE__, __LINE__)
#define REQUIRE_EQ(a, b) WIMBLE_TEST_COMPARE(Equal, a, b, #a " == " #b)
#define REQUIRE_NE(a, b) WIMBLE_TEST_COMPARE(NotEqual, a, b, #a " != " #b)
#define REQUIRE_LT(a, b) WIMBLE_TEST_COMPARE(Less, a, b, #a " < " #b)
#define REQUIRE_LE(a, b) WIMBLE_TEST_COMPARE(LessEqual, a, b, #a " <= " #b)
#define REQUIRE_GT(a, b) WIMBLE_TEST_COMPARE(Greater, a, b, #a " > " #b)
#define REQUIRE_GE(a, b) WIMBLE_TEST_COMPARE(GreaterEqual, a, b, #a " >= " #b)
