#include "support/test.h"
#include "wimble/core/assert.h"

#include <cstdio>
#include <string>

using namespace wimble;

CHILD_CASE(child_check_fails) {
    const volatile int source = 7;
    const int value = source;
    // Output left in the buffer would be lost without fflush.
    std::printf("buffered output");
    WIMBLE_CHECK(value == 8, "value was %d", value);
}

TEST_CASE(assert_check_reports_and_exits_with_3) {
    const test::ChildResult result = test::run_child("child_check_fails");
    REQUIRE_EQ(result.exit_code, 3);
    REQUIRE(result.error.find("value == 8") != std::string::npos);
    REQUIRE(result.error.find("value was 7") != std::string::npos);
    REQUIRE(result.error.find("assert_tests.cpp") != std::string::npos);
    REQUIRE_EQ(result.output, "buffered output");
}

#if defined(WIMBLE_ASSERTS)

CHILD_CASE(child_assert_fails) {
    const volatile int source = 7;
    const int value = source;
    WIMBLE_ASSERT(value == 9);
}

TEST_CASE(assert_assert_exits_with_3_when_enabled) {
    const test::ChildResult result = test::run_child("child_assert_fails");
    REQUIRE_EQ(result.exit_code, 3);
    REQUIRE(result.error.find("value == 9") != std::string::npos);
}

#else

TEST_CASE(assert_assert_is_not_evaluated_when_disabled) {
    int evaluations = 0;
    WIMBLE_ASSERT(++evaluations == 100);
    REQUIRE_EQ(evaluations, 0);
}

#endif
