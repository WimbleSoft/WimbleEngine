#include "support/heap_counter.h"
#include "support/test.h"

#include <chrono>
#include <cstdlib>
#include <new>
#include <string>
#include <thread>

using namespace wimble;

CHILD_CASE(child_require_eq_fails) {
    const volatile int four = 4;
    const int left = four;
    REQUIRE_EQ(left, 5);
}

TEST_CASE(support_failed_comparison_exits_and_prints_values) {
    const test::ChildResult result = test::run_child("child_require_eq_fails");
    REQUIRE_EQ(result.exit_code, 1);
    REQUIRE(result.error.find("left == 5") != std::string::npos);
    REQUIRE(result.error.find("left:  4") != std::string::npos);
    REQUIRE(result.error.find("right: 5") != std::string::npos);
}

CHILD_CASE(child_stalls) {
    test::set_watchdog_limit(200'000'000);
    std::this_thread::sleep_for(std::chrono::seconds(20));
}

TEST_CASE(support_watchdog_stops_a_stalled_test) {
    const test::ChildResult result = test::run_child("child_stalls");
    REQUIRE_EQ(result.exit_code, 3);
    REQUIRE(result.error.find("watchdog: no progress") != std::string::npos);
    REQUIRE(result.error.find("child_stalls") != std::string::npos);
}

TEST_CASE(support_heap_counter_sees_every_new_form) {
    // operator new doğrudan çağrılır: new ifadesini derleyici kaldırabilir.
    u64 before = test::heap_new_count();
    void* const plain = ::operator new(32);
    REQUIRE_EQ(test::heap_new_count() - before, 1);
    ::operator delete(plain);

    before = test::heap_new_count();
    void* const array = ::operator new[](32);
    REQUIRE_EQ(test::heap_new_count() - before, 1);
    ::operator delete[](array);

    before = test::heap_new_count();
    void* const aligned = ::operator new(128, std::align_val_t{128});
    REQUIRE_EQ(test::heap_new_count() - before, 1);
    REQUIRE_EQ(reinterpret_cast<std::uintptr_t>(aligned) % 128, 0);
    ::operator delete(aligned, std::align_val_t{128});
}

TEST_CASE(support_heap_counter_sees_malloc_when_supported) {
    const u64 before = test::heap_malloc_count();
    void* const memory = std::malloc(32);
    const u64 counted = test::heap_malloc_count() - before;
    std::free(memory);
    REQUIRE_EQ(counted, test::heap_malloc_counted() ? 1 : 0);
}
