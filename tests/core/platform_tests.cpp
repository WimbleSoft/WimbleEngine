#include "support/test.h"
#include "wimble/core/log.h"
#include "wimble/core/platform.h"

#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

using namespace wimble;

namespace {

constexpr u64 ms = 1'000'000;

void sleep_ms(int milliseconds) {
    std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

} // namespace

// --- Virtual memory ---

TEST_CASE(platform_vm_commit_is_counted_and_zeroed) {
    const usize bytes = 4 * platform::page_size;
    u8* const base = static_cast<u8*>(platform::vm_reserve(bytes));
    REQUIRE(base != nullptr);
    REQUIRE_EQ(reinterpret_cast<std::uintptr_t>(base) % platform::reserve_granularity, 0);

    const u64 before = platform::vm_commit_call_count();
    REQUIRE(platform::vm_commit(base, bytes));
    REQUIRE_EQ(platform::vm_commit_call_count() - before, 1);
    base[0] = 1;
    base[bytes - 1] = 2;

    platform::vm_decommit(base, bytes);
    REQUIRE_EQ(platform::vm_commit_call_count() - before, 1);
    REQUIRE(platform::vm_commit(base, bytes));
    REQUIRE_EQ(platform::vm_commit_call_count() - before, 2);
    REQUIRE_EQ(base[0], 0);
    REQUIRE_EQ(base[bytes - 1], 0);
    platform::vm_release(base, bytes);
}

CHILD_CASE(child_vm_release_inside_range) {
    const usize bytes = 4 * platform::page_size;
    u8* const base = static_cast<u8*>(platform::vm_reserve(bytes));
    REQUIRE(base != nullptr);
    platform::vm_release(base + platform::page_size, bytes);
}

TEST_CASE(platform_vm_release_stops_when_address_is_not_the_base) {
    test::require_child_stops("child_vm_release_inside_range", "MEM_RELEASE");
}

#if defined(WIMBLE_ASSERTS)

CHILD_CASE(child_vm_commit_null) {
    (void)platform::vm_commit(nullptr, platform::page_size);
}

TEST_CASE(platform_vm_commit_stops_on_null) {
    test::require_child_stops("child_vm_commit_null", "address != nullptr");
}

#endif

// --- Thread ---

namespace {

// Each step uses at least 4 KB of stack.
u32 use_stack(u32 depth) {
    volatile u8 page[4096];
    page[0] = static_cast<u8>(depth);
    if (depth == 0) {
        return page[0];
    }
    return use_stack(depth - 1) + (page[0] != 0 ? 1u : 0u);
}

void use_deep_stack(void* argument) {
    // 3 MB: does not fit in the program's default 1 MB stack.
    *static_cast<u32*>(argument) = use_stack(768);
}

} // namespace

TEST_CASE(platform_thread_gets_argument_and_stack_size) {
    u32 result = 0;
    platform::Thread thread;
    REQUIRE(platform::thread_create(thread, "deep stack", 16 * mib, use_deep_stack, &result));
    platform::thread_join(thread);
    // There are three values in 1..768 whose low byte is zero: 256, 512, 768.
    REQUIRE_EQ(result, 765);
}

namespace {

void do_nothing(void*) {}

void wait_for_gate(void* argument) {
    std::atomic<u32>& gate = *static_cast<std::atomic<u32>*>(argument);
    while (gate.load(std::memory_order_acquire) == 0) {
        platform::wait_on_address(gate, 0);
    }
}

} // namespace

CHILD_CASE(child_thread_handles) {
    std::uintptr_t first = 0;
    std::uintptr_t highest = 0;
    for (int i = 0; i < 200; ++i) {
        platform::Thread thread;
        REQUIRE(platform::thread_create(thread, "handle", mib, do_nothing, nullptr));
        const std::uintptr_t handle = reinterpret_cast<std::uintptr_t>(thread.handle);
        platform::thread_join(thread);
        if (i == 0) {
            first = handle;
        }
        highest = std::max(highest, handle);
    }
    // Handles go up by four: 200 leaks make 800.
    REQUIRE_LT(highest, first + 400);
}

// A fresh process is needed: when the handles closed by earlier tests are given out again, the values move around
// without a leak too.
TEST_CASE(platform_thread_join_closes_the_handle) {
    const test::ChildResult result = test::run_child("child_thread_handles");
    REQUIRE_EQ(result.exit_code, 0);
}

TEST_CASE(platform_thread_create_reports_failure) {
    platform::Thread thread;
    REQUIRE(!platform::thread_create(thread, "too big", usize{1} << 50, do_nothing, nullptr));
}

TEST_CASE(platform_thread_stack_is_only_reserved) {
    std::atomic<u32> gate{0};
    platform::Thread thread;
    const u64 before = platform::process_private_bytes();
    REQUIRE(platform::thread_create(thread, "big stack", 256 * mib, wait_for_gate, &gate));
    const u64 after = platform::process_private_bytes();
    gate.store(1, std::memory_order_release);
    platform::wake_one(gate);
    platform::thread_join(thread);
    REQUIRE_LT(after, before + 64 * mib);
}

namespace {

struct AffinityResult {
    u64 first_mask;
    u64 second_mask;
    u64 before_first;
    u64 before_second;
    u64 before_restore;
};

void change_affinity(void* argument) {
    AffinityResult& result = *static_cast<AffinityResult*>(argument);
    result.before_first = platform::set_current_thread_affinity(result.first_mask);
    result.before_second = platform::set_current_thread_affinity(result.second_mask);
    result.before_restore = platform::set_current_thread_affinity(result.before_first);
}

} // namespace

TEST_CASE(platform_affinity_returns_previous_mask) {
    const platform::CpuTopology topology = platform::query_cpu_topology();
    AffinityResult result{};
    result.first_mask = topology.process_mask & (~topology.process_mask + 1);
    result.second_mask = topology.core_masks[topology.core_count - 1];

    platform::Thread thread;
    REQUIRE(platform::thread_create(thread, "affinity", mib, change_affinity, &result));
    platform::thread_join(thread);
    REQUIRE_EQ(result.before_first, topology.process_mask);
    REQUIRE_EQ(result.before_second, result.first_mask);
    REQUIRE_EQ(result.before_restore, result.second_mask);
}

CHILD_CASE(child_affinity_outside_process_mask) {
    const u64 process_mask = platform::query_cpu_topology().process_mask;
    const u64 lowest = process_mask & (~process_mask + 1);
    const u64 highest = std::bit_floor(process_mask);
    // The first empty bit in the process mask. Processors are numbered from 0 without gaps, and the test above checks
    // that the machine
    // has another core, so this processor really exists.
    const u64 outside = ~process_mask & (process_mask + 1);

    REQUIRE_EQ(platform::set_current_thread_affinity(lowest), process_mask);
    REQUIRE_EQ(platform::set_current_thread_affinity(highest | outside), 0);
    REQUIRE_EQ(platform::set_current_thread_affinity(process_mask), lowest);
    std::printf("rejected");
}

TEST_CASE(platform_affinity_rejects_cores_outside_process_mask) {
    const platform::CpuTopology topology = platform::query_cpu_topology();
    if (topology.core_count == 1) {
        return;
    }
    const test::ChildResult result =
        test::run_child("child_affinity_outside_process_mask", topology.core_masks[0]);
    REQUIRE_EQ(result.error, "");
    REQUIRE_EQ(result.output, "rejected");
    REQUIRE_EQ(result.exit_code, 0);
}

// --- Waiting and waking ---

TEST_CASE(platform_wait_wakes_in_ping_pong) {
    constexpr u32 turns = 5000;
    std::atomic<u32> ping{0};
    std::atomic<u32> pong{0};
    std::thread partner([&] {
        for (u32 turn = 0; turn < turns; ++turn) {
            while (ping.load(std::memory_order_acquire) == turn) {
                platform::wait_on_address(ping, turn);
            }
            pong.store(turn + 1, std::memory_order_release);
            platform::wake_one(pong);
        }
    });
    for (u32 turn = 0; turn < turns; ++turn) {
        ping.store(turn + 1, std::memory_order_release);
        platform::wake_one(ping);
        while (pong.load(std::memory_order_acquire) == turn) {
            platform::wait_on_address(pong, turn);
        }
        test::progress();
    }
    partner.join();
}

TEST_CASE(platform_wake_all_wakes_every_sleeper) {
    std::atomic<u32> gate{0};
    std::atomic<u32> ready{0};
    std::atomic<u32> returns{0};
    std::vector<std::thread> threads;
    for (int i = 0; i < 8; ++i) {
        threads.emplace_back([&] {
            ready.fetch_add(1);
            while (gate.load(std::memory_order_acquire) == 0) {
                platform::wait_on_address(gate, 0);
                returns.fetch_add(1);
            }
        });
    }
    while (ready.load() != 8) {
        std::this_thread::yield();
    }
    sleep_ms(30); // all of them must really be asleep

    // The value has not changed: one that wakes sleeps again. A wait that does not sleep returns millions of times, a
    // wake_one
    // that wakes everyone 8 times. There is room for wake-ups without a reason.
    platform::wake_one(gate);
    sleep_ms(30);
    REQUIRE_LE(returns.load(), 4);

    gate.store(1, std::memory_order_release);
    platform::wake_all(gate);
    for (std::thread& thread : threads) {
        thread.join();
    }
}

TEST_CASE(platform_timed_wait_times_out_only_when_value_matches) {
    std::atomic<u32> value{5};
    u64 start = platform::now_ns();
    while (platform::wait_on_address_for(value, 5, 60 * ms)) {
        start = platform::now_ns();
    }
    // The timer can return a tick early, so exactly 60 ms is not expected.
    REQUIRE_GE(platform::now_ns() - start, 30 * ms);

    start = platform::now_ns();
    REQUIRE(platform::wait_on_address_for(value, 4, 20'000 * ms));
    REQUIRE_LT(platform::now_ns() - start, 10'000 * ms);
}

TEST_CASE(platform_wait_compares_every_byte) {
    // A value whose low byte is 0 puts a wait that compares only the first byte to sleep.
    std::atomic<u32> value{0x01000100};
    const u64 start = platform::now_ns();
    REQUIRE(platform::wait_on_address_for(value, 0, 2000 * ms));
    REQUIRE_LT(platform::now_ns() - start, 1000 * ms);
}

TEST_CASE(platform_short_wait_is_not_rounded_to_zero) {
    std::atomic<u32> value{0};
    const u64 start = platform::now_ns();
    for (int i = 0; i < 20; ++i) {
        (void)platform::wait_on_address_for(value, 0, ms / 2);
    }
    REQUIRE_GE(platform::now_ns() - start, 5 * ms);
}

namespace {

// A thread that sleeps for timeout_ns must not run out of time before it is woken after asleep_ms.
void require_sleeps_until_woken(u64 timeout_ns, int asleep_ms) {
    std::atomic<u32> value{0};
    std::atomic<bool> timed_out{false};
    std::thread sleeper([&] {
        while (value.load(std::memory_order_acquire) == 0) {
            if (!platform::wait_on_address_for(value, 0, timeout_ns)) {
                timed_out.store(true);
                return;
            }
        }
    });
    sleep_ms(asleep_ms);
    value.store(1, std::memory_order_release);
    platform::wake_one(value);
    sleeper.join();
    REQUIRE(!timed_out.load());
}

} // namespace

TEST_CASE(platform_timed_wait_returns_when_woken) {
    require_sleeps_until_woken(20'000 * ms, 30);
}

TEST_CASE(platform_long_wait_does_not_wrap_to_32_bits) {
    // If the millisecond count is cut to 32 bits, 5 is left.
    require_sleeps_until_woken(((u64{1} << 32) + 5) * ms, 100);
}

// --- Clock ---

TEST_CASE(platform_clock_matches_steady_clock) {
    using Clock = std::chrono::steady_clock;
    const u64 outer_start = platform::now_ns();
    const Clock::time_point reference_start = Clock::now();
    const u64 inner_start = platform::now_ns();
    sleep_ms(50);
    const u64 inner_end = platform::now_ns();
    const Clock::time_point reference_end = Clock::now();
    const u64 outer_end = platform::now_ns();

    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(reference_end - reference_start);
    const u64 reference = static_cast<u64>(elapsed.count());
    // The reference must stay between the inner and the outer measurement, with a margin of 1 us for rounding.
    REQUIRE_LE(inner_end - inner_start, reference + 1000);
    REQUIRE_LE(reference, outer_end - outer_start + 1000);
}

TEST_CASE(platform_clock_has_the_steady_clock_epoch) {
    // The order matters: if read the other way round the unsigned subtraction overflows.
    const u64 mine = platform::now_ns();
    const auto since_epoch = std::chrono::steady_clock::now().time_since_epoch();
    const u64 reference =
        static_cast<u64>(std::chrono::duration_cast<std::chrono::nanoseconds>(since_epoch).count());
    REQUIRE_LT(reference - mine, 1000 * ms);
}

// --- Topology ---

namespace {

void require_consistent(const platform::CpuTopology& topology) {
    REQUIRE_EQ(topology.logical_count, std::popcount(topology.process_mask));
    REQUIRE_GT(topology.group_count, 0);

    u64 all_groups = 0;
    u32 cores_seen = 0;
    for (u32 g = 0; g < topology.group_count; ++g) {
        const platform::CacheGroup& group = topology.groups[g];
        REQUIRE_GT(group.core_count, 0);
        // Shows up if L2 is counted as L3 by mistake.
        REQUIRE(group.l3_bytes == 0 || group.l3_bytes >= 2 * mib);
        REQUIRE_EQ(group.first_core, cores_seen);
        REQUIRE_EQ(all_groups & group.logical_mask, 0);
        all_groups |= group.logical_mask;

        u64 group_cores = 0;
        for (u32 c = 0; c < group.core_count; ++c) {
            const u64 core = topology.core_masks[group.first_core + c];
            REQUIRE_NE(core, 0);
            REQUIRE_EQ(group_cores & core, 0);
            group_cores |= core;
        }
        REQUIRE_EQ(group_cores, group.logical_mask);
        cores_seen += group.core_count;
    }
    REQUIRE_EQ(cores_seen, topology.core_count);
    REQUIRE_EQ(all_groups, topology.process_mask);
}

} // namespace

TEST_CASE(platform_topology_masks_are_consistent) {
    const platform::CpuTopology topology = platform::query_cpu_topology();
    require_consistent(topology);
    REQUIRE_GT(topology.groups[0].l3_bytes, 0);
}

CHILD_CASE(child_print_topology) {
    const platform::CpuTopology topology = platform::query_cpu_topology();
    require_consistent(topology);
    std::printf("mask=%llX logical=%u cores=%u groups=%u", topology.process_mask, topology.logical_count,
                topology.core_count, topology.group_count);
}

TEST_CASE(platform_topology_follows_process_mask) {
    const platform::CpuTopology topology = platform::query_cpu_topology();
    // The first core of the last group completely, and one logical core of the second core if there is one:
    // the other groups are left empty and must be dropped.
    const platform::CacheGroup& group = topology.groups[topology.group_count - 1];
    u64 mask = topology.core_masks[group.first_core];
    u32 cores = 1;
    if (group.core_count > 1) {
        const u64 second = topology.core_masks[group.first_core + 1];
        mask |= second & (~second + 1);
        cores = 2;
    }

    char expected[128];
    std::snprintf(expected, sizeof(expected), "mask=%llX logical=%d cores=%u groups=1", mask, std::popcount(mask),
                  cores);
    const test::ChildResult result = test::run_child("child_print_topology", mask);
    REQUIRE_EQ(result.error, "");
    REQUIRE_EQ(result.output, expected);
    REQUIRE_EQ(result.exit_code, 0);
}

// --- Process ---

TEST_CASE(platform_private_bytes_follow_commit) {
    const usize bytes = 64 * mib;
    void* const base = platform::vm_reserve(bytes);
    REQUIRE(base != nullptr);
    const u64 before = platform::process_private_bytes();
    REQUIRE(platform::vm_commit(base, bytes));
    const u64 after = platform::process_private_bytes();
    platform::vm_release(base, bytes);
    // Other threads in the process can give back a little memory meanwhile.
    REQUIRE_GE(after, before + bytes - 4 * mib);
    REQUIRE_LE(platform::process_private_bytes(), after - bytes / 2);
}

TEST_CASE(platform_process_cycles_advance) {
    const u64 before = platform::process_cycles();
    // It spins on another thread: this is how an implementation that counts only the caller's cycles is caught.
    std::thread spinner([] {
        const u64 start = platform::now_ns();
        while (platform::now_ns() - start < 20 * ms) {
        }
    });
    spinner.join();
    // 20 ms is 20 million cycles at 1 GHz. Half of it is a margin for interruptions.
    REQUIRE_GT(platform::process_cycles() - before, 10'000'000);
}

// --- Log ---

CHILD_CASE(child_logs_long_line) {
    const std::string text(5000, 'x');
    log_error("%s", text.c_str());
}

TEST_CASE(log_cuts_a_line_longer_than_its_buffer) {
    const test::ChildResult result = test::run_child("child_logs_long_line");
    REQUIRE_EQ(result.exit_code, 0);
    REQUIRE_GT(result.error.size(), 1000);
    REQUIRE_LE(result.error.size(), 2048);
    REQUIRE(result.error.back() == '\n');
}
