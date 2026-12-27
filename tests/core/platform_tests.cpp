#include "support/test.h"
#include "wimble/core/platform.h"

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

// --- Sanal bellek ---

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
    platform::vm_release(base);
}

// --- Thread ---

namespace {

// Her adım en az 4 KB yığın kullanır.
u32 use_stack(u32 depth) {
    volatile u8 page[4096];
    page[0] = static_cast<u8>(depth);
    if (depth == 0) {
        return page[0];
    }
    return use_stack(depth - 1) + (page[0] != 0 ? 1u : 0u);
}

void use_deep_stack(void* argument) {
    // 3 MB: programın varsayılan 1 MB yığınına sığmaz.
    *static_cast<u32*>(argument) = use_stack(768);
}

} // namespace

TEST_CASE(platform_thread_gets_argument_and_stack_size) {
    u32 result = 0;
    platform::Thread thread;
    REQUIRE(platform::thread_create(thread, "deep stack", 16 * mib, use_deep_stack, &result));
    platform::thread_join(thread);
    // 1..768 arasında alt baytı sıfır olan üç değer var: 256, 512, 768.
    REQUIRE_EQ(result, 765);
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
    // Süreç maskesindeki ilk boş bit. İşlemciler 0'dan boşluksuz numaralanır ve üst test makinede
    // başka çekirdek olduğunu denetler, bu yüzden bu işlemci gerçekten vardır.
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

// --- Bekletme ve uyandırma ---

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
    std::vector<std::thread> threads;
    for (int i = 0; i < 4; ++i) {
        threads.emplace_back([&] {
            ready.fetch_add(1);
            while (gate.load(std::memory_order_acquire) == 0) {
                platform::wait_on_address(gate, 0);
            }
        });
    }
    while (ready.load() != 4) {
        std::this_thread::yield();
    }
    sleep_ms(30); // hepsi gerçekten uyusun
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
    // Zamanlayıcı bir adım erken dönebilir, bu yüzden tam 60 ms beklenmez.
    REQUIRE_GE(platform::now_ns() - start, 30 * ms);

    start = platform::now_ns();
    REQUIRE(platform::wait_on_address_for(value, 4, 20'000 * ms));
    REQUIRE_LT(platform::now_ns() - start, 10'000 * ms);
}

TEST_CASE(platform_timed_wait_returns_when_woken) {
    std::atomic<u32> value{0};
    std::atomic<bool> timed_out{false};
    std::thread sleeper([&] {
        while (value.load(std::memory_order_acquire) == 0) {
            if (!platform::wait_on_address_for(value, 0, 20'000 * ms)) {
                timed_out.store(true);
                return;
            }
        }
    });
    sleep_ms(30);
    value.store(1, std::memory_order_release);
    platform::wake_one(value);
    sleeper.join();
    REQUIRE(!timed_out.load());
}

// --- Saat ---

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
    // Referans iç ve dış ölçümün arasında kalmalı, 1 us yuvarlama payıyla.
    REQUIRE_LE(inner_end - inner_start, reference + 1000);
    REQUIRE_LE(reference, outer_end - outer_start + 1000);
}

// --- Topoloji ---

TEST_CASE(platform_topology_masks_are_consistent) {
    const platform::CpuTopology topology = platform::query_cpu_topology();
    REQUIRE_EQ(topology.logical_count, std::popcount(topology.process_mask));
    REQUIRE_GT(topology.group_count, 0);

    u64 all_groups = 0;
    u32 cores_seen = 0;
    for (u32 g = 0; g < topology.group_count; ++g) {
        const platform::CacheGroup& group = topology.groups[g];
        REQUIRE_GT(group.core_count, 0);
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

CHILD_CASE(child_print_topology) {
    const platform::CpuTopology topology = platform::query_cpu_topology();
    std::printf("mask=%llX logical=%u cores=%u groups=%u", topology.process_mask, topology.logical_count,
                topology.core_count, topology.group_count);
}

TEST_CASE(platform_topology_follows_process_mask) {
    const platform::CpuTopology topology = platform::query_cpu_topology();
    // Son grubun ilk çekirdeği bütünüyle, varsa ikinci çekirdeğin tek mantıksal çekirdeği:
    // diğer gruplar boş kalır ve atılmalıdır.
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
    REQUIRE_EQ(result.output, expected);
    REQUIRE_EQ(result.exit_code, 0);
}

// --- Süreç ---

TEST_CASE(platform_private_bytes_follow_commit) {
    const usize bytes = 64 * mib;
    void* const base = platform::vm_reserve(bytes);
    REQUIRE(base != nullptr);
    const u64 before = platform::process_private_bytes();
    REQUIRE(platform::vm_commit(base, bytes));
    const u64 after = platform::process_private_bytes();
    platform::vm_release(base);
    // Süreçteki diğer thread'ler bu arada az miktarda bellek geri verebilir.
    REQUIRE_GE(after, before + bytes - 4 * mib);
}

TEST_CASE(platform_process_cycles_advance) {
    const u64 before = platform::process_cycles();
    const u64 start = platform::now_ns();
    while (platform::now_ns() - start < 20 * ms) {
    }
    // 20 ms dönen bir thread, 100 MHz'te bile 2 milyon çevrim harcar. Yarısı kesintiye pay.
    REQUIRE_GT(platform::process_cycles() - before, 1'000'000);
}
