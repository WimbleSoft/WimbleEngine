#include "jobs/random.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/config.h"
#include "wimble/jobs/job_deque.h"

#include <atomic>
#include <cstring>
#include <thread>
#include <vector>

using namespace wimble;

namespace {

constexpr usize payload_words = Job::payload_bytes / sizeof(u64);

Job make_item(u64 value) {
    Job job{};
    for (usize i = 0; i < payload_words; ++i) {
        const u64 word = value * payload_words + i;
        std::memcpy(job.payload + i * sizeof(u64), &word, sizeof(u64));
    }
    return job;
}

// All words must come from the same item: if a mixed copy was taken from a slot that wrapped around it shows up here.
u64 item_value(const Job& job) {
    u64 first = 0;
    std::memcpy(&first, job.payload, sizeof(u64));
    for (usize i = 1; i < payload_words; ++i) {
        u64 word = 0;
        std::memcpy(&word, job.payload + i * sizeof(u64), sizeof(u64));
        REQUIRE_EQ(word, first + i);
    }
    REQUIRE_EQ(first % payload_words, 0);
    return first / payload_words;
}

} // namespace

TEST_CASE(job_deque_unused_queue_is_empty) {
    std::vector<JobDeque::Slot> slots(4);
    JobDeque deque;
    deque.init(slots.data(), 4);
    Job job{};
    REQUIRE(!deque.pop(job));
    REQUIRE(deque.steal(job) == StealResult::empty);
    REQUIRE(!deque.pop(job));
    // Taking while empty must not have broken the indices.
    deque.push(make_item(7));
    REQUIRE_EQ(deque.size(), 1);
    REQUIRE(deque.pop(job));
    REQUIRE_EQ(item_value(job), 7);
    REQUIRE(!deque.pop(job));
}

TEST_CASE(job_deque_has_room_until_capacity) {
    std::vector<JobDeque::Slot> slots(8);
    JobDeque deque;
    deque.init(slots.data(), 8);
    Job job{};
    for (int turn = 0; turn < 5; ++turn) {
        for (u64 i = 0; i < 8; ++i) {
            REQUIRE(deque.has_room());
            deque.push(make_item(i));
        }
        REQUIRE(!deque.has_room());
        // A stolen item makes room too.
        REQUIRE(deque.steal(job) == StealResult::taken);
        REQUIRE(deque.has_room());
        while (deque.pop(job)) {
        }
    }
}

TEST_CASE(job_deque_owner_takes_newest_and_thief_oldest) {
    std::vector<JobDeque::Slot> slots(4);
    JobDeque deque;
    deque.init(slots.data(), 4);
    Job job{};
    for (u64 turn = 0; turn < 100; ++turn) {
        deque.push(make_item(turn * 3));
        deque.push(make_item(turn * 3 + 1));
        deque.push(make_item(turn * 3 + 2));
        REQUIRE(deque.steal(job) == StealResult::taken);
        REQUIRE_EQ(item_value(job), turn * 3);
        REQUIRE(deque.pop(job));
        REQUIRE_EQ(item_value(job), turn * 3 + 2);
        REQUIRE(deque.pop(job));
        REQUIRE_EQ(item_value(job), turn * 3 + 1);
        REQUIRE(!deque.pop(job));
        REQUIRE(deque.steal(job) == StealResult::empty);
    }
}

TEST_CASE(job_deque_every_item_is_taken_once) {
    constexpr u32 thief_count = 3;
    constexpr u64 item_count = 1'000'000 / test::slow_divisor;
    for (const u32 capacity : {2u, 4u, 64u}) {
        std::vector<JobDeque::Slot> slots(capacity);
        JobDeque deque;
        deque.init(slots.data(), capacity);
        std::vector<std::atomic<u32>> taken(item_count);
        std::atomic<bool> finished{false};
        std::atomic<u64> stolen{0};

        std::vector<std::thread> thieves;
        for (u32 t = 0; t < thief_count; ++t) {
            thieves.emplace_back([&] {
                Job job{};
                u64 count = 0;
                for (;;) {
                    // Read first: no item is added after the end.
                    const bool last_look = finished.load(std::memory_order_acquire);
                    const StealResult result = deque.steal(job);
                    if (result == StealResult::taken) {
                        taken[item_value(job)].fetch_add(1, std::memory_order_relaxed);
                        ++count;
                    } else if (result == StealResult::empty) {
                        if (last_look) {
                            break;
                        }
                        cpu_relax();
                    }
                }
                stolen.fetch_add(count);
            });
        }

        test::Random random{capacity};
        Job job{};
        u64 next = 0;
        while (next < item_count) {
            for (u32 burst = 1 + random.below(capacity); burst != 0 && next < item_count && deque.has_room(); --burst) {
                deque.push(make_item(next++));
            }
            for (u32 pops = random.below(3); pops != 0 && deque.pop(job); --pops) {
                taken[item_value(job)].fetch_add(1, std::memory_order_relaxed);
            }
            if (random.below(1024) == 0) {
                test::progress();
            }
        }
        while (deque.pop(job)) {
            taken[item_value(job)].fetch_add(1, std::memory_order_relaxed);
        }
        finished.store(true, std::memory_order_release);
        for (std::thread& thief : thieves) {
            thief.join();
        }

        for (const std::atomic<u32>& count : taken) {
            REQUIRE_EQ(count.load(), 1);
        }
        // If nothing was ever stolen the race has not been tried.
        REQUIRE_GT(stolen.load(), 0);
    }
}
