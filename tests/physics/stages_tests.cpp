#include "jobs/random.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/stages.h"
#include "wimble/physics/testing.h"

#include <atomic>
#include <memory>

using namespace wimble;
using namespace wimble::physics;

namespace {

constexpr u32 max_items = 200;
constexpr u32 max_list = 12;

// Each item reads an item of the previous non-empty stage. The values are not atomic: if the order or visibility breaks
// the stamp of the old list is read, and if a part runs twice the counter becomes 2.
struct ListCheck {
    struct Stage {
        ListCheck* list;
        const Stage* previous; // null if there is none
        u32 item_count;
        u64 stamp;
        u64 values[max_items];
        u32 runs[max_items];
    };

    static void run_part(void* context, u32 begin, u32 end, u32 worker) {
        Stage& stage = *static_cast<Stage*>(context);
        ListCheck& list = *stage.list;
        if (begin >= end || end > stage.item_count || worker >= list.worker_count) {
            list.errors.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        for (u32 i = begin; i < end; ++i) {
            const Stage* const previous = stage.previous;
            if (previous != nullptr && previous->values[i % previous->item_count] != previous->stamp) {
                list.errors.fetch_add(1, std::memory_order_relaxed);
            }
            stage.values[i] = stage.stamp;
            ++stage.runs[i];
        }
    }

    u32 worker_count = 0;
    std::atomic<u32> errors{0};
    Stage stages[max_list];
};

struct Runner {
    explicit Runner(u32 max_stages) {
        REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 1 * mib}));
        stages.init(arena, max_stages);
    }
    Arena arena;
    StageRunner stages;
};

} // namespace

TEST_CASE(stages_run_each_part_once) {
    const auto list = std::make_unique<ListCheck>();
    for (const u32 worker_count : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        Runner runner(max_list);
        test::Random random{worker_count};
        list->worker_count = worker_count;
        const u32 list_count = 10'000 / test::slow_divisor;
        for (u32 round = 0; round < list_count; ++round) {
            const u32 stage_count = random.below(max_list + 1);
            runner.stages.begin(worker_count);
            const ListCheck::Stage* previous = nullptr;
            for (u32 i = 0; i < stage_count; ++i) {
                ListCheck::Stage& stage = list->stages[i];
                const u32 kind = random.below(4);
                stage.item_count = kind == 0 ? 0 : 1 + random.below(kind == 1 ? 4 : max_items);
                stage.list = list.get();
                stage.previous = previous;
                stage.stamp = (static_cast<u64>(worker_count) << 40) + round * u64{max_list} + i + 1;
                for (u32 item = 0; item < stage.item_count; ++item) {
                    stage.runs[item] = 0;
                }
                const u32 index =
                    random.below(2) == 0
                        ? runner.stages.add(&ListCheck::run_part, &stage, stage.item_count, 1 + random.below(40))
                        : runner.stages.add_even(&ListCheck::run_part, &stage, stage.item_count);
                REQUIRE_EQ(index, i);
                previous = stage.item_count != 0 ? &stage : previous;
            }
            runner.stages.run(*jobs);
            REQUIRE_EQ(list->errors.load(), 0u);
            for (u32 i = 0; i < stage_count; ++i) {
                const ListCheck::Stage& stage = list->stages[i];
                for (u32 item = 0; item < stage.item_count; ++item) {
                    REQUIRE_EQ(stage.runs[item], 1u);
                }
            }
            if (round % 100 == 0) {
                test::progress();
            }
        }
    }
}

TEST_CASE(stages_can_be_added_by_a_single_part_stage) {
    // The solver's layout: a stage with one part that adds the following stages once the counts are known.
    struct Chain {
        StageRunner* stages;
        u32 left;
        u32 sum[64];

        static void count(void* context, u32 begin, u32 end, u32) {
            Chain& chain = *static_cast<Chain*>(context);
            for (u32 i = begin; i < end; ++i) {
                ++chain.sum[i];
            }
        }
        static void extend(void* context, u32, u32, u32) {
            Chain& chain = *static_cast<Chain*>(context);
            chain.stages->add(&Chain::count, context, 64, 1);
            if (--chain.left != 0) {
                chain.stages->add(&Chain::extend, context, 1, 1);
            }
        }
    };
    test::JobScope jobs(JobSystemDesc{.worker_count = 7});
    Runner runner(64);
    for (u32 round = 0; round < 1000 / test::slow_divisor; ++round) {
        Chain chain{&runner.stages, 20, {}};
        runner.stages.begin(7);
        runner.stages.add(&Chain::extend, &chain, 1, 1);
        runner.stages.run(*jobs);
        REQUIRE_EQ(chain.left, 0u);
        for (const u32 value : chain.sum) {
            REQUIRE_EQ(value, 20u);
        }
    }
}

TEST_CASE(stages_finish_without_a_busy_worker) {
    // The list finishes while the other worker is stuck in another job, then the same object is used again.
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    Runner runner(8);
    std::atomic<u32> started{0};
    std::atomic<u32> release{0};
    JobCounter counter;
    jobs->submit(&counter, [&started, &release](u32) {
        started.store(1, std::memory_order_release);
        while (release.load(std::memory_order_acquire) == 0) {
            cpu_relax();
        }
    });
    while (started.load(std::memory_order_acquire) == 0) {
        cpu_relax();
    }
    u32 runs[100] = {};
    const auto run = [&] {
        runner.stages.begin(2);
        for (u32 i = 0; i < 5; ++i) {
            runner.stages.add(
                [](void* context, u32 begin, u32 end, u32) {
                    for (u32 item = begin; item < end; ++item) {
                        ++static_cast<u32*>(context)[item];
                    }
                },
                runs, 100, 3);
        }
        runner.stages.run(*jobs);
    };
    run();
    for (const u32 count : runs) {
        REQUIRE_EQ(count, 5u);
    }
    release.store(1, std::memory_order_release);
    jobs->wait(counter);
    run();
    for (const u32 count : runs) {
        REQUIRE_EQ(count, 10u);
    }
}

TEST_CASE(stages_finish_with_a_full_queue) {
    // When the worker jobs do not fit in the queue they run inside the submission. Whichever enters first, the list
    // must finish.
    test::JobScope jobs(JobSystemDesc{.worker_count = 2, .queue_capacity = 2});
    Runner runner(4);
    std::atomic<u32> started{0};
    std::atomic<u32> release{0};
    std::atomic<u32> ran{0};
    JobCounter counter;
    jobs->submit(&counter, [&started, &release](u32) {
        started.store(1, std::memory_order_release);
        while (release.load(std::memory_order_acquire) == 0) {
            cpu_relax();
        }
    });
    while (started.load(std::memory_order_acquire) == 0) {
        cpu_relax();
    }
    for (u32 i = 0; i < 2; ++i) {
        jobs->submit(&counter, [&ran](u32) { ran.fetch_add(1, std::memory_order_relaxed); });
    }
    u32 runs[10] = {};
    runner.stages.begin(2);
    runner.stages.add(
        [](void* context, u32 begin, u32 end, u32) {
            for (u32 item = begin; item < end; ++item) {
                ++static_cast<u32*>(context)[item];
            }
        },
        runs, 10, 1);
    runner.stages.run(*jobs);
    for (const u32 count : runs) {
        REQUIRE_EQ(count, 1u);
    }
    release.store(1, std::memory_order_release);
    jobs->wait(counter);
    REQUIRE_EQ(ran.load(), 2u);
}

TEST_CASE(stages_survive_the_ticket_limit) {
    // If the ticket had grown too large to fit in the cursor, the part would never advance and the list would not
    // finish.
    for (const u32 worker_count : {1u, 7u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        Runner runner(8);
        StageTesting::set_next_ticket(runner.stages, StageTesting::ticket_limit - 22);
        u32 runs[100] = {};
        for (u32 round = 0; round < 10; ++round) {
            runner.stages.begin(worker_count);
            for (u32 i = 0; i < 5; ++i) {
                runner.stages.add(
                    [](void* context, u32 begin, u32 end, u32) {
                        for (u32 item = begin; item < end; ++item) {
                            ++static_cast<u32*>(context)[item];
                        }
                    },
                    runs, 100, 3);
            }
            runner.stages.run(*jobs);
            for (const u32 count : runs) {
                REQUIRE_EQ(count, (round + 1) * 5);
            }
        }
    }
}

TEST_CASE(stages_measure_their_phases) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    Runner runner(8);
    const auto spin = [](void*, u32, u32, u32) {
        const u64 start = platform::now_ns();
        while (platform::now_ns() - start < 2'000'000) {
            cpu_relax();
        }
    };
    runner.stages.begin(2);
    runner.stages.set_phase(1);
    runner.stages.add(spin, nullptr, 1, 1);
    runner.stages.set_phase(3);
    runner.stages.add(spin, nullptr, 4, 1);
    runner.stages.set_phase(1);
    runner.stages.add(spin, nullptr, 1, 1);
    runner.stages.run(*jobs);
    REQUIRE_EQ(runner.stages.phase_ns(0), 0u);
    REQUIRE_GE(runner.stages.phase_ns(1), 4'000'000u);
    REQUIRE_GE(runner.stages.phase_ns(3), 4'000'000u);
}
