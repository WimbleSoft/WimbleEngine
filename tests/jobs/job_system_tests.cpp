#include "jobs/random.h"
#include "support/heap_counter.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/jobs/job_system.h"
#include "wimble/jobs/task_graph.h"
#include "wimble/jobs/worker_placement.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <initializer_list>
#include <limits>
#include <mutex>
#include <new>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace wimble;

namespace {

using Hits = std::vector<std::atomic<u32>>;

void require_all_once(const Hits& hits) {
    for (const std::atomic<u32>& hit : hits) {
        REQUIRE_EQ(hit.load(std::memory_order_relaxed), 1);
    }
}

void spin_until(const std::atomic<bool>& flag) {
    while (!flag.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
}

void spin_until(const std::atomic<u32>& value, u32 target) {
    while (value.load(std::memory_order_acquire) != target) {
        std::this_thread::yield();
    }
}

// Nobody returns until all count callers have arrived.
void meet(std::atomic<u32>& arrived, u32 count) {
    arrived.fetch_add(1, std::memory_order_acq_rel);
    spin_until(arrived, count);
}

void relax(u32 count) {
    for (u32 i = 0; i < count; ++i) {
        cpu_relax();
    }
}

} // namespace

// --- Submitting and waiting ---

TEST_CASE(jobs_every_job_runs_once) {
    constexpr u32 job_count = 10'000; // larger than the queue
    for (const u32 workers : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers, .queue_capacity = 1024});
        REQUIRE_EQ(jobs->worker_count(), workers);
        JobSystem* const system = &*jobs;
        Hits hits(job_count);
        JobCounter counter;
        for (u32 i = 0; i < job_count; ++i) {
            jobs->submit(&counter, [system, &hits, i](u32 worker) {
                REQUIRE_EQ(worker, system->worker_index());
                hits[i].fetch_add(1, std::memory_order_relaxed);
            });
        }
        jobs->wait(counter);
        require_all_once(hits);
        REQUIRE_EQ(jobs.total_stats().executed, job_count);
        // A finished counter can be used again.
        jobs->submit(&counter, [&hits](u32) { hits[0].fetch_add(1, std::memory_order_relaxed); });
        jobs->wait(counter);
        REQUIRE_EQ(hits[0].load(), 2);
    }
}

namespace {

struct alignas(16) FullPayload {
    u64 values[5];
    std::atomic<u32>* correct;

    void operator()(u32) const {
        REQUIRE_EQ(reinterpret_cast<std::uintptr_t>(this) % 16, 0);
        for (u64 i = 1; i < 5; ++i) {
            REQUIRE_EQ(values[i], values[0] + i);
        }
        correct->fetch_add(1, std::memory_order_relaxed);
    }
};
static_assert(sizeof(FullPayload) == Job::payload_bytes);

} // namespace

TEST_CASE(jobs_payload_arrives_intact) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4, .queue_capacity = 8});
    std::atomic<u32> correct{0};
    JobCounter counter;
    for (u64 i = 0; i < 20'000; ++i) {
        const u64 base = i * 1'000'003;
        jobs->submit(&counter, FullPayload{{base, base + 1, base + 2, base + 3, base + 4}, &correct});
    }
    jobs->wait(counter);
    REQUIRE_EQ(correct.load(), 20'000);
}

TEST_CASE(jobs_full_queue_runs_the_job_inside_submit) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1, .queue_capacity = 4});
    u32 ran = 0;
    JobCounter counter;
    for (int i = 0; i < 10; ++i) {
        jobs->submit(&counter, [&ran](u32) { ++ran; });
    }
    REQUIRE_EQ(ran, 6);
    REQUIRE_EQ(jobs->snapshot(0).queued, 4);
    REQUIRE_EQ(jobs->snapshot(0).stats.executed_inline, 6);
    REQUIRE(!jobs->try_submit(&counter, [&ran](u32) { ran += 1000; }));
    jobs->wait(counter);
    REQUIRE_EQ(ran, 10);
    REQUIRE_EQ(jobs->snapshot(0).stats.executed, 10);
}

TEST_CASE(jobs_two_systems_run_side_by_side) {
    const auto use = [] {
        test::JobScope jobs(JobSystemDesc{.worker_count = 3});
        for (int turn = 0; turn < 200; ++turn) {
            Hits hits(100);
            jobs->parallel_for(hits.size(), 1, [&hits](usize begin, usize, u32) { hits[begin].fetch_add(1); });
            require_all_once(hits);
        }
        // Each system must have run only its own jobs. The first parts are called directly, they are not jobs.
        REQUIRE_EQ(jobs.total_stats().executed, 200 * 99);
    };
    std::thread other(use);
    use();
    other.join();
}

TEST_CASE(jobs_do_not_allocate) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4, .queue_capacity = 64});
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    std::atomic<u32> ran{0};
    TaskGraph graph;
    REQUIRE(graph.init(arena, 100, 99));
    const TaskFunction count_task = [](void* context, u32) { static_cast<std::atomic<u32>*>(context)->fetch_add(1); };
    const TaskId root = graph.add_task(count_task, &ran);
    for (int i = 1; i < 100; ++i) {
        graph.add_dependency(root, graph.add_task(count_task, &ran));
    }
    graph.build();

    // That the counter works is first confirmed with a deliberate allocation.
    const u64 probe = test::heap_new_count();
    ::operator delete(::operator new(16));
    REQUIRE_EQ(test::heap_new_count() - probe, 1);

    const u64 news = test::heap_new_count();
    const u64 mallocs = test::heap_malloc_count();
    const u64 commits = platform::vm_commit_call_count();
    for (int turn = 0; turn < 100; ++turn) {
        jobs->parallel_for(1000, 3, [&ran](usize begin, usize end, u32) {
            ran.fetch_add(static_cast<u32>(end - begin));
        });
        graph.run(*jobs);
    }
    const u64 news_after = test::heap_new_count();
    const u64 mallocs_after = test::heap_malloc_count();
    REQUIRE_EQ(ran.load(), 100 * 1100);
    REQUIRE_EQ(news_after, news);
    REQUIRE_EQ(mallocs_after, mallocs);
    REQUIRE_EQ(platform::vm_commit_call_count(), commits);
}

// --- parallel_for ---

TEST_CASE(jobs_parallel_for_chunks_depend_only_on_count_and_grain) {
    struct Case {
        usize count;
        usize grain;
        usize step;
    };
    constexpr usize huge = std::numeric_limits<usize>::max();
    const Case cases[] = {{0, 1, 1},   {0, 0, 1},    {10, 0, 1},       {1, 1, 1},           {1000, 7, 7},
                          {5, 100, 5}, {64, 64, 64}, {65, 64, 64},     {10, huge, 10},      {4097, 16, 16}};
    for (const u32 workers : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers, .queue_capacity = 16});
        for (const Case& it : cases) {
            std::mutex mutex;
            std::vector<std::pair<usize, usize>> chunks;
            jobs->parallel_for(it.count, it.grain, [&](usize begin, usize end, u32 worker) {
                REQUIRE_EQ(worker, jobs->worker_index());
                const std::lock_guard<std::mutex> lock(mutex);
                chunks.emplace_back(begin, end);
            });
            std::sort(chunks.begin(), chunks.end());
            usize expected_begin = 0;
            for (const auto& [begin, end] : chunks) {
                REQUIRE_LT(begin, end);
                REQUIRE_EQ(begin, expected_begin);
                REQUIRE_EQ(end, std::min(begin + it.step, it.count));
                expected_begin = end;
            }
            REQUIRE_EQ(expected_begin, it.count);
        }
    }
}

// 4096 parts are halved 12 times and all of the halves are in the queue before the first part. If the parts were
// submitted one by one, the queue of 16 would overflow.
TEST_CASE(jobs_parallel_for_halves_the_range) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1, .queue_capacity = 16});
    i64 queued = 0;
    jobs->parallel_for(4096, 1, [&](usize begin, usize, u32) {
        if (begin == 0) {
            queued = jobs->snapshot(0).queued;
        }
    });
    REQUIRE_EQ(queued, 12);
    REQUIRE_EQ(jobs->snapshot(0).stats.executed_inline, 0);
}

TEST_CASE(jobs_nested_parallel_for) {
    constexpr usize outer = 20;
    constexpr usize middle = 15;
    constexpr usize inner = 40;
    for (const u32 workers : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers});
        JobSystem* const system = &*jobs;
        Hits hits(outer * middle * inner);
        jobs->parallel_for(outer, 1, [&](usize a, usize, u32) {
            system->parallel_for(middle, 1, [&, a](usize b, usize, u32) {
                system->parallel_for(inner, 3, [&, a, b](usize begin, usize end, u32) {
                    for (usize c = begin; c < end; ++c) {
                        hits[(a * middle + b) * inner + c].fetch_add(1, std::memory_order_relaxed);
                    }
                });
            });
        });
        require_all_once(hits);
    }
}

// --- Random mix ---

namespace {

void run_random_level(JobSystem& system, u64 seed, u32 depth);

// The children of a level run as parallel_for, single jobs or a graph, and each child opens one more level.
struct RandomLevel {
    JobSystem& system;
    u64 seed;
    u32 depth;
    Hits hits;

    void child(u32 index) {
        if (depth != 0) {
            test::Random random{seed + index};
            run_random_level(system, random.next(), depth - 1);
        }
        // At the very end: if the wait returns early the caller sees some missing.
        hits[index].fetch_add(1, std::memory_order_relaxed);
    }

    void run_graph(test::Random& random) {
        struct Node {
            RandomLevel* level;
            u32 index;
            u32 before; // no predecessor if it is itself
        };
        const u32 count = static_cast<u32>(hits.size());
        std::vector<Node> nodes(count);
        Arena arena;
        REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * kib}));
        TaskGraph graph;
        REQUIRE(graph.init(arena, count, count));
        for (u32 i = 0; i < count; ++i) {
            nodes[i] = {this, i, random.below(i + 1)};
            const TaskId task = graph.add_task(
                [](void* context, u32 worker) {
                    const Node& node = *static_cast<const Node*>(context);
                    REQUIRE_EQ(worker, node.level->system.worker_index());
                    if (node.before != node.index) {
                        REQUIRE_EQ(node.level->hits[node.before].load(std::memory_order_relaxed), 1);
                    }
                    node.level->child(node.index);
                },
                &nodes[i]);
            if (nodes[i].before != i) {
                graph.add_dependency({nodes[i].before}, task);
            }
        }
        graph.build();
        graph.run(system);
    }
};

void run_random_level(JobSystem& system, u64 seed, u32 depth) {
    test::Random random{seed};
    const u32 children = 1 + random.below(8);
    RandomLevel level{system, random.next(), depth, Hits(children)};
    switch (random.below(3)) {
    case 0:
        system.parallel_for(children, random.below(4), [&level](usize begin, usize end, u32 worker) {
            REQUIRE_EQ(worker, level.system.worker_index());
            for (usize i = begin; i < end; ++i) {
                level.child(static_cast<u32>(i));
            }
        });
        break;
    case 1: {
        JobCounter counter;
        for (u32 i = 0; i < children; ++i) {
            system.submit(&counter, [&level, i](u32 worker) {
                REQUIRE_EQ(worker, level.system.worker_index());
                level.child(i);
            });
        }
        system.wait(counter);
        break;
    }
    default:
        level.run_graph(random);
        break;
    }
    require_all_once(level.hits);
}

void run_random_mix(u32 workers) {
    constexpr u32 turns = 300 / test::slow_divisor;
    // 0: sleeps in every gap, the sleep protocol runs all the time.
    for (const u64 spin_ns : {u64{0}, u64{20'000}}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers, .queue_capacity = 8, .spin_ns = spin_ns});
        for (u32 turn = 0; turn < turns; ++turn) {
            JobSystem* const system = &*jobs;
            jobs->parallel_for(3, 1, [system, turn](usize begin, usize, u32) {
                run_random_level(*system, turn * 3 + begin, 2);
            });
            test::progress();
        }
    }
}

} // namespace

TEST_CASE(jobs_random_mix_2_workers) {
    run_random_mix(2);
}

TEST_CASE(jobs_random_mix_7_workers) {
    run_random_mix(7);
}

TEST_CASE(jobs_random_mix_32_workers) {
    run_random_mix(32);
}

TEST_CASE(jobs_random_mix_64_workers) {
    run_random_mix(64);
}

// --- Sleeping and waking ---

namespace {

// The caller waits without running jobs: the job can only run on the woken worker, a lost wake-up deadlocks.
void submit_to_sleepers(u32 workers, u32 turns) {
    test::JobScope jobs(JobSystemDesc{.worker_count = workers, .spin_ns = 0});
    test::Random random{workers};
    for (u32 turn = 0; turn < turns; ++turn) {
        if (turn % 2 == 0) {
            jobs.wait_until_others_sleep();
        } else {
            // To hit one that is about to sleep.
            relax(random.below(200));
        }
        std::atomic<bool> ran{false};
        JobCounter counter;
        jobs->submit(&counter, [&ran](u32) { ran.store(true, std::memory_order_release); });
        spin_until(ran);
        jobs->wait(counter);
        test::progress();
    }
    REQUIRE_EQ(jobs->snapshot(0).stats.stolen, 0);
    REQUIRE_EQ(jobs.total_stats().stolen, turns);
}

} // namespace

TEST_CASE(jobs_single_job_wakes_the_only_sleeper) {
    submit_to_sleepers(2, 40'000 / test::slow_divisor);
}

TEST_CASE(jobs_single_job_wakes_one_of_many_sleepers) {
    submit_to_sleepers(32, 4'000 / test::slow_divisor);
}

TEST_CASE(jobs_finished_counter_wakes_only_its_sleeping_waiter) {
    constexpr u32 turns = 4'000 / test::slow_divisor;
    test::JobScope jobs(JobSystemDesc{.worker_count = 4, .spin_ns = 0});
    test::JobScope* const scope = &jobs;
    test::Random random{1};
    for (u32 turn = 0; turn < turns; ++turn) {
        jobs.wait_until_others_sleep();
        std::atomic<bool> started{false};
        std::atomic<bool>* const flag = &started;
        const u32 delay = random.below(100);
        JobCounter counter;
        JobCounter* const own = &counter;
        jobs->submit(&counter, [scope, flag, own, delay](u32) {
            flag->store(true, std::memory_order_release);
            // This job is not the counter's last job, its end must not wake the sleeping waiter.
            scope->wait_until_others_sleep();
            (*scope)->submit(own, [](u32) {});
            // Both the idle ones and the waiter must sleep. The delay is sometimes long enough for it to really fall
            // asleep.
            scope->wait_until_others_sleep();
            relax(delay);
        });
        spin_until(started);
        jobs->wait(counter);
        test::progress();
    }
    jobs.wait_until_others_sleep();
    // Per round two from submitting, one from the end of the counter. If the idle ones were woken there would be more.
    REQUIRE_EQ(jobs.total_stats().wakes, u64{turns} * 3);
    // Per round the waiter sleeps once, the two woken workers once each.
    REQUIRE_GE(jobs.total_stats().sleeps, u64{turns} * 3);
}

namespace {

struct HandOff {
    test::JobScope* jobs = nullptr;
    JobCounter all;
    JobCounter waited; // worker 0 waits
    JobCounter blocked; // busy waits
    std::atomic<bool> blocker_started{false};
    std::atomic<bool> release_blocker{false};
    std::atomic<bool> blocker_ended{false};
    std::atomic<bool> last_started{false};
    std::atomic<bool> handed_over{false};
    std::atomic<bool> waiter_woken{false};
};

} // namespace

// Three workers: 0 sleeps waiting for the counter `waited`, one sleeps idle because its job is done, the third submits
// a job (it wakes 0 because that is the lowest number), finishes `waited` at once and returns from its own wait without
// looking for a job. If 0 returns without looking for the job it must pass the wake-up on, otherwise the job stays in
// the queue.
TEST_CASE(jobs_waiter_that_returns_passes_its_wake_on) {
    constexpr u32 turns = 4'000 / test::slow_divisor;
    test::JobScope jobs(JobSystemDesc{.worker_count = 3, .spin_ns = 0, .pin_workers = false});
    u32 woken = 0;
    for (u32 turn = 0; turn < turns; ++turn) {
        HandOff state;
        HandOff* const s = &state;
        s->jobs = &jobs;
        jobs->submit(&s->all, [s](u32 busy) {
            (*s->jobs)->submit(&s->blocked, [s](u32) {
                s->blocker_started.store(true, std::memory_order_release);
                spin_until(s->release_blocker);
                s->blocker_ended.store(true, std::memory_order_release);
            });
            // A job submitted while the other worker is busy stays here, and 0 is not looking for jobs yet.
            spin_until(s->blocker_started);
            (*s->jobs)->submit(&s->waited, [s, busy](u32 worker) {
                REQUIRE_EQ(worker, busy);
                s->last_started.store(true, std::memory_order_release);
                s->release_blocker.store(true, std::memory_order_release);
                spin_until(s->blocker_ended);
                s->jobs->wait_until_others_sleep();
                (*s->jobs)->submit(&s->all, [s](u32) { s->handed_over.store(true, std::memory_order_release); });
                s->waiter_woken.store(!s->jobs->is_asleep(0), std::memory_order_relaxed);
            });
            (*s->jobs)->wait(s->blocked);
            spin_until(s->handed_over);
        });
        spin_until(s->last_started);
        jobs->wait(s->waited);
        spin_until(s->handed_over);
        jobs->wait(s->all);
        woken += s->waiter_woken.load(std::memory_order_relaxed) ? 1 : 0;
        test::progress();
    }
    // If 0 was never woken, passing on has not been tried.
    REQUIRE_GT(woken, turns / 10);
}

// A woken waiter loses the race for the first job and meanwhile its counter finishes. It must still pass on the wake-up
// of the second job: the first job waits for the second, if the second stays in the queue the test deadlocks.
TEST_CASE(jobs_waiter_that_lost_a_race_passes_its_wake_on) {
    constexpr u32 turns = 20'000 / test::slow_divisor;
    test::JobScope jobs(JobSystemDesc{.worker_count = 4, .spin_ns = 0, .pin_workers = false});
    test::Random random{1};
    for (u32 turn = 0; turn < turns; ++turn) {
        HandOff state;
        HandOff* const s = &state;
        s->jobs = &jobs;
        std::atomic<u32> blockers{0};
        const u32 delay = random.below(200);
        jobs->submit(&s->all, [s, &blockers, delay](u32) {
            for (int i = 0; i < 2; ++i) {
                (*s->jobs)->submit(&s->blocked, [s, &blockers](u32) {
                    blockers.fetch_add(1, std::memory_order_acq_rel);
                    spin_until(s->release_blocker);
                });
            }
            spin_until(blockers, 2);
            (*s->jobs)->submit(&s->waited, [s, delay](u32) {
                s->last_started.store(true, std::memory_order_release);
                s->release_blocker.store(true, std::memory_order_release);
                s->jobs->wait_until_others_sleep();
                (*s->jobs)->submit(&s->all, [s](u32) { spin_until(s->handed_over); });
                (*s->jobs)->submit(&s->all, [s](u32) { s->handed_over.store(true, std::memory_order_release); });
                relax(delay);
            });
            (*s->jobs)->wait(s->blocked);
            spin_until(s->handed_over);
        });
        spin_until(s->last_started);
        jobs->wait(s->waited);
        spin_until(s->handed_over);
        jobs->wait(s->all);
        test::progress();
    }
}

namespace {

struct TwoSenders {
    test::JobScope* jobs = nullptr;
    JobCounter all;
    JobCounter waited; // worker 0 waits
    JobCounter done;
    std::atomic<u32> placed{0};
    std::atomic<u32> armed{0};
    std::atomic<u32> go{0};
    std::atomic<u32> met{0};
    u32 delay_first = 0;
    u32 delay_second = 0;
    u32 delay_end = 0;

    // The two submitted jobs wait for each other: neither finishes until both find a worker.
    void meet_other() {
        met.fetch_add(1, std::memory_order_acq_rel);
        await_meeting();
    }
    void await_meeting() const { pause_until(met, 2); }
    [[nodiscard]] bool idle_workers_sleep() const {
        return jobs->is_asleep(0) && jobs->is_asleep(2) && jobs->is_asleep(3);
    }

    // It differs from spin_until in not yielding: the race window is narrow, the submitters must stay close to each
    // other.
    static void pause_until(const std::atomic<u32>& value, u32 target) {
        while (value.load(std::memory_order_acquire) != target) {
            cpu_relax();
        }
    }
};

} // namespace

// Two submitters (1 and 4) submit one job each at the same time, and neither looks for jobs afterwards. 0 sleeps
// waiting for its counter, 2 and 3 sleep idle. 0, woken for the job of 4, can finish its search and return; the worker
// woken for the job of 1 can take the job of 4. Then nobody owes the job of 1, it waits in the queue while the last
// worker sleeps, and the test deadlocks.
TEST_CASE(jobs_woken_worker_that_takes_another_job_passes_its_wake_on) {
    constexpr u32 turns = 400'000 / test::slow_divisor;
    test::JobScope jobs(JobSystemDesc{.worker_count = 5, .queue_capacity = 64, .spin_ns = 0, .pin_workers = false});
    test::Random random{1};
    for (u32 turn = 0; turn < turns; ++turn) {
        TwoSenders state;
        TwoSenders* const s = &state;
        s->jobs = &jobs;
        s->delay_first = random.below(4);
        s->delay_second = random.below(300);
        s->delay_end = random.below(300);
        for (int i = 0; i < 4; ++i) {
            jobs->submit(&s->all, [s](u32 self) {
                // The four spread over four workers, the task is chosen by number.
                s->placed.fetch_add(1, std::memory_order_acq_rel);
                TwoSenders::pause_until(s->placed, 4);
                JobSystem& system = **s->jobs;
                if (self == 1) {
                    TwoSenders::pause_until(s->go, 1);
                    relax(s->delay_second);
                    system.submit(&s->all, [s](u32) { s->meet_other(); });
                    s->await_meeting();
                } else if (self == 4) {
                    // The counter's last job runs here nested, while the finished `done` is being waited for: on return
                    // no job is looked for.
                    system.submit(&s->done, [](u32) {});
                    system.submit(&s->waited, [s](u32 runner) {
                        if (runner == 4) {
                            (*s->jobs)->wait(s->done);
                            while (!s->idle_workers_sleep()) {
                                cpu_relax();
                            }
                        }
                        s->go.store(1, std::memory_order_release);
                        relax(s->delay_first);
                        (*s->jobs)->submit(&s->all, [s](u32) { s->meet_other(); });
                        relax(s->delay_end);
                    });
                    s->armed.store(1, std::memory_order_release);
                    system.wait(s->done);
                    s->await_meeting();
                }
            });
        }
        TwoSenders::pause_until(s->armed, 1);
        jobs->wait(s->waited);
        s->await_meeting();
        jobs->wait(s->all);
        jobs.wait_until_others_sleep();
        test::progress();
    }
}

// The jobs submitted one after another wait for each other and the caller does not run them: each job must wake a
// separate worker.
TEST_CASE(jobs_burst_wakes_a_worker_for_every_job) {
    constexpr u32 workers = 7;
    constexpr u32 turns = 20'000 / test::slow_divisor;
    test::JobScope jobs(JobSystemDesc{.worker_count = workers, .spin_ns = 0, .pin_workers = false});
    test::Random random{workers};
    for (u32 turn = 0; turn < turns; ++turn) {
        const u32 count = 1 + random.below(workers - 1);
        std::atomic<u32> arrived{0};
        JobCounter counter;
        for (u32 i = 0; i < count; ++i) {
            jobs->submit(&counter, [&arrived, count](u32) { meet(arrived, count); });
            relax(random.below(16));
        }
        spin_until(arrived, count);
        jobs->wait(counter);
        if (turn % 8 == 0) {
            jobs.wait_until_others_sleep();
        } else {
            relax(random.below(64));
        }
        test::progress();
    }
}

// Each part waits until all have started, so all workers are needed at the same time: any missing wake-up deadlocks.
TEST_CASE(jobs_parallel_for_wakes_a_worker_for_every_chunk) {
    for (const u32 workers : {2u, 3u, 7u, 32u}) {
        const u32 turns = (workers == 32 ? 300 : 3'000) / test::slow_divisor;
        test::JobScope jobs(JobSystemDesc{.worker_count = workers, .spin_ns = 0, .pin_workers = false});
        test::Random random{workers};
        for (u32 turn = 0; turn < turns; ++turn) {
            if (turn % 2 == 0) {
                jobs.wait_until_others_sleep();
            } else {
                relax(random.below(200));
            }
            std::atomic<u32> started{0};
            jobs->parallel_for(workers, 1, [&started, workers](usize, usize, u32) { meet(started, workers); });
            test::progress();
        }
    }
}

// Two workers submit at the same time, two workers sleep. If both pick the same sleeper one of them must wake the
// other, otherwise one of the two jobs that wait for each other stays in the queue.
TEST_CASE(jobs_two_senders_wake_two_sleepers) {
    constexpr u32 turns = 4'000 / test::slow_divisor;
    test::JobScope jobs(JobSystemDesc{.worker_count = 4, .spin_ns = 0, .pin_workers = false});
    for (u32 turn = 0; turn < turns; ++turn) {
        std::atomic<u32> senders{0};
        std::atomic<u32> arrived{0};
        JobCounter counter;
        const auto send = [&jobs, &senders, &arrived, &counter](u32 self) {
            for (u32 asleep = 0; asleep != 2;) {
                asleep = 0;
                for (u32 i = 0; i < 4; ++i) {
                    asleep += i != self && jobs.is_asleep(i) ? 1 : 0;
                }
            }
            meet(senders, 2);
            jobs->submit(&counter, [&arrived](u32) { meet(arrived, 2); });
            spin_until(arrived, 2);
        };
        jobs->submit(&counter, send);
        send(0);
        jobs->wait(counter);
        test::progress();
    }
}

// The waiter's registration must be cleared when wait returns: later another worker sleeps on the same counter, and
// that is the one to wake.
TEST_CASE(jobs_counter_is_reused_by_another_waiter) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2, .spin_ns = 0});
    JobCounter shared;
    const auto sleep_in_wait = [&jobs, &shared](u32 self) {
        std::atomic<bool> started{false};
        jobs->submit(&shared, [&jobs, &started, self](u32) {
            started.store(true, std::memory_order_release);
            while (!jobs.is_asleep(self)) {
                std::this_thread::yield();
            }
        });
        spin_until(started);
        jobs->wait(shared);
    };
    for (int turn = 0; turn < 10; ++turn) {
        sleep_in_wait(0);
        std::atomic<bool> started{false};
        JobCounter second;
        jobs->submit(&second, [sleep_in_wait, &started](u32 worker) {
            started.store(true, std::memory_order_release);
            sleep_in_wait(worker);
        });
        spin_until(started);
        jobs->wait(second);
        test::progress();
    }
}

// A single wake-up would not deadlock either: the one that wakes sees a job in the queue and passes the wake-up on. But
// the jobs would start one after another.
TEST_CASE(jobs_parallel_for_wakes_all_its_helpers_itself) {
    constexpr u32 turns = 200;
    test::JobScope jobs(JobSystemDesc{.worker_count = 8, .spin_ns = 0, .pin_workers = false});
    for (u32 turn = 0; turn < turns; ++turn) {
        jobs.wait_until_others_sleep();
        std::atomic<u32> started{0};
        jobs->parallel_for(4, 1, [&started](usize, usize, u32) { meet(started, 4); });
        test::progress();
    }
    // The caller submits two halves, [2, 4) and [1, 2), the third is submitted by whoever takes the first.
    REQUIRE_EQ(jobs->snapshot(0).stats.wakes, u64{turns} * 2);
}

// Neither the idle ones nor the waiter sleep because their spin time is not over, so nobody may make a wake call.
TEST_CASE(jobs_awake_workers_need_no_wake_call) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4, .spin_ns = 60'000'000'000});
    for (int turn = 0; turn < 200; ++turn) {
        // submit and parallel_for submit in separate ways, both are tested.
        JobCounter counter;
        jobs->submit(&counter, [](u32) {});
        jobs->wait(counter);
        jobs->parallel_for(100, 1, [](usize, usize, u32) {});
    }
    REQUIRE_EQ(jobs.total_stats().sleeps, 0);
    REQUIRE_EQ(jobs.total_stats().wakes, 0);
}

// A sleep with a timeout would hide a lost wake-up. WaitOnAddress can return without a reason, a few extra sleeps are
// allowed.
TEST_CASE(jobs_sleep_has_no_timeout) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4, .spin_ns = 0});
    jobs.wait_until_others_sleep();
    const u64 sleeps = jobs.total_stats().sleeps;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    REQUIRE_LE(jobs.total_stats().sleeps, sleeps + 3);
}

// --- Steal order ---

// Each of the other workers leaves a job in its own queue and waits, worker 0 steals all of them itself.
TEST_CASE(jobs_steal_from_the_same_group_first) {
    // Workers that fit in a single group are not split, so one more than the largest group is asked for.
    const platform::CpuTopology topology = platform::query_cpu_topology();
    u32 others = 0;
    for (u32 i = 0; i < topology.group_count; ++i) {
        others = std::max(others, topology.groups[i].core_count);
    }
    others = std::min(others, platform::max_logical_cores - 1);
    test::JobScope jobs(JobSystemDesc{.worker_count = others + 1});
    JobSystem* const system = &*jobs;
    struct Shared {
        JobCounter blockers;
        JobCounter leftovers;
        std::atomic<u32> busy{0};
        std::atomic<u32> ready{0};
        std::atomic<bool> release{false};
        u32 order[platform::max_logical_cores] = {};
        u32 taken = 0;
    } shared;
    Shared* const s = &shared;
    for (u32 i = 0; i < others; ++i) {
        jobs->submit(&s->blockers, [s, system, others](u32 owner) {
            // A job left before all are busy would be stolen by an idle worker.
            meet(s->busy, others);
            system->submit(&s->leftovers, [s, owner](u32) { s->order[s->taken++] = owner; });
            s->ready.fetch_add(1, std::memory_order_acq_rel);
            spin_until(s->release);
        });
    }
    spin_until(s->ready, others);
    jobs->wait(s->leftovers);
    s->release.store(true, std::memory_order_release);
    jobs->wait(s->blockers);
    // Those in the same group have the same mask. Once something is stolen from another group, no job may be left in
    // the same group.
    bool left_group = false;
    REQUIRE_EQ(s->taken, others);
    for (u32 i = 0; i < others; ++i) {
        const u32 owner = s->order[i];
        const bool same = jobs->worker_mask(owner) == jobs->worker_mask(0);
        REQUIRE(!(same && left_group));
        left_group = left_group || !same;
    }
}

// --- Jobs bound to a core group ---

TEST_CASE(jobs_bound_jobs_run_only_in_their_group) {
    for (const bool pin : {true, false}) {
        // All logical cores: every group has workers.
        test::JobScope jobs(JobSystemDesc{.pin_workers = pin});
        REQUIRE_EQ(jobs->group_count(), pin ? platform::query_cpu_topology().group_count : 1u);
        REQUIRE(jobs->group_worker_count(jobs->largest_group()) != 0);
        struct Shared {
            JobSystem* system;
            std::atomic<u32> ran{0};
            std::atomic<u32> strayed{0};
        } shared{.system = &*jobs};
        Shared* const s = &shared;
        constexpr u32 rounds = 2'000 / test::slow_divisor;
        for (u32 round = 0; round < rounds; ++round) {
            JobCounter counter;
            JobCounter* const own = &counter;
            for (u32 group = 0; group < jobs->group_count(); ++group) {
                // From the calling worker and from wherever an unbound job lands.
                const auto bound = [s, group](u32 worker) {
                    s->ran.fetch_add(1, std::memory_order_relaxed);
                    s->strayed.fetch_add(s->system->worker_group(worker) != group ? 1 : 0, std::memory_order_relaxed);
                };
                jobs->submit_bound(group, own, bound);
                jobs->submit(own, [s, group, own, bound](u32) { s->system->submit_bound(group, own, bound); });
            }
            jobs->wait(counter);
            test::progress();
        }
        REQUIRE_EQ(s->ran.load(), rounds * 2 * jobs->group_count());
        REQUIRE_EQ(s->strayed.load(), 0u);
    }
}

// Every submission must wake a worker of the right group by itself: the others sleep and see nothing.
TEST_CASE(jobs_bound_job_wakes_a_sleeping_group) {
    constexpr u32 turns = 2'000 / test::slow_divisor;
    test::JobScope jobs(JobSystemDesc{.spin_ns = 0});
    for (u32 turn = 0; turn < turns; ++turn) {
        const u32 group = turn % jobs->group_count();
        if (jobs->group_worker_count(group) == 1 && group == jobs->worker_group(0)) {
            continue; // only this thread could run it
        }
        jobs.wait_until_others_sleep();
        std::atomic<bool> ran{false};
        std::atomic<bool>* const flag = &ran;
        JobCounter counter;
        jobs->submit_bound(group, &counter, [flag](u32) { flag->store(true, std::memory_order_release); });
        spin_until(ran); // this thread does not help
        jobs->wait(counter);
        test::progress();
    }
}

TEST_CASE(jobs_run_on_group_calls_once_per_worker) {
    for (const u32 workers : {1u, 2u, 9u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers, .spin_ns = workers % 2 == 0 ? 0u : 20'000u});
        JobSystem* const system = &*jobs;
        for (u32 round = 0; round < 1'000 / test::slow_divisor; ++round) {
            for (u32 group = 0; group < jobs->group_count(); ++group) {
                const u32 members = jobs->group_worker_count(group);
                if (members == 0) {
                    continue;
                }
                std::atomic<u32> calls{0};
                std::atomic<u32> wrong{0};
                jobs->run_on_group(group, [&](u32 worker) {
                    calls.fetch_add(1, std::memory_order_relaxed);
                    const bool right = system->worker_group(worker) == group && system->worker_rank(worker) < members;
                    wrong.fetch_add(right ? 0 : 1, std::memory_order_relaxed);
                });
                REQUIRE_EQ(calls.load(), members);
                REQUIRE_EQ(wrong.load(), 0u);
            }
            test::progress();
        }
    }
}

TEST_CASE(jobs_group_calls_raise_the_priority) {
    const i32 usual = platform::current_thread_priority();
    REQUIRE(platform::urgent_thread_priority() > usual);
    for (const bool urgent : {true, false}) {
        const i32 inside = urgent ? platform::urgent_thread_priority() : usual;
        test::JobScope jobs(JobSystemDesc{.urgent_group_calls = urgent});
        for (u32 round = 0; round < 500 / test::slow_divisor; ++round) {
            std::atomic<u32> wrong_inside{0};
            for (u32 group = 0; group < jobs->group_count(); ++group) {
                if (jobs->group_worker_count(group) == 0) {
                    continue;
                }
                jobs->run_on_group(group, [&](u32) {
                    wrong_inside.fetch_add(platform::current_thread_priority() == inside ? 0 : 1,
                                           std::memory_order_relaxed);
                });
                REQUIRE_EQ(platform::current_thread_priority(), usual);
            }
            REQUIRE_EQ(wrong_inside.load(), 0u);

            // The next job of another kind, bound or not, must not keep it.
            std::atomic<u32> wrong_outside{0};
            std::atomic<u32>* const wrong = &wrong_outside;
            const auto check = [wrong, usual](u32) {
                wrong->fetch_add(platform::current_thread_priority() == usual ? 0 : 1, std::memory_order_relaxed);
            };
            JobCounter counter;
            for (u32 i = 0; i < 64; ++i) {
                jobs->submit_bound(jobs->largest_group(), &counter, check);
                jobs->submit(&counter, check);
            }
            jobs->wait(counter);
            jobs->parallel_for(256, 1, [&](usize, usize, u32 worker) { check(worker); });
            REQUIRE_EQ(wrong_outside.load(), 0u);
            test::progress();
        }
    }
    REQUIRE_EQ(platform::current_thread_priority(), usual);
}

// A chain that hops between the groups while the system shuts down. None may be lost.
TEST_CASE(jobs_shutdown_finishes_bound_jobs) {
    struct Chain {
        JobSystem* system;
        std::atomic<u32> ran{0};
        void hop(u32 left) {
            ran.fetch_add(1, std::memory_order_relaxed);
            if (left != 0) {
                u32 group = left % system->group_count();
                group = system->group_worker_count(group) != 0 ? group : system->largest_group();
                system->submit_bound(group, nullptr, [this, left](u32) { hop(left - 1); });
            }
        }
    };
    constexpr u32 hops = 50;
    for (const u32 workers : {1u, 2u, 9u, 32u}) {
        for (u32 turn = 0; turn < 200 / test::slow_divisor + 1; ++turn) {
            Chain chain{};
            {
                test::JobScope jobs(JobSystemDesc{.worker_count = workers});
                chain.system = &*jobs;
                Chain* const target = &chain;
                jobs->submit(nullptr, [target](u32) { target->hop(hops); });
                relax(turn * 20);
            }
            REQUIRE_EQ(chain.ran.load(), hops + 1);
            test::progress();
        }
    }
}

// --- Setup and shutdown ---

namespace {

struct JobTree {
    JobSystem* system = nullptr;
    std::atomic<u32> ran{0};

    void grow(u32 depth) {
        ran.fetch_add(1, std::memory_order_relaxed);
        if (depth == 0) {
            // A worker that waits during shutdown must not exit either.
            system->parallel_for(4, 1, [this](usize, usize, u32) { ran.fetch_add(1, std::memory_order_relaxed); });
            return;
        }
        for (int i = 0; i < 2; ++i) {
            system->submit(nullptr, [this, depth](u32) { grow(depth - 1); });
        }
    }
};

} // namespace

TEST_CASE(jobs_shutdown_finishes_jobs_that_submit_jobs) {
    constexpr u32 depth = 8;
    constexpr u32 expected = (2u << depth) - 1 + (1u << depth) * 4;
    for (const u32 workers : {1u, 2u, 7u, 32u}) {
        for (int turn = 0; turn < 20; ++turn) {
            JobTree tree;
            {
                test::JobScope jobs(JobSystemDesc{.worker_count = workers, .queue_capacity = 64});
                JobTree* const target = &tree;
                tree.system = &*jobs;
                jobs->submit(nullptr, [target](u32) { target->grow(depth); });
                // In some rounds the shutdown begins while the tree grows on other workers.
                relax(static_cast<u32>(turn) * 100);
            }
            REQUIRE_EQ(tree.ran.load(), expected);
        }
        test::progress();
    }
}

namespace {

void open_and_close(u32 workers, u32 turns, bool pin) {
    std::atomic<u32> ran{0};
    test::Random random{workers};
    for (u32 turn = 0; turn < turns; ++turn) {
        {
            test::JobScope jobs(JobSystemDesc{.worker_count = workers,
                                              .queue_capacity = 16,
                                              .spin_ns = pin ? 20'000u : 0u,
                                              .pin_workers = pin});
            // In even rounds it is shut down while the workers are still starting, in odd ones after a job whose
            // counter is not waited for.
            if (turn % 2 == 1) {
                jobs->submit(nullptr, [&ran](u32) { ran.fetch_add(1, std::memory_order_relaxed); });
                // With pinning off, the shutdown should hit a worker that has just finished its job and is about to
                // sleep.
                while (!pin && ran.load(std::memory_order_relaxed) != turn / 2 + 1) {
                    std::this_thread::yield();
                }
                relax(random.below(32));
            }
        }
        test::progress();
    }
    REQUIRE_EQ(ran.load(), turns / 2);
}

} // namespace

TEST_CASE(jobs_open_and_close_2_workers_pinned) {
    open_and_close(2, 10'000 / test::slow_divisor, true);
}

TEST_CASE(jobs_open_and_close_2_workers_unpinned) {
    open_and_close(2, 10'000 / test::slow_divisor, false);
}

TEST_CASE(jobs_open_and_close_32_workers) {
    open_and_close(32, 500 / test::slow_divisor, true);
}

TEST_CASE(jobs_pinning_can_be_switched_off) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2, .pin_workers = false});
    REQUIRE_EQ(jobs->worker_mask(0), 0);
    REQUIRE_EQ(jobs->worker_mask(1), 0);
}

TEST_CASE(jobs_workers_are_pinned_and_the_caller_is_restored) {
    const platform::CpuTopology topology = platform::query_cpu_topology();
    // Worker 0 is pinned to the first group, so the last core is chosen as the old mask.
    const u64 old_mask = topology.core_masks[topology.core_count - 1];
    std::thread([old_mask] {
        REQUIRE_NE(platform::set_current_thread_affinity(old_mask), 0);
        {
            test::JobScope jobs(JobSystemDesc{});
            JobSystem* const system = &*jobs;
            JobCounter counter;
            for (int i = 0; i < 1000; ++i) {
                jobs->submit(&counter, [system](u32 worker) {
                    // Setting the same mask again changes nothing, it returns the previous mask.
                    const u64 mask = system->worker_mask(worker);
                    REQUIRE_EQ(platform::set_current_thread_affinity(mask), mask);
                });
            }
            jobs->wait(counter);
            REQUIRE_EQ(platform::set_current_thread_affinity(jobs->worker_mask(0)), jobs->worker_mask(0));
        }
        REQUIRE_EQ(platform::set_current_thread_affinity(old_mask), old_mask);
    }).join();
}

TEST_CASE(jobs_default_worker_count_follows_the_process) {
    test::JobScope jobs(JobSystemDesc{});
    REQUIRE_EQ(jobs->worker_count(), platform::query_cpu_topology().logical_count);
}

// --- Placement ---

namespace {

struct GroupShape {
    u32 cores;
    u64 l3_bytes;
};

// Each core has two logical cores, their bits are side by side.
platform::CpuTopology make_topology(std::initializer_list<GroupShape> shapes) {
    platform::CpuTopology topology{};
    for (const GroupShape& shape : shapes) {
        platform::CacheGroup group{0, shape.l3_bytes, topology.core_count, shape.cores};
        for (u32 i = 0; i < shape.cores; ++i) {
            const u64 core = u64{3} << (topology.core_count * 2);
            topology.core_masks[topology.core_count++] = core;
            group.logical_mask |= core;
        }
        topology.groups[topology.group_count++] = group;
        topology.process_mask |= group.logical_mask;
    }
    topology.logical_count = topology.core_count * 2;
    return topology;
}

u32 count_in_group(const std::vector<WorkerPlacement>& placements, u32 group) {
    u32 count = 0;
    for (const WorkerPlacement& placement : placements) {
        count += placement.group == group ? 1u : 0u;
    }
    return count;
}

std::vector<WorkerPlacement> place(const platform::CpuTopology& topology, u32 worker_count) {
    std::vector<WorkerPlacement> placements(worker_count);
    place_workers(topology, worker_count, placements.data());
    return placements;
}

void require_all_in(const std::vector<WorkerPlacement>& placements, u32 group, u64 mask) {
    for (const WorkerPlacement& placement : placements) {
        REQUIRE_EQ(placement.group, group);
        REQUIRE_EQ(placement.mask, mask);
    }
}

} // namespace

TEST_CASE(jobs_placement_with_a_single_group) {
    const platform::CpuTopology topology = make_topology({{8, 32 * mib}});
    require_all_in(place(topology, 1), 0, 0x5555);
    require_all_in(place(topology, 8), 0, 0x5555);
    // When they do not fit on the physical cores all logical cores of the group are opened.
    require_all_in(place(topology, 9), 0, 0xFFFF);
}

TEST_CASE(jobs_placement_keeps_workers_in_the_first_of_two_equal_groups) {
    const platform::CpuTopology topology = make_topology({{8, 32 * mib}, {8, 32 * mib}});
    require_all_in(place(topology, 1), 0, 0x5555);
    require_all_in(place(topology, 8), 0, 0x5555);
    // One more goes to the second group, the first does not open its second threads yet.
    const std::vector<WorkerPlacement> placements = place(topology, 9);
    for (u32 i = 0; i < 9; ++i) {
        REQUIRE_EQ(placements[i].group, i / 8);
        REQUIRE_EQ(placements[i].mask, i < 8 ? 0x5555u : 0x55550000u);
    }
}

TEST_CASE(jobs_placement_prefers_the_largest_l3) {
    const platform::CpuTopology topology = make_topology({{8, 32 * mib}, {8, 96 * mib}});
    require_all_in(place(topology, 1), 1, 0x55550000);
    require_all_in(place(topology, 8), 1, 0x55550000);
    REQUIRE_EQ(count_in_group(place(topology, 9), 0), 1);
    REQUIRE_EQ(place(topology, 9)[0].group, 1u);
}

TEST_CASE(jobs_placement_uses_the_group_that_fits) {
    // The group with the larger L3 is small: a count that does not fit it but fits the other is not split.
    const platform::CpuTopology topology = make_topology({{4, 96 * mib}, {8, 32 * mib}});
    require_all_in(place(topology, 4), 0, 0x55);
    require_all_in(place(topology, 5), 1, 0x555500);
    require_all_in(place(topology, 8), 1, 0x555500);
    REQUIRE_EQ(count_in_group(place(topology, 9), 0), 4);
}

TEST_CASE(jobs_placement_uses_one_thread_per_core_until_the_group_is_full) {
    const platform::CpuTopology topology = make_topology({{8, 32 * mib}, {8, 32 * mib}});
    std::vector<WorkerPlacement> placements = place(topology, 16);
    for (u32 i = 0; i < 16; ++i) {
        REQUIRE_EQ(placements[i].group, i / 8);
        REQUIRE_EQ(placements[i].mask, i < 8 ? 0x5555u : 0x55550000u);
    }
    // Worker 17 overflows the first group, the second stays as it is.
    placements = place(topology, 17);
    REQUIRE_EQ(placements[0].mask, 0xFFFFu);
    REQUIRE_EQ(placements[8].mask, 0x55550000u);
    REQUIRE_EQ(placements[16].group, 0u);
    REQUIRE_EQ(count_in_group(place(topology, 20), 0), 12);
    placements = place(topology, 32);
    REQUIRE_EQ(count_in_group(placements, 0), 16);
    REQUIRE_EQ(placements[31].mask, 0xFFFF0000u);
}

TEST_CASE(jobs_placement_skips_full_groups_and_allows_more_workers_than_cores) {
    const platform::CpuTopology topology = make_topology({{1, 32 * mib}, {3, 32 * mib}});
    const std::vector<WorkerPlacement> placements = place(topology, 8);
    REQUIRE_EQ(count_in_group(placements, 0), 2);
    REQUIRE_EQ(count_in_group(placements, 1), 6);
    REQUIRE_EQ(count_in_group(place(topology, 16), 0), 4);
    REQUIRE_EQ(count_in_group(place(topology, 16), 1), 12);
}

// --- Cases expected to end the process ---

namespace {

// Gives call a running system in which the calling thread has no worker.
template <class Call>
void call_from_outside(const Call& call) {
    JobSystem system;
    std::atomic<bool> ready{false};
    std::atomic<bool> stop{false};
    std::thread owner([&] {
        system.init(JobSystemDesc{.worker_count = 1});
        ready.store(true, std::memory_order_release);
        spin_until(stop);
        system.shutdown();
    });
    spin_until(ready);
    call(system);
    stop.store(true, std::memory_order_release);
    owner.join();
}

} // namespace

CHILD_CASE(child_submit_from_outside) {
    call_from_outside([](JobSystem& system) { system.submit(nullptr, [](u32) {}); });
}

CHILD_CASE(child_wait_from_outside) {
    call_from_outside([](JobSystem& system) {
        JobCounter counter;
        system.wait(counter);
    });
}

CHILD_CASE(child_parallel_for_from_outside) {
    call_from_outside([](JobSystem& system) { system.parallel_for(0, 1, [](usize, usize, u32) {}); });
}

CHILD_CASE(child_graph_from_outside) {
    call_from_outside([](JobSystem& system) {
        Arena arena;
        REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
        TaskGraph graph;
        REQUIRE(graph.init(arena, 1, 0));
        graph.build();
        graph.run(system);
    });
}

CHILD_CASE(child_submit_from_another_system) {
    call_from_outside([](JobSystem& system) {
        JobSystem own;
        own.init(JobSystemDesc{.worker_count = 1});
        system.submit(nullptr, [](u32) {});
    });
}

TEST_CASE(jobs_calls_from_other_threads_stop_the_process) {
    for (const char* const name :
         {"child_submit_from_outside", "child_wait_from_outside", "child_parallel_for_from_outside",
          "child_graph_from_outside", "child_submit_from_another_system"}) {
        test::require_child_stops(name, "not a worker of this job system");
    }
}

CHILD_CASE(child_thread_joins_two_systems) {
    JobSystem first;
    JobSystem second;
    first.init(JobSystemDesc{.worker_count = 1});
    second.init(JobSystemDesc{.worker_count = 1});
}

TEST_CASE(jobs_thread_cannot_join_two_systems) {
    test::require_child_stops("child_thread_joins_two_systems", "already a worker of a job system");
}

CHILD_CASE(child_shutdown_from_worker_1) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    std::atomic<bool> started{false};
    jobs->submit(nullptr, [&jobs, &started](u32) {
        started.store(true, std::memory_order_release);
        jobs->shutdown();
    });
    spin_until(started);
}

CHILD_CASE(child_init_twice) {
    JobSystem system;
    system.init(JobSystemDesc{.worker_count = 1});
    system.init(JobSystemDesc{.worker_count = 1});
}

CHILD_CASE(child_queue_capacity_24) {
    JobSystem system;
    system.init(JobSystemDesc{.worker_count = 1, .queue_capacity = 24});
}

CHILD_CASE(child_65_workers) {
    JobSystem system;
    system.init(JobSystemDesc{.worker_count = 65, .queue_capacity = 16});
}

// The counter's only job never finishes, worker 0 and another job both wait for it.
CHILD_CASE(child_two_workers_wait_on_one_counter) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 3, .spin_ns = 0});
    std::atomic<bool> blocked{false};
    std::atomic<bool> waiting{false};
    JobCounter counter;
    jobs->submit(&counter, [&blocked](u32) {
        blocked.store(true, std::memory_order_release);
        for (;;) {
            std::this_thread::yield();
        }
    });
    spin_until(blocked);
    jobs->submit(nullptr, [&jobs, &waiting, &counter](u32) {
        waiting.store(true, std::memory_order_release);
        jobs->wait(counter);
    });
    spin_until(waiting);
    jobs->wait(counter);
}

TEST_CASE(jobs_wrong_use_stops_the_process) {
    test::require_child_stops("child_shutdown_from_worker_1", "shutdown called from worker 1");
    test::require_child_stops("child_init_twice", "already running");
    test::require_child_stops("child_queue_capacity_24", "not a power of two");
    test::require_child_stops("child_65_workers", "limit is 64");
    test::require_child_stops("child_two_workers_wait_on_one_counter", "wait on the same counter");
}

#if defined(WIMBLE_ASSERTS)

// Single worker: the inner job waits for the outer one suspended below it.
CHILD_CASE(child_job_waits_for_a_job_below_it) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    JobSystem* const system = &*jobs;
    JobCounter outer;
    JobCounter* const waited = &outer;
    jobs->submit(&outer, [system, waited](u32) {
        JobCounter inner;
        system->submit(&inner, [system, waited](u32) { system->wait(*waited); });
        system->wait(inner);
    });
    jobs->wait(outer);
}

// The same with jobs that run inside submit because the queue is full.
CHILD_CASE(child_inline_job_waits_for_a_job_below_it) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1, .queue_capacity = 1});
    JobSystem* const system = &*jobs;
    JobCounter filler;
    JobCounter outer;
    JobCounter* const waited = &outer;
    jobs->submit(&filler, [](u32) {});
    jobs->submit(&outer, [system, waited](u32) {
        JobCounter inner;
        system->submit(&inner, [system, waited](u32) { system->wait(*waited); });
        system->wait(inner);
    });
    jobs->wait(outer);
    jobs->wait(filler);
}

TEST_CASE(jobs_waiting_for_a_job_below_on_the_same_stack_is_caught) {
    test::require_child_stops("child_job_waits_for_a_job_below_it", "below it on the same stack");
    test::require_child_stops("child_inline_job_waits_for_a_job_below_it", "below it on the same stack");
}

#endif

CHILD_CASE(child_stalls_with_a_job_system) {
    test::set_watchdog_limit(500'000'000);
    test::JobScope jobs(JobSystemDesc{.worker_count = 3, .pin_workers = false});
    jobs.wait_until_others_sleep();
    std::this_thread::sleep_for(std::chrono::seconds(20));
}

TEST_CASE(jobs_watchdog_prints_every_worker) {
    const test::ChildResult result = test::run_child("child_stalls_with_a_job_system");
    REQUIRE_EQ(result.exit_code, 3);
    REQUIRE(result.error.find("watchdog: no progress") != std::string::npos);
    REQUIRE(result.error.find("job system: workers=3") != std::string::npos);
    REQUIRE(result.error.find("worker 0: awake queued=0") != std::string::npos);
    REQUIRE(result.error.find("worker 2: sleeping queued=0") != std::string::npos);
}
