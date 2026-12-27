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

void relax(u32 count) {
    for (u32 i = 0; i < count; ++i) {
        cpu_relax();
    }
}

} // namespace

// --- Gönderme ve bekleme ---

TEST_CASE(jobs_every_job_runs_once) {
    constexpr u32 job_count = 10'000; // kuyruktan büyük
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
        // Biten sayaç yeniden kullanılabilir.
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
        // Her sistem yalnızca kendi işlerini çalıştırmış olmalı. İlk parçalar doğrudan çağrılır, iş değildir.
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

    // Sayacın çalıştığı önce bilerek yapılan bir ayırmayla doğrulanır.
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
                REQUIRE_EQ(begin, expected_begin);
                REQUIRE_EQ(end, std::min(begin + it.step, it.count));
                expected_begin = end;
            }
            REQUIRE_EQ(expected_begin, it.count);
        }
    }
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

// --- Rastgele karışım ---

namespace {

void run_random_level(JobSystem& system, u64 seed, u32 depth);

// Bir düzeyin çocukları parallel_for, tek tek işler ya da graf olarak çalışır, her çocuk bir alt düzey açar.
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
        // En sonda: bekleme erken dönerse çağıran eksik görür.
        hits[index].fetch_add(1, std::memory_order_relaxed);
    }

    void run_graph(test::Random& random) {
        struct Node {
            RandomLevel* level;
            u32 index;
            u32 before; // kendisiyse öncülü yok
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
                [](void* context, u32) {
                    const Node& node = *static_cast<const Node*>(context);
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
        system.parallel_for(children, random.below(4), [&level](usize begin, usize end, u32) {
            for (usize i = begin; i < end; ++i) {
                level.child(static_cast<u32>(i));
            }
        });
        break;
    case 1: {
        JobCounter counter;
        for (u32 i = 0; i < children; ++i) {
            system.submit(&counter, [&level, i](u32) { level.child(i); });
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
    // 0: her boşlukta uyunur, uyuma protokolü sürekli çalışır.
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

// --- Uyuma ve uyandırma ---

namespace {

// Çağıran iş çalıştırmadan bekler: iş ancak uyandırılan worker'da çalışabilir, kayıp uyandırma kilitlenir.
void submit_to_sleepers(u32 workers, u32 turns) {
    test::JobScope jobs(JobSystemDesc{.worker_count = workers, .spin_ns = 0});
    test::Random random{workers};
    for (u32 turn = 0; turn < turns; ++turn) {
        if (turn % 2 == 0) {
            jobs.wait_until_others_sleep();
        } else {
            // Uyumak üzere olana denk getirmek için.
            relax(random.below(200));
        }
        std::atomic<bool> ran{false};
        JobCounter counter;
        jobs->submit(&counter, [&ran](u32) { ran.store(true, std::memory_order_release); });
        spin_until(ran);
        jobs->wait(counter);
        if (turn % 256 == 0) {
            test::progress();
        }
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
        jobs->submit(&counter, [scope, flag, delay](u32) {
            flag->store(true, std::memory_order_release);
            // Boştakiler de bekleyen de uyusun. Gecikme, bazen gerçekten uyumasına yetecek kadar uzundur.
            scope->wait_until_others_sleep();
            relax(delay);
        });
        spin_until(started);
        jobs->wait(counter);
        if (turn % 256 == 0) {
            test::progress();
        }
    }
    jobs.wait_until_others_sleep();
    // Tur başına biri göndermeden, biri sayacın bitişinden. Boştakiler uyandırılsaydı daha çok olurdu.
    REQUIRE_EQ(jobs.total_stats().wakes, u64{turns} * 2);
}

namespace {

struct HandOff {
    test::JobScope* jobs = nullptr;
    JobCounter all;
    JobCounter waited; // 0. worker bekler
    JobCounter blocked; // busy bekler
    std::atomic<bool> blocker_started{false};
    std::atomic<bool> release_blocker{false};
    std::atomic<bool> blocker_ended{false};
    std::atomic<bool> last_started{false};
    std::atomic<bool> handed_over{false};
};

} // namespace

// Üç worker: 0 `waited` sayacını bekleyerek uyur, biri işi bittiği için boşta uyur, üçüncüsü bir iş gönderir (en küçük
// numara olduğu için 0'ı uyandırır), hemen `waited`'ı bitirir ve kendi beklemesinden aramadan döner. 0 işi aramadan
// dönerse uyandırmayı devretmek zorundadır, yoksa iş kuyrukta kalır.
TEST_CASE(jobs_waiter_that_returns_passes_its_wake_on) {
    constexpr u32 turns = 4'000 / test::slow_divisor;
    test::JobScope jobs(JobSystemDesc{.worker_count = 3, .spin_ns = 0, .pin_workers = false});
    for (u32 turn = 0; turn < turns; ++turn) {
        HandOff state;
        HandOff* const s = &state;
        s->jobs = &jobs;
        jobs->submit(&s->blocked, [s](u32) {
            s->blocker_started.store(true, std::memory_order_release);
            spin_until(s->release_blocker);
            s->blocker_ended.store(true, std::memory_order_release);
        });
        jobs->submit(&s->all, [s](u32 busy) {
            // Diğer worker doluyken gönderilen iş burada kalır, 0 ise henüz iş aramıyor.
            spin_until(s->blocker_started);
            (*s->jobs)->submit(&s->waited, [s, busy](u32 worker) {
                REQUIRE_EQ(worker, busy);
                s->last_started.store(true, std::memory_order_release);
                s->release_blocker.store(true, std::memory_order_release);
                spin_until(s->blocker_ended);
                s->jobs->wait_until_others_sleep();
                (*s->jobs)->submit(&s->all, [s](u32) { s->handed_over.store(true, std::memory_order_release); });
            });
            (*s->jobs)->wait(s->blocked);
            spin_until(s->handed_over);
        });
        spin_until(s->last_started);
        jobs->wait(s->waited);
        spin_until(s->handed_over);
        jobs->wait(s->all);
        if (turn % 256 == 0) {
            test::progress();
        }
    }
}

// --- Kurulum ve kapanış ---

namespace {

struct JobTree {
    JobSystem* system = nullptr;
    std::atomic<u32> ran{0};

    void grow(u32 depth) {
        ran.fetch_add(1, std::memory_order_relaxed);
        if (depth == 0) {
            // Kapanış sırasında bekleyen worker da çıkmamalı.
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
                // Bazı turlarda ağaç başka worker'larda büyürken kapanış başlar.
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
    for (u32 turn = 0; turn < turns; ++turn) {
        {
            test::JobScope jobs(JobSystemDesc{.worker_count = workers, .queue_capacity = 16, .pin_workers = pin});
            // Tek turlarda beklemeden kapatılır, çiftlerde worker'lar daha başlarken.
            if (turn % 2 == 1) {
                jobs->submit(nullptr, [&ran](u32) { ran.fetch_add(1, std::memory_order_relaxed); });
            }
        }
        if (turn % 64 == 0) {
            test::progress();
        }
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

TEST_CASE(jobs_workers_are_pinned_and_the_caller_is_restored) {
    const platform::CpuTopology topology = platform::query_cpu_topology();
    // 0. worker ilk gruba bağlanır, bu yüzden eski maske olarak son çekirdek seçilir.
    const u64 old_mask = topology.core_masks[topology.core_count - 1];
    std::thread([old_mask] {
        REQUIRE_NE(platform::set_current_thread_affinity(old_mask), 0);
        {
            test::JobScope jobs(JobSystemDesc{});
            JobSystem* const system = &*jobs;
            JobCounter counter;
            for (int i = 0; i < 1000; ++i) {
                jobs->submit(&counter, [system](u32 worker) {
                    // Aynı maskeyi yeniden vermek bir şeyi değiştirmez, önceki maskeyi döndürür.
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

// --- Yerleşim ---

namespace {

// Her çekirdeğin iki mantıksal çekirdeği var, bitleri yan yana.
platform::CpuTopology make_topology(std::initializer_list<u32> cores_per_group) {
    platform::CpuTopology topology{};
    for (const u32 cores : cores_per_group) {
        platform::CacheGroup group{0, 0, topology.core_count, cores};
        for (u32 i = 0; i < cores; ++i) {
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

} // namespace

TEST_CASE(jobs_placement_uses_one_thread_per_core_until_the_group_is_full) {
    const platform::CpuTopology topology = make_topology({8, 8});
    std::vector<WorkerPlacement> placements = place(topology, 16);
    for (u32 i = 0; i < 16; ++i) {
        REQUIRE_EQ(placements[i].group, i % 2);
        REQUIRE_EQ(placements[i].mask, i % 2 == 0 ? 0x5555u : 0x55550000u);
    }
    // 17. worker ilk grubu taşırır, ikincisi olduğu gibi kalır.
    placements = place(topology, 17);
    REQUIRE_EQ(placements[0].mask, 0xFFFFu);
    REQUIRE_EQ(placements[1].mask, 0x55550000u);
    placements = place(topology, 32);
    REQUIRE_EQ(count_in_group(placements, 0), 16);
    REQUIRE_EQ(placements[31].mask, 0xFFFF0000u);
}

TEST_CASE(jobs_placement_skips_full_groups_and_allows_more_workers_than_cores) {
    const platform::CpuTopology topology = make_topology({1, 3});
    const std::vector<WorkerPlacement> placements = place(topology, 8);
    REQUIRE_EQ(count_in_group(placements, 0), 2);
    REQUIRE_EQ(count_in_group(placements, 1), 6);
    REQUIRE_EQ(count_in_group(place(topology, 16), 0), 4);
    REQUIRE_EQ(count_in_group(place(topology, 16), 1), 12);
}

// --- Süreci kapatması beklenen durumlar ---

namespace {

// call'a, çağıran thread'in worker'ı olmadığı çalışan bir sistem verir.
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

void require_child_check(const char* name, const char* message) {
    const test::ChildResult result = test::run_child(name);
    REQUIRE_EQ(result.exit_code, 3);
    REQUIRE(result.error.find(message) != std::string::npos);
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
        require_child_check(name, "not a worker of this job system");
    }
}

CHILD_CASE(child_thread_joins_two_systems) {
    JobSystem first;
    JobSystem second;
    first.init(JobSystemDesc{.worker_count = 1});
    second.init(JobSystemDesc{.worker_count = 1});
}

TEST_CASE(jobs_thread_cannot_join_two_systems) {
    require_child_check("child_thread_joins_two_systems", "already a worker of a job system");
}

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
