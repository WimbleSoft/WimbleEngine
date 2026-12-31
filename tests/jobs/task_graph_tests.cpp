#include "jobs/random.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/jobs/job_system.h"
#include "wimble/jobs/task_graph.h"
#include "wimble/memory/arena.h"

#include <atomic>
#include <numeric>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace wimble;

namespace {

// A random directed acyclic graph. The nodes keep their run counts in fields that are not atomic on purpose:
// if the graph does not make visible what the predecessors wrote, the check fails.
class RandomGraph {
public:
    RandomGraph(u64 seed, u32 task_count) : nodes_(task_count) {
        REQUIRE(arena_.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
        test::Random random{seed};

        // The order of adding must not be the topological order.
        std::vector<u32> order(task_count);
        std::iota(order.begin(), order.end(), 0u);
        for (u32 i = task_count; i > 1; --i) {
            std::swap(order[i - 1], order[random.below(i)]);
        }

        const u32 dependency_count = task_count * 2;
        REQUIRE(graph_.init(arena_, task_count, dependency_count));
        std::vector<TaskId> tasks;
        for (Node& node : nodes_) {
            tasks.push_back(graph_.add_task(run_node, &node));
        }
        for (u32 i = 0; i < dependency_count; ++i) {
            // The same link can also come twice.
            const u32 after = 1 + random.below(task_count - 1);
            const u32 before = random.below(after);
            graph_.add_dependency(tasks[order[before]], tasks[order[after]]);
            nodes_[order[after]].before.push_back(&nodes_[order[before]]);
        }
        graph_.build();
    }

    void run(JobSystem& system) { graph_.run(system); }

    void require_runs(u32 runs) const {
        for (const Node& node : nodes_) {
            REQUIRE_EQ(node.runs, runs);
        }
    }

private:
    struct Node {
        std::vector<const Node*> before;
        u32 runs = 0;
    };

    static void run_node(void* context, u32) {
        Node& node = *static_cast<Node*>(context);
        for (const Node* const before : node.before) {
            REQUIRE_EQ(before->runs, node.runs + 1);
        }
        ++node.runs;
    }

    std::vector<Node> nodes_;
    Arena arena_;
    TaskGraph graph_;
};

void count_run(void* context, u32) {
    static_cast<std::atomic<u32>*>(context)->fetch_add(1, std::memory_order_relaxed);
}

} // namespace

TEST_CASE(task_graph_random_graphs_keep_the_order) {
    constexpr u32 graphs = 200 / test::slow_divisor;
    for (const u32 workers : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers, .queue_capacity = 8});
        for (u32 seed = 0; seed < graphs; ++seed) {
            RandomGraph graph(seed, 2 + seed % 150);
            graph.run(*jobs);
            graph.run(*jobs);
            graph.require_runs(2);
        }
        test::progress();
    }
}

TEST_CASE(task_graph_runs_10000_times) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    RandomGraph graph(1, 24);
    for (u32 turn = 1; turn <= 10'000; ++turn) {
        graph.run(*jobs);
        if (turn % 256 == 0) {
            graph.require_runs(turn);
            test::progress();
        }
    }
    graph.require_runs(10'000);
}

TEST_CASE(task_graph_different_graphs_run_from_jobs) {
    constexpr u32 graph_count = 12;
    constexpr u32 turns = 200 / test::slow_divisor;
    test::JobScope jobs(JobSystemDesc{.worker_count = 7, .queue_capacity = 16});
    std::vector<RandomGraph*> graphs;
    for (u32 i = 0; i < graph_count; ++i) {
        graphs.push_back(new RandomGraph(i, 20 + i));
    }
    JobSystem* const system = &*jobs;
    jobs->parallel_for(graph_count, 1, [system, &graphs](usize begin, usize, u32) {
        for (u32 turn = 0; turn < turns; ++turn) {
            graphs[begin]->run(*system);
        }
    });
    for (RandomGraph* const graph : graphs) {
        graph->require_runs(turns);
        delete graph;
    }
}

namespace {

struct ChainNode {
    u32* next;
    u32 expected;
};

void run_chain_node(void* context, u32) {
    const ChainNode& node = *static_cast<const ChainNode*>(context);
    REQUIRE_EQ(*node.next, node.expected);
    ++*node.next;
}

} // namespace

// If it ran recursively it would overflow the 1 MB stack of worker 0.
TEST_CASE(task_graph_long_chain_with_a_full_queue) {
    constexpr u32 length = 10'000;
    test::JobScope jobs(JobSystemDesc{.worker_count = 1, .queue_capacity = 2});
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 8 * mib}));
    TaskGraph graph;
    // Each link has two leaves besides the next one in the chain: when the queue is full all of them go on the list.
    REQUIRE(graph.init(arena, length * 3, length * 3));
    u32 next = 0;
    std::atomic<u32> leaves{0};
    std::vector<ChainNode> nodes(length);
    TaskId previous{};
    for (u32 i = 0; i < length; ++i) {
        nodes[i] = {&next, i};
        const TaskId link = graph.add_task(run_chain_node, &nodes[i]);
        if (i != 0) {
            graph.add_dependency(previous, link);
        }
        graph.add_dependency(link, graph.add_task(count_run, &leaves));
        graph.add_dependency(link, graph.add_task(count_run, &leaves));
        previous = link;
    }
    graph.build();

    // The queue stays full throughout the graph: a single worker can take these jobs only in the wait at the end.
    JobCounter filler;
    bool filler_ran = false;
    while (jobs->try_submit(&filler, [&filler_ran](u32) { filler_ran = true; })) {
    }
    graph.run(*jobs);
    REQUIRE_EQ(next, length);
    REQUIRE_EQ(leaves.load(), length * 2);
    REQUIRE(!filler_ran);
    jobs->wait(filler);
    REQUIRE(filler_ran);
}

namespace {

struct SumTask {
    JobSystem* system;
    const u64* input;
    std::atomic<u64> sum{0};
};

} // namespace

TEST_CASE(task_graph_tasks_can_use_parallel_for) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 7});
    std::vector<u64> values(10'000);
    struct Fill {
        JobSystem* system;
        std::vector<u64>* values;
    } fill{&*jobs, &values};
    SumTask sums[4];

    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    TaskGraph graph;
    REQUIRE(graph.init(arena, 5, 4));
    const TaskId first = graph.add_task(
        [](void* context, u32) {
            const Fill& task = *static_cast<const Fill*>(context);
            u64* const out = task.values->data();
            task.system->parallel_for(task.values->size(), 64, [out](usize begin, usize end, u32) {
                for (usize i = begin; i < end; ++i) {
                    ++out[i];
                }
            });
        },
        &fill);
    for (SumTask& sum : sums) {
        sum.system = &*jobs;
        sum.input = values.data();
        const TaskId task = graph.add_task(
            [](void* context, u32) {
                SumTask* const self = static_cast<SumTask*>(context);
                self->sum.store(0, std::memory_order_relaxed);
                self->system->parallel_for(10'000, 64, [self](usize begin, usize end, u32) {
                    u64 part = 0;
                    for (usize i = begin; i < end; ++i) {
                        part += self->input[i];
                    }
                    self->sum.fetch_add(part, std::memory_order_relaxed);
                });
            },
            &sum);
        graph.add_dependency(first, task);
    }
    graph.build();
    for (u64 turn = 1; turn <= 500; ++turn) {
        graph.run(*jobs);
        for (const SumTask& sum : sums) {
            REQUIRE_EQ(sum.sum.load(), turn * 10'000);
        }
    }
}

// Three roots wait for each other: it does not finish if the graph does not run nodes at the same time.
TEST_CASE(task_graph_independent_tasks_run_at_the_same_time) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 3});
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    std::atomic<u32> arrived{0};
    TaskGraph graph;
    REQUIRE(graph.init(arena, 3, 0));
    for (int i = 0; i < 3; ++i) {
        graph.add_task(
            [](void* context, u32) {
                std::atomic<u32>& count = *static_cast<std::atomic<u32>*>(context);
                count.fetch_add(1, std::memory_order_acq_rel);
                while (count.load(std::memory_order_acquire) != 3) {
                    std::this_thread::yield();
                }
            },
            &arrived);
    }
    graph.build();
    for (int turn = 0; turn < 100; ++turn) {
        arrived.store(0, std::memory_order_relaxed);
        graph.run(*jobs);
    }
}

TEST_CASE(task_graph_empty_graph_returns) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    TaskGraph graph;
    REQUIRE(graph.init(arena, 0, 0));
    graph.build();
    graph.run(*jobs);
    graph.run(*jobs);
    REQUIRE_EQ(jobs.total_stats().executed, 0);
}

TEST_CASE(task_graph_init_fails_when_the_arena_is_full) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * kib}));
    TaskGraph graph;
    REQUIRE(!graph.init(arena, 100'000, 1));
    REQUIRE(graph.init(arena, 10, 10));
}

// --- Cases expected to end the process ---

CHILD_CASE(child_graph_with_a_cycle) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    std::atomic<u32> runs{0};
    TaskGraph graph;
    REQUIRE(graph.init(arena, 4, 4));
    const TaskId root = graph.add_task(count_run, &runs);
    const TaskId a = graph.add_task(count_run, &runs);
    const TaskId b = graph.add_task(count_run, &runs);
    const TaskId c = graph.add_task(count_run, &runs);
    graph.add_dependency(root, a);
    graph.add_dependency(a, b);
    graph.add_dependency(b, c);
    graph.add_dependency(c, a);
    graph.build();
}

TEST_CASE(task_graph_cycle_is_caught_in_build) {
    const test::ChildResult result = test::run_child("child_graph_with_a_cycle");
    REQUIRE_EQ(result.exit_code, 3);
    REQUIRE(result.error.find("has a cycle: 3 of 4 tasks") != std::string::npos);
}

namespace {

struct Reentry {
    JobSystem* system;
    TaskGraph* graph;
};

} // namespace

CHILD_CASE(child_graph_runs_itself) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    TaskGraph graph;
    REQUIRE(graph.init(arena, 1, 0));
    Reentry reentry{&*jobs, &graph};
    graph.add_task(
        [](void* context, u32) {
            const Reentry& task = *static_cast<const Reentry*>(context);
            task.graph->run(*task.system);
        },
        &reentry);
    graph.build();
    graph.run(*jobs);
}

TEST_CASE(task_graph_cannot_run_twice_at_once) {
    const test::ChildResult result = test::run_child("child_graph_runs_itself");
    REQUIRE_EQ(result.exit_code, 3);
    REQUIRE(result.error.find("already running") != std::string::npos);
}

// The second run starts while the first is in the wait at the end and not while it submits the roots: the graph must
// count as busy then too.
CHILD_CASE(child_graph_runs_itself_during_the_wait) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    TaskGraph graph;
    REQUIRE(graph.init(arena, 2, 0));
    Reentry reentry{&*jobs, &graph};
    std::atomic<u32> runs{0};
    graph.add_task(count_run, &runs);
    graph.add_task(
        [](void* context, u32) {
            const Reentry& task = *static_cast<const Reentry*>(context);
            task.graph->run(*task.system);
        },
        &reentry);
    graph.build();
    graph.run(*jobs);
}

namespace {

// Gives use a graph with room for two nodes and one link, with the first node added.
template <class Use>
void misuse_graph(const Use& use) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    std::atomic<u32> runs{0};
    TaskGraph graph;
    REQUIRE(graph.init(arena, 2, 1));
    const TaskId a = graph.add_task(count_run, &runs);
    use(graph, a, runs, arena);
}

} // namespace

CHILD_CASE(child_graph_too_many_tasks) {
    misuse_graph([](TaskGraph& graph, TaskId, std::atomic<u32>& runs, Arena&) {
        graph.add_task(count_run, &runs);
        graph.add_task(count_run, &runs);
    });
}

CHILD_CASE(child_graph_too_many_dependencies) {
    misuse_graph([](TaskGraph& graph, TaskId a, std::atomic<u32>& runs, Arena&) {
        const TaskId b = graph.add_task(count_run, &runs);
        graph.add_dependency(a, b);
        graph.add_dependency(a, b);
    });
}

CHILD_CASE(child_graph_run_without_build) {
    misuse_graph([](TaskGraph& graph, TaskId, std::atomic<u32>&, Arena&) {
        test::JobScope jobs(JobSystemDesc{.worker_count = 1});
        graph.run(*jobs);
    });
}

CHILD_CASE(child_graph_init_twice) {
    misuse_graph([](TaskGraph& graph, TaskId, std::atomic<u32>&, Arena& arena) { REQUIRE(graph.init(arena, 1, 1)); });
}

CHILD_CASE(child_graph_task_after_build) {
    misuse_graph([](TaskGraph& graph, TaskId, std::atomic<u32>& runs, Arena&) {
        graph.build();
        graph.add_task(count_run, &runs);
    });
}

CHILD_CASE(child_graph_dependency_after_build) {
    misuse_graph([](TaskGraph& graph, TaskId a, std::atomic<u32>& runs, Arena&) {
        const TaskId b = graph.add_task(count_run, &runs);
        graph.build();
        graph.add_dependency(a, b);
    });
}

CHILD_CASE(child_graph_dependency_on_a_missing_task) {
    misuse_graph([](TaskGraph& graph, TaskId a, std::atomic<u32>&, Arena&) { graph.add_dependency(a, {1}); });
}

CHILD_CASE(child_graph_build_twice) {
    misuse_graph([](TaskGraph& graph, TaskId, std::atomic<u32>&, Arena&) {
        graph.build();
        graph.build();
    });
}

TEST_CASE(task_graph_wrong_use_stops_the_process) {
    const std::pair<const char*, const char*> cases[] = {
        {"child_graph_runs_itself_during_the_wait", "already running"},
        {"child_graph_too_many_tasks", "task graph is full"},
        {"child_graph_too_many_dependencies", "task graph is full"},
        {"child_graph_run_without_build", "not built"},
        {"child_graph_init_twice", "already initialized"},
        {"child_graph_task_after_build", "task added after build"},
        {"child_graph_dependency_after_build", "dependency added after build"},
        {"child_graph_dependency_on_a_missing_task", "graph has 1 tasks"},
        {"child_graph_build_twice", "already built"},
    };
    for (const auto& [name, message] : cases) {
        test::require_child_stops(name, message);
    }
}
