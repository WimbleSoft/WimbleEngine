#pragma once

#include "wimble/core/types.h"
#include "wimble/jobs/job_counter.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"

#include <atomic>

namespace wimble {

using TaskFunction = void (*)(void* context, u32 worker);

struct TaskId {
    u32 index;
};

// Set up once, then runs again and again without allocating memory:
// init, add_task and add_dependency calls, build, then any number of runs.
class TaskGraph {
public:
    TaskGraph() = default;
    TaskGraph(const TaskGraph&) = delete;
    TaskGraph& operator=(const TaskGraph&) = delete;

    // The memory comes from the arena and must stay valid as long as the graph is used. False if it is not enough.
    [[nodiscard]] bool init(Arena& arena, u32 max_tasks, u32 max_dependencies);
    // Adding past the limit is a WIMBLE_CHECK.
    TaskId add_task(TaskFunction function, void* context);
    // after does not start before before has finished.
    void add_dependency(TaskId before, TaskId after);
    // WIMBLE_CHECK if there is a cycle.
    void build();

    // Called from system's workers, possibly from inside a job. Returns when all nodes are done.
    // WIMBLE_CHECK if the same graph is run twice at the same time.
    void run(JobSystem& system);

private:
    static constexpr u32 none = 0xFFFFFFFF;

    // Different workers decrement the counters of different nodes, each node has its own line.
    struct alignas(64) Task {
        TaskFunction function = nullptr;
        void* context = nullptr;
        std::atomic<u32> pending{0}; // unfinished predecessors
        u32 predecessor_count = 0;
        u32 first_successor = 0; // in successors_
        u32 successor_count = 0;
        u32 next_ready = none; // used only by the thread that finds the node ready
    };

    struct Dependency {
        u32 before;
        u32 after;
    };

    void offer(JobSystem& system, JobCounter& counter, u32 index, u32& ready);
    void run_ready(JobSystem& system, JobCounter& counter, u32 worker, u32 ready);

    Task* tasks_ = nullptr;
    Dependency* dependencies_ = nullptr;
    u32* successors_ = nullptr;
    u32* roots_ = nullptr;
    u32 max_tasks_ = 0;
    u32 max_dependencies_ = 0;
    u32 task_count_ = 0;
    u32 dependency_count_ = 0;
    u32 root_count_ = 0;
    bool built_ = false;
    std::atomic<u32> running_{0};
};

} // namespace wimble
