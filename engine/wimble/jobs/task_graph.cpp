#include "wimble/jobs/task_graph.h"

#include "wimble/core/assert.h"
#include "wimble/core/race_point.h"

#include <new>

namespace wimble {

bool TaskGraph::init(Arena& arena, u32 max_tasks, u32 max_dependencies) {
    WIMBLE_CHECK(tasks_ == nullptr, "task graph is already initialized");
    Task* const tasks = arena.alloc_array<Task>(max_tasks);
    Dependency* const dependencies = arena.alloc_array<Dependency>(max_dependencies);
    u32* const successors = arena.alloc_array<u32>(max_dependencies);
    u32* const roots = arena.alloc_array<u32>(max_tasks);
    if (tasks == nullptr || dependencies == nullptr || successors == nullptr || roots == nullptr) {
        return false;
    }
    tasks_ = tasks;
    dependencies_ = dependencies;
    successors_ = successors;
    roots_ = roots;
    max_tasks_ = max_tasks;
    max_dependencies_ = max_dependencies;
    return true;
}

TaskId TaskGraph::add_task(TaskFunction function, void* context) {
    WIMBLE_CHECK(!built_, "task added after build");
    WIMBLE_CHECK(task_count_ < max_tasks_, "task graph is full: %u tasks", max_tasks_);
    Task* const task = new (&tasks_[task_count_]) Task;
    task->function = function;
    task->context = context;
    return {task_count_++};
}

void TaskGraph::add_dependency(TaskId before, TaskId after) {
    WIMBLE_CHECK(!built_, "dependency added after build");
    WIMBLE_CHECK(before.index < task_count_ && after.index < task_count_, "dependency %u -> %u, graph has %u tasks",
                 before.index, after.index, task_count_);
    WIMBLE_CHECK(dependency_count_ < max_dependencies_, "task graph is full: %u dependencies", max_dependencies_);
    dependencies_[dependency_count_++] = {before.index, after.index};
}

void TaskGraph::build() {
    WIMBLE_CHECK(!built_, "task graph is already built");
    for (u32 i = 0; i < dependency_count_; ++i) {
        ++tasks_[dependencies_[i].before].successor_count;
        ++tasks_[dependencies_[i].after].predecessor_count;
    }
    u32 offset = 0;
    for (u32 i = 0; i < task_count_; ++i) {
        tasks_[i].first_successor = offset;
        offset += tasks_[i].successor_count;
        tasks_[i].successor_count = 0; // counted again below as a fill cursor
    }
    for (u32 i = 0; i < dependency_count_; ++i) {
        Task& before = tasks_[dependencies_[i].before];
        successors_[before.first_successor + before.successor_count++] = dependencies_[i].after;
    }

    // Topological sort: nodes in a cycle never become ready.
    u32 ready = none;
    for (u32 i = 0; i < task_count_; ++i) {
        Task& task = tasks_[i];
        task.pending.store(task.predecessor_count, std::memory_order_relaxed);
        if (task.predecessor_count == 0) {
            roots_[root_count_++] = i;
            task.next_ready = ready;
            ready = i;
        }
    }
    u32 ordered = 0;
    while (ready != none) {
        const Task& task = tasks_[ready];
        ready = task.next_ready;
        ++ordered;
        for (u32 i = 0; i < task.successor_count; ++i) {
            const u32 index = successors_[task.first_successor + i];
            if (tasks_[index].pending.fetch_sub(1, std::memory_order_relaxed) == 1) {
                tasks_[index].next_ready = ready;
                ready = index;
            }
        }
    }
    WIMBLE_CHECK(ordered == task_count_, "task graph has a cycle: %u of %u tasks can never start",
                 task_count_ - ordered, task_count_);
    built_ = true;
}

void TaskGraph::run(JobSystem& system) {
    WIMBLE_CHECK(built_, "task graph is not built");
    const u32 worker = system.worker_index();
    if (task_count_ == 0) {
        return;
    }
    // Acquire pairs with the release at the end of the previous run.
    const u32 was_running = running_.exchange(1, std::memory_order_acquire);
    WIMBLE_CHECK(was_running == 0, "task graph is already running");

    // All are set up before the first node. Relaxed is enough: the queue's release fence carries it to the other
    // workers.
    for (u32 i = 0; i < task_count_; ++i) {
        tasks_[i].pending.store(tasks_[i].predecessor_count, std::memory_order_relaxed);
    }

    // Counts submitted, unfinished nodes. Successors are added before the submitter's own share drops, so while the
    // caller is in wait the counter reaches zero only at the last node.
    JobCounter counter;
    u32 ready = none;
    for (u32 i = 0; i < root_count_; ++i) {
        offer(system, counter, roots_[i], ready);
    }
    run_ready(system, counter, worker, ready);
    system.wait(counter);
    running_.store(0, std::memory_order_release);
}

// Submits the ready node or puts it on the caller's list. If the list is empty the first node is not submitted, the
// caller runs it itself shortly. Those that do not fit in the queue go on the list too, so long chains do not grow the
// stack.
void TaskGraph::offer(JobSystem& system, JobCounter& counter, u32 index, u32& ready) {
    Task& task = tasks_[index];
    // A submitted node cannot be touched again, so the link is written first.
    task.next_ready = none;
    if (ready != none) {
        JobSystem* const jobs = &system;
        JobCounter* const finished = &counter;
        const bool submitted = system.try_submit(finished, [this, jobs, finished, index](u32 worker) {
            run_ready(*jobs, *finished, worker, index);
        });
        if (submitted) {
            return;
        }
    }
    task.next_ready = ready;
    ready = index;
}

// The graph's memory is not touched after returning, the job system decrements the counter.
void TaskGraph::run_ready(JobSystem& system, JobCounter& counter, u32 worker, u32 ready) {
    while (ready != none) {
        const Task& task = tasks_[ready];
        ready = task.next_ready;
        task.function(task.context, worker);
        for (u32 i = 0; i < task.successor_count; ++i) {
            const u32 index = successors_[task.first_successor + i];
            WIMBLE_RACE_POINT();
            // Release: what this node wrote is visible to the successor. Acquire: the last one to decrement sees what
            // the other predecessors wrote too.
            if (tasks_[index].pending.fetch_sub(1, std::memory_order_acq_rel) == 1) {
                offer(system, counter, index, ready);
            }
        }
    }
}

} // namespace wimble
