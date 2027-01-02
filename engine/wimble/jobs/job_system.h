#pragma once

#include "wimble/core/types.h"
#include "wimble/jobs/job.h"
#include "wimble/jobs/job_counter.h"
#include "wimble/jobs/job_deque.h"
#include "wimble/memory/arena.h"

#include <atomic>
#include <new>
#include <type_traits>

namespace wimble {

struct JobSystemDesc {
    u32 worker_count = 0; // including the calling thread, 0 means the process's logical core count
    u32 queue_capacity = 4096; // per worker, a power of two
    u64 spin_ns = 20'000; // a worker that finds no job spins this long before sleeping
    bool pin_workers = true;
    bool urgent_group_calls = true; // see run_on_group
};

// The total since setup.
struct WorkerStats {
    u64 executed; // including those run inline
    u64 stolen;
    u64 executed_inline; // on the submitting thread because the queue was full
    u64 sleeps;
    u64 wakes; // wake calls made by this worker
};

enum class WorkerState : u8 {
    awake,
    sleeping,
    waking, // a submitter woke it, it has not woken up yet
};

struct WorkerSnapshot {
    WorkerState state;
    i64 queued;
    WorkerStats stats;
};

// The thread calling init becomes worker 0 and is also the one that calls shutdown. submit, wait and parallel_for are
// called only from the workers of this system, another thread stops with WIMBLE_CHECK.
//
// If the queue is full the job runs inside submit. So the submitter cannot hold a lock the job needs, and the job
// cannot wait for something the submitter will do later.
//
// A job waits only for the jobs it submitted itself and those they submitted, other dependencies are set up with
// TaskGraph. wait runs other jobs on the same stack; if one of them waits for a job suspended below, neither finishes.
// In a checked build this stops with an assert.
class JobSystem {
public:
    static constexpr u32 max_workers = 64;

    JobSystem() = default;
    ~JobSystem();
    JobSystem(const JobSystem&) = delete;
    JobSystem& operator=(const JobSystem&) = delete;

    // WIMBLE_CHECK if there is not enough memory.
    void init(const JobSystemDesc& desc);
    // Returns when all submitted jobs are done, including those they submitted. Cannot be called from inside a job.
    void shutdown();

    // function(u32 worker). Stored by copy. counter can be null.
    template <class F>
    void submit(JobCounter* counter, const F& function) {
        Job job = make_job(counter, function);
        submit_job(job);
    }

    // If the queue is full returns false and the job has not been submitted.
    template <class F>
    [[nodiscard]] bool try_submit(JobCounter* counter, const F& function) {
        return try_submit_job(make_job(counter, function));
    }

    // Only the workers of group run the job, and they take it before any other. From any worker. The group must have a
    // worker, and at most queue_capacity jobs can wait for it. During shutdown, once the group's workers have left, the
    // job runs on the submitting thread.
    template <class F>
    void submit_bound(u32 group, JobCounter* counter, const F& function) {
        submit_bound_job(group, make_job(counter, function), false);
    }

    // Calls function(u32 worker) once for every worker the group has, usually one call on each. Returns when all are
    // done. The workers wake each other, so the caller pays for only a few wake calls.
    //
    // For work whose workers wait for each other: if another program stops one of them, all of them stand still. So the
    // thread priority of the workers is raised for the call. The caller's goes back at the end, that of the others when
    // they take a job of another kind. function must be short, a few milliseconds per frame.
    template <class F>
    void run_on_group(u32 group, const F& function) {
        run_group(group, [](const void* context, usize, usize, u32 worker) {
            (*static_cast<const F*>(context))(worker);
        }, &function);
    }

    void wait(JobCounter& counter);

    // function(usize begin, usize end, u32 worker). Returns when all are done. The parts are always the ranges
    // [k * grain, min((k + 1) * grain, count)) and do not depend on the worker count or timing.
    template <class F>
    void parallel_for(usize count, usize grain, const F& function) {
        run_ranges(
            count, grain,
            [](const void* context, usize begin, usize end, u32 worker) {
                (*static_cast<const F*>(context))(begin, end, worker);
            },
            &function);
    }

    [[nodiscard]] u32 worker_count() const { return worker_count_; }
    // The number of the calling thread.
    [[nodiscard]] u32 worker_index() const;
    // The L3 groups, as in CpuTopology. Without pinning there is one group with all workers.
    [[nodiscard]] u32 group_count() const { return group_count_; }
    [[nodiscard]] u32 worker_group(u32 worker) const;
    // The place of a worker among those of its group, from 0.
    [[nodiscard]] u32 worker_rank(u32 worker) const;
    [[nodiscard]] u32 group_worker_count(u32 group) const;
    // The one with the largest L3 among those that have a worker, then the one with more workers.
    [[nodiscard]] u32 largest_group() const { return largest_group_; }
    // 0 if pinning is off.
    [[nodiscard]] u64 worker_mask(u32 worker) const;
    // From any thread, between init and shutdown.
    [[nodiscard]] WorkerSnapshot snapshot(u32 worker) const;

private:
    struct Worker;
    struct RangeSet;
    struct BoundJob;
    struct Group;
    struct GroupCall;
    using RangeFunction = void (*)(const void* context, usize begin, usize end, u32 worker);
    enum class SleepResult : u8 { job, claimed, released };

    template <class F>
    [[nodiscard]] static Job make_job(JobCounter* counter, const F& function) {
        static_assert(sizeof(F) <= Job::payload_bytes, "job payload is larger than 48 bytes");
        static_assert(alignof(F) <= Job::payload_alignment, "job payload needs more than 16 byte alignment");
        static_assert(std::is_trivially_copyable_v<F> && std::is_trivially_destructible_v<F>,
                      "job payload is copied as bytes and never destroyed");
        Job job;
        job.function = [](u32 worker, void* payload) { (*static_cast<const F*>(payload))(worker); };
        job.counter = counter;
        new (job.payload) F(function);
        return job;
    }

    static void worker_main(void* argument);

    void submit_job(Job& job);
    [[nodiscard]] bool try_submit_job(const Job& job);
    // All of the jobs carry counter. Those that do not fit in the queue run here.
    void submit_batch(JobCounter& counter, Job* jobs, u32 count);
    void run_ranges(usize count, usize grain, RangeFunction function, const void* context);
    void run_chunks(RangeSet* set, usize first, usize last, u32 worker);

    [[nodiscard]] Worker& current_worker() const;
    static void call_function(Worker& worker, Job& job);
    void execute(Worker& worker, Job& job);
    [[nodiscard]] StealResult search(Worker& worker, Job& job);
    [[nodiscard]] bool next_job(Worker& worker, JobCounter* counter, Job& job);
    [[nodiscard]] SleepResult sleep(Worker& worker, JobCounter* counter, Job& job);
    void submit_bound_job(u32 group, const Job& job, bool group_call);
    static void set_urgent(Worker& worker, bool urgent);
    [[nodiscard]] StealResult take_bound(Group& group, Job& job, bool& group_call);
    [[nodiscard]] bool leave_group(Group& group);
    void run_group(u32 group, RangeFunction function, const void* context);
    void spread_call(GroupCall* call, u32 first, u32 last, u32 worker);
    void wake_sleeper(Worker& waker);
    void wake_bound_sleeper(Worker& waker, const Group& group);
    void pass_wake_on(Worker& worker);
    void wake_worker(Worker& waker, u32 target);

    Worker* workers_ = nullptr;
    Group* groups_ = nullptr;
    u32 worker_count_ = 0;
    u32 group_count_ = 0;
    u32 largest_group_ = 0;
    u64 spin_ns_ = 0;
    bool urgent_group_calls_ = true;
    u64 caller_mask_ = 0; // worker 0's mask before it was pinned
    Arena storage_;

    // One bit for each worker that is asleep or about to sleep. The submitter that clears the bit is obliged to wake
    // that worker.
    alignas(64) std::atomic<u64> sleepers_{0};
    alignas(64) std::atomic<u32> stopping_{0};
};

} // namespace wimble
