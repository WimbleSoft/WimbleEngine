#pragma once

#include "wimble/core/types.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"

#include <atomic>

namespace wimble::physics {

// [begin, end) is one part of the stage, or several in a row if it was added with add_even. submit, wait and parallel_for are not called from inside it: the other workers
// do not run jobs while they wait for this part.
using StageFunction = void (*)(void* context, u32 begin, u32 end, u32 worker);

// The parallel loops of one step, run by the workers of one core group: waiting for a worker of another group costs ten
// times more, and a step waits about a hundred times. Each worker stays inside a single job for the whole step and they finish the stages
// together in order; a stage does not start before all parts of the previous one are done.
//
// The last worker to finish a stage opens the next, there is no fixed manager. The parts of a worker that never arrives
// are taken by the others. A stage with one part is not opened, the worker that finished the previous one runs it
// itself right away.
class StageRunner {
public:
    static constexpr u32 max_phases = 17;

    // WIMBLE_CHECK if there is no space.
    void init(Arena& arena, u32 max_stages);

    // Empties the list. The parts are divided by worker_count, the number of workers of the group given to run.
    void begin(u32 worker_count);
    // The time of the stages added afterwards is gathered in phase_ns(phase).
    void set_phase(u32 phase);
    // Returns the position of the stage. Parts start at multiples of items_per_part. While run is in progress it can
    // only be called from inside a stage with one part, the added stage goes to the end of the list.
    u32 add(StageFunction function, void* context, u32 item_count, u32 items_per_part);
    // The same for a stage whose function takes any range. The workers' shares differ by at most one item, and a worker
    // takes half of what is left of a share at a time: few calls, and the end of a share can still be stolen.
    u32 add_even(StageFunction function, void* context, u32 item_count);
    // Returns when all stages are done and no worker touches this object any more.
    void run(JobSystem& jobs, u32 group);
    void run(JobSystem& jobs) { run(jobs, jobs.largest_group()); }

    // The measurement of the last run. The clock is read only when the phase changes.
    [[nodiscard]] u64 phase_ns(u32 phase) const { return phase_ns_[phase]; }
    // How many times workers that waited long yielded to the operating system.
    [[nodiscard]] u64 yields() const { return yields_.load(std::memory_order_relaxed); }

private:
    friend struct StageTesting;

    static constexpr u32 part_bits = 24;
    static constexpr u64 ticket_limit = u64{1} << (64 - part_bits); // tickets are smaller than this
    static constexpr u32 no_phase = max_phases;
    static constexpr u64 not_open = 0;
    static constexpr u64 closed = ~u64{0};

    struct Stage {
        StageFunction function;
        void* context;
        u32 item_count;
        u32 items_per_part;
        u32 part_count;
        u32 phase;
        bool halves; // a taker gets half of what is left of a share instead of one part
    };

    // The next of the parts reserved for a worker: the ticket number on top, the part below. The ticket never decreases
    // while run is in progress. The first taker of a new stage replaces the old value, and a late worker does not find
    // its own ticket in the current value.
    struct alignas(64) Cursor {
        std::atomic<u64> next;
    };

    static_assert(std::atomic<u64>::is_always_lock_free);

    void work(u32 home, u32 worker);
    [[nodiscard]] u64 wait_for_change(u64 ticket, u64& yields) const;
    [[nodiscard]] u32 run_parts(const Stage& stage, u64 ticket, u32 owner, u32 worker);
    void finish_parts(u64 ticket, u32 done, u32 worker);
    void open_from(u32 index, u32 worker);
    void enter_phase(u32 phase);

    // Only read while run is in progress.
    Stage* stages_ = nullptr;
    u32 capacity_ = 0;
    u32 worker_count_ = 0;
    u64 first_ticket_ = 1; // the ticket of stage 0

    // Only for the worker that opens the next stage.
    alignas(64) u32 stage_count_ = 0;
    u32 added_phase_ = 0;
    u32 phase_ = no_phase;
    u64 phase_start_ = 0;
    u64 phase_ns_[max_phases] = {};

    alignas(64) std::atomic<u64> open_{not_open}; // ticket of the open stage
    alignas(64) std::atomic<u32> remaining_{0}; // unfinished parts of the open stage
    alignas(64) std::atomic<u64> yields_{0};
    std::atomic<u32> started_{0}; // has anyone entered this run
    Cursor cursors_[JobSystem::max_workers] = {};
};

} // namespace wimble::physics
