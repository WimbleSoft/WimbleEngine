#include "wimble/physics/stages.h"

#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/core/race_point.h"
#include "wimble/physics/storage.h"

namespace wimble::physics {

namespace {

// A worker whose own parts are done waits this long before looking at someone else's (about 0.2 us). A balanced stage
// finishes in that time anyway; looking right away would pull in the cache lines of the ones working.
constexpr u32 pauses_before_stealing = 16;
// About 25 us. One that waits longer than this is most likely waiting for a thread the operating system has stopped.
constexpr u32 pauses_before_yield = 2048;

u32 first_part(u32 part_count, u32 owner, u32 worker_count) {
    return static_cast<u32>(static_cast<u64>(part_count) * owner / worker_count);
}

} // namespace

void StageRunner::init(Arena& arena, u32 max_stages) {
    stages_ = require_array<Stage>(arena, max_stages);
    capacity_ = max_stages;
    stage_count_ = 0;
}

void StageRunner::begin(u32 worker_count) {
    WIMBLE_CHECK(worker_count != 0 && worker_count <= JobSystem::max_workers, "stage worker count %u is out of range",
                 worker_count);
    worker_count_ = worker_count;
    stage_count_ = 0;
    added_phase_ = 0;
}

void StageRunner::set_phase(u32 phase) {
    WIMBLE_ASSERT(phase < max_phases);
    added_phase_ = phase;
}

u32 StageRunner::add(StageFunction function, void* context, u32 item_count, u32 items_per_part) {
    WIMBLE_CHECK(stage_count_ < capacity_, "more than %u stages in one step", capacity_);
    WIMBLE_ASSERT(items_per_part != 0);
    // A single worker does not pay the cost of advancing part by part.
    const u32 step = worker_count_ == 1 && item_count != 0 ? item_count : items_per_part;
    const u32 part_count = item_count / step + (item_count % step != 0 ? 1u : 0u);
    WIMBLE_CHECK(part_count < (1u << part_bits), "stage has too many parts: %u", part_count);
    stages_[stage_count_] = {function, context, item_count, step, part_count, added_phase_, false};
    return stage_count_++;
}

u32 StageRunner::add_even(StageFunction function, void* context, u32 item_count) {
    const u32 index = add(function, context, item_count, 1);
    stages_[index].halves = true;
    return index;
}

void StageRunner::run(JobSystem& jobs) {
    for (u64& phase : phase_ns_) {
        phase = 0;
    }
    phase_ = no_phase;
    phase_start_ = platform::now_ns();
    yields_.store(0, std::memory_order_relaxed);
    // The upper bits of a ticket past the limit do not fit in the cursor and the parts would never advance. Nobody is
    // inside here, so it starts over.
    if (first_ticket_ + capacity_ >= ticket_limit) {
        first_ticket_ = 1;
        for (Cursor& cursor : cursors_) {
            cursor.next.store(0, std::memory_order_relaxed);
        }
    }
    // All workers of the previous run have left. New jobs see these through the queue's release.
    open_.store(not_open, std::memory_order_relaxed);
    started_.store(0, std::memory_order_relaxed);

    // One job per worker. It spreads by halving, so the caller wakes only log2 as many workers. A job that has not
    // passed to any worker runs here in the wait at the end, sees the closed list and returns at once; one that has
    // started is waited for, so nobody is inside after returning.
    jobs.parallel_for(worker_count_, 1, [this](usize, usize, u32 worker) { work(worker); });

    first_ticket_ += stage_count_;
}

void StageRunner::work(u32 worker) {
    // The first one to enter opens the first stage, not a particular job: when the queue is full any job runs inside a
    // submission and would wait forever for one whose turn cannot come.
    if (started_.exchange(1, std::memory_order_relaxed) == 0) {
        open_from(0, worker);
    }
    const u32 home = worker % worker_count_;
    u64 yields = 0;
    u64 ticket = not_open;
    for (;;) {
        ticket = wait_for_change(ticket, yields);
        if (ticket == closed) {
            break;
        }
        // The ticket was read with acquire, so the stage written by the one that opened it is visible. An opened stage
        // never changes again.
        const Stage& stage = stages_[ticket - first_ticket_];
        const u32 own = run_parts(stage, ticket, home, worker);
        if (own != 0) {
            finish_parts(ticket, own, worker);
        }

        u32 pauses = 0;
        while (pauses < pauses_before_stealing && open_.load(std::memory_order_relaxed) == ticket) {
            cpu_relax();
            ++pauses;
        }
        if (pauses < pauses_before_stealing) {
            continue; // the stage is over
        }
        u32 stolen = 0;
        for (u32 offset = 1; offset < worker_count_; ++offset) {
            stolen += run_parts(stage, ticket, (home + offset) % worker_count_, worker);
        }
        if (stolen != 0) {
            finish_parts(ticket, stolen, worker);
        }
        // All parts are taken, there is no work left in this stage.
    }
    if (yields != 0) {
        yields_.fetch_add(yields, std::memory_order_relaxed);
    }
}

u64 StageRunner::wait_for_change(u64 ticket, u64& yields) const {
    for (u32 pauses = 0;; ++pauses) {
        // Acquire pairs with the release in open_from: everything written by the previous stages is visible.
        const u64 now_open = open_.load(std::memory_order_acquire);
        if (now_open != ticket) {
            return now_open;
        }
        if (pauses < pauses_before_yield) {
            cpu_relax();
        } else {
            platform::yield_thread();
            ++yields;
        }
    }
}

// Runs as many of the parts reserved for owner as it can take and returns the count.
//
// Taking is relaxed: its only job is to give a part to one taker, and the atomicity of the CAS ensures that. open_ and
// remaining_ set the order of the data. If the stage is over all cursors have reached the end on its ticket or moved
// on; the value a late worker reads can be old, but the CAS always looks at the latest value and fails.
u32 StageRunner::run_parts(const Stage& stage, u64 ticket, u32 owner, u32 worker) {
    const u32 first = first_part(stage.part_count, owner, worker_count_);
    const u32 end = first_part(stage.part_count, owner + 1, worker_count_);
    if (first == end) {
        return 0;
    }
    std::atomic<u64>& next = cursors_[owner].next;
    u32 done = 0;
    u64 seen = next.load(std::memory_order_relaxed);
    for (;;) {
        const u64 seen_ticket = seen >> part_bits;
        if (seen_ticket > ticket) {
            break;
        }
        const u32 part = seen_ticket == ticket ? static_cast<u32>(seen & ((u64{1} << part_bits) - 1)) : first;
        if (part >= end) {
            break;
        }
        WIMBLE_RACE_POINT();
        const u32 count = stage.halves ? (end - part + 1) / 2 : 1;
        const u64 taken = (ticket << part_bits) | (part + count);
        if (!next.compare_exchange_weak(seen, taken, std::memory_order_relaxed, std::memory_order_relaxed)) {
            continue;
        }
        WIMBLE_RACE_POINT();
        const u32 begin = part * stage.items_per_part;
        const u32 left = stage.item_count - begin;
        const u32 wanted = count * stage.items_per_part;
        stage.function(stage.context, begin, begin + (left < wanted ? left : wanted), worker);
        done += count;
        seen = next.load(std::memory_order_relaxed);
    }
    return done;
}

void StageRunner::finish_parts(u64 ticket, u32 done, u32 worker) {
    WIMBLE_RACE_POINT();
    // Release: what this worker wrote is visible to the one that opens the next. Acquire: the last to finish sees what
    // everyone wrote. Every change in between is an RMW, so the chain does not break.
    const u32 before = remaining_.fetch_sub(done, std::memory_order_acq_rel);
    WIMBLE_ASSERT(before >= done);
    if (before == done) {
        open_from(static_cast<u32>(ticket - first_ticket_) + 1, worker);
    }
}

// Only on the worker that finished the previous stage: while no stage is open nobody else touches these fields.
void StageRunner::open_from(u32 index, u32 worker) {
    // stage_count_ can grow when the stage running here adds more.
    for (; index < stage_count_; ++index) {
        const Stage& stage = stages_[index];
        if (stage.part_count == 0) {
            continue;
        }
        enter_phase(stage.phase);
        if (stage.part_count == 1) {
            stage.function(stage.context, 0, stage.item_count, worker);
            continue;
        }
        // Relaxed is enough: those that will decrement first see the release below.
        remaining_.store(stage.part_count, std::memory_order_relaxed);
        WIMBLE_RACE_POINT();
        open_.store(first_ticket_ + index, std::memory_order_release);
        return;
    }
    enter_phase(no_phase);
    WIMBLE_RACE_POINT();
    open_.store(closed, std::memory_order_release);
}

void StageRunner::enter_phase(u32 phase) {
    if (phase == phase_) {
        return;
    }
    // The first phase counts from the start of run.
    if (phase_ != no_phase) {
        const u64 now = platform::now_ns();
        phase_ns_[phase_] += now - phase_start_;
        phase_start_ = now;
    }
    phase_ = phase;
}

} // namespace wimble::physics
