#include "wimble/jobs/job_system.h"

#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/core/race_point.h"
#include "wimble/jobs/worker_placement.h"
#include "wimble/memory/budget.h"

#include <bit>
#include <new>

namespace wimble {

namespace {

constexpr u32 invalid_worker = 0xFFFFFFFF;

// wait runs other jobs on the same stack, room is left for nested waits. Only address space is reserved.
constexpr usize worker_stack_bytes = 4 * mib;

// The longest wait between scans, about 0.8 us.
constexpr u32 max_pauses = 64;

struct ThreadBinding {
    const JobSystem* system;
    u32 index;
};

constinit thread_local ThreadBinding t_binding{nullptr, invalid_worker};

// Only the owner increments it, so no locked instruction is needed.
void bump(std::atomic<u64>& counter) {
    counter.store(counter.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
}

#if defined(WIMBLE_ASSERTS)
// The unfinished jobs on a worker's stack, the topmost first. Each link sits on the stack of the function that calls
// the job.
struct RunningJob {
    const JobCounter* counter; // can be null
    const RunningJob* below;
};
#endif

[[nodiscard]] u64 bind_current_thread(u64 mask) {
    const u64 previous = platform::set_current_thread_affinity(mask);
    WIMBLE_CHECK(previous != 0, "cannot bind worker to cores %llx", mask);
    return previous;
}

} // namespace

struct alignas(64) JobSystem::Worker {
    JobDeque deque;

    // Wakers increment it, only the owner sleeps on this address.
    alignas(64) std::atomic<u32> wake_value{0};
    std::atomic<u32> asleep{0}; // only for snapshot

    alignas(64) std::atomic<u64> executed{0};
    std::atomic<u64> stolen{0};
    std::atomic<u64> executed_inline{0};
    std::atomic<u64> sleeps{0};
    std::atomic<u64> wakes{0};
#if defined(WIMBLE_ASSERTS)
    const RunningJob* running = nullptr; // used only by the owner
#endif
    // Used only by the owner.
    i32 usual_priority = 0; // outside group calls
    bool urgent = false; // the priority is raised

    // Does not change after setup.
    alignas(64) JobSystem* system = nullptr;
    u64 group_workers = 0; // bits of the workers in the same L3 group
    Group* group = nullptr;
    u64 mask = 0;
    u32 index = 0;
    u32 group_index = 0;
    u32 rank = 0; // in the group
    u8 victims[max_workers] = {}; // steal order, the same group first
    platform::Thread thread;
};

struct JobSystem::BoundJob {
    Job job;
    bool group_call; // from run_on_group
};

// Jobs only the workers of one L3 group may run. They are rare, one per worker and step, so a lock is enough. A worker
// that finds it locked does not wait, it counts as having lost a race.
struct alignas(64) JobSystem::Group {
    alignas(64) std::atomic<u32> locked{0};
    std::atomic<u32> count{0}; // changes only under the lock
    u32 first = 0;
    u32 staying = 0; // workers that have not left at shutdown; if 0 nobody runs a new job

    // Does not change after setup.
    alignas(64) BoundJob* jobs = nullptr;
    u32 capacity = 0;
    u32 worker_count = 0;
    u64 workers = 0; // bits

    [[nodiscard]] bool try_lock() {
        return locked.load(std::memory_order_relaxed) == 0 && locked.exchange(1, std::memory_order_acquire) == 0;
    }
    void lock() {
        while (!try_lock()) {
            cpu_relax();
        }
    }
    void unlock() { locked.store(0, std::memory_order_release); }
};

JobSystem::~JobSystem() {
    if (workers_ != nullptr) {
        shutdown();
    }
}

void JobSystem::init(const JobSystemDesc& desc) {
    WIMBLE_CHECK(workers_ == nullptr, "job system is already running");
    WIMBLE_CHECK(t_binding.system == nullptr, "this thread is already a worker of a job system");
    WIMBLE_CHECK(std::has_single_bit(desc.queue_capacity), "queue capacity %u is not a power of two",
                 desc.queue_capacity);

    platform::CpuTopology topology{};
    if (desc.pin_workers || desc.worker_count == 0) {
        topology = platform::query_cpu_topology();
    }
    const u32 count = desc.worker_count != 0 ? desc.worker_count : topology.logical_count;
    WIMBLE_CHECK(count <= max_workers, "%u workers requested, limit is %u", count, max_workers);
    WorkerPlacement placements[max_workers] = {};
    if (desc.pin_workers) {
        place_workers(topology, count, placements);
    }

    const usize worker_bytes = count * sizeof(Worker);
    const usize queue_bytes = desc.queue_capacity * sizeof(JobDeque::Slot);
    const u32 group_count = desc.pin_workers ? topology.group_count : 1;
    const usize groups_at = worker_bytes + count * queue_bytes;
    const usize bound_at = groups_at + group_count * sizeof(Group);
    const usize bound_bytes = desc.queue_capacity * sizeof(BoundJob);
    const usize total_bytes = bound_at + group_count * bound_bytes;
    check_memory(storage_.init({.tag = MemoryTag::jobs, .reserve_bytes = total_bytes}), MemoryTag::jobs, total_bytes);
    u8* const memory = static_cast<u8*>(storage_.alloc(total_bytes, alignof(Worker)));
    check_memory(memory != nullptr, MemoryTag::jobs, total_bytes);

    workers_ = reinterpret_cast<Worker*>(memory);
    worker_count_ = count;
    groups_ = reinterpret_cast<Group*>(memory + groups_at);
    group_count_ = group_count;
    for (u32 i = 0; i < group_count; ++i) {
        Group* const group = new (&groups_[i]) Group;
        group->jobs = reinterpret_cast<BoundJob*>(memory + bound_at + i * bound_bytes);
        group->capacity = desc.queue_capacity;
    }
    spin_ns_ = desc.spin_ns;
    urgent_group_calls_ = desc.urgent_group_calls;
    sleepers_.store(0, std::memory_order_relaxed);
    stopping_.store(0, std::memory_order_relaxed);

    for (u32 i = 0; i < count; ++i) {
        Worker* const worker = new (&workers_[i]) Worker;
        worker->deque.init(reinterpret_cast<JobDeque::Slot*>(memory + worker_bytes + i * queue_bytes),
                           desc.queue_capacity);
        worker->system = this;
        worker->mask = placements[i].mask;
        worker->index = i;
        worker->group_index = placements[i].group;
        worker->group = &groups_[placements[i].group];
        worker->rank = worker->group->worker_count++;
        worker->group->workers |= u64{1} << i;
        ++worker->group->staying;
        // Each worker starts scanning from the one after itself, so thieves do not pile onto the same queue.
        u32 victim_count = 0;
        for (u32 offset = 1; offset < count; ++offset) {
            const u32 other = (i + offset) % count;
            if (placements[other].group == placements[i].group) {
                worker->victims[victim_count++] = static_cast<u8>(other);
                worker->group_workers |= u64{1} << other;
            }
        }
        for (u32 offset = 1; offset < count; ++offset) {
            const u32 other = (i + offset) % count;
            if (placements[other].group != placements[i].group) {
                worker->victims[victim_count++] = static_cast<u8>(other);
            }
        }
    }

    largest_group_ = placements[0].group;
    for (u32 i = 0; i < group_count; ++i) {
        const u64 l3 = desc.pin_workers ? topology.groups[i].l3_bytes : 0;
        const u64 best_l3 = desc.pin_workers ? topology.groups[largest_group_].l3_bytes : 0;
        if (groups_[i].worker_count != 0 &&
            (l3 > best_l3 || (l3 == best_l3 && groups_[i].worker_count > groups_[largest_group_].worker_count))) {
            largest_group_ = i;
        }
    }

    t_binding = {this, 0};
    workers_[0].usual_priority = platform::current_thread_priority();
    caller_mask_ = desc.pin_workers ? bind_current_thread(workers_[0].mask) : 0;
    // The threads look at the other queues, so they start after all of them are set up.
    for (u32 i = 1; i < count; ++i) {
        const bool created =
            platform::thread_create(workers_[i].thread, "wimble worker", worker_stack_bytes, worker_main, &workers_[i]);
        WIMBLE_CHECK(created, "cannot create worker thread %u", i);
    }
}

void JobSystem::shutdown() {
    Worker& worker = current_worker();
    WIMBLE_CHECK(worker.index == 0, "shutdown called from worker %u", worker.index);

    Job job;
    for (;;) {
        const StealResult result = search(worker, job);
        if (result == StealResult::taken) {
            execute(worker, job);
        } else if (result == StealResult::empty && leave_group(*worker.group)) {
            break;
        } else {
            cpu_relax();
        }
    }

    // From here on nobody can add a job to this queue: only this thread adds and it no longer runs jobs. What the still
    // running jobs submit goes to their own worker's queue, and that worker does not exit until its queue is empty.
    stopping_.store(1, std::memory_order_release);
    for (u32 i = 1; i < worker_count_; ++i) {
        WIMBLE_RACE_POINT();
        wake_worker(worker, i);
    }
    for (u32 i = 1; i < worker_count_; ++i) {
        platform::thread_join(workers_[i].thread);
    }
    for (u32 i = 0; i < worker_count_; ++i) {
        WIMBLE_CHECK(workers_[i].deque.size() == 0, "worker %u left jobs behind", i);
    }
    for (u32 i = 0; i < group_count_; ++i) {
        WIMBLE_CHECK(groups_[i].count.load(std::memory_order_relaxed) == 0, "core group %u left jobs behind", i);
    }
    WIMBLE_ASSERT(sleepers_.load(std::memory_order_relaxed) == 0);

    if (caller_mask_ != 0) {
        (void)bind_current_thread(caller_mask_);
    }
    t_binding = {nullptr, invalid_worker};
    workers_ = nullptr;
    groups_ = nullptr;
    worker_count_ = 0;
    group_count_ = 0;
    storage_.destroy();
}

void JobSystem::worker_main(void* argument) {
    Worker& worker = *static_cast<Worker*>(argument);
    JobSystem& system = *worker.system;
    t_binding = {&system, worker.index};
    worker.usual_priority = platform::current_thread_priority();
    if (worker.mask != 0) {
        (void)bind_current_thread(worker.mask);
    }
    Job job;
    while (system.next_job(worker, nullptr, job)) {
        system.execute(worker, job);
    }
}

// --- Submitting and waiting ---

void JobSystem::submit_job(Job& job) {
    if (try_submit_job(job)) {
        return;
    }
    // It never enters the counter: the job finishes before the submitter returns.
    Worker& worker = current_worker();
    call_function(worker, job);
    bump(worker.executed);
    bump(worker.executed_inline);
}

bool JobSystem::try_submit_job(const Job& job) {
    Worker& worker = current_worker();
    if (!worker.deque.has_room()) {
        return false;
    }
    // The job can finish the moment it is published, so the counter is raised first.
    if (job.counter != nullptr) {
        job.counter->add();
    }
    worker.deque.push(job);
    WIMBLE_RACE_POINT();
    // Pairs with the fence in sleep: either the sleeper's bit is seen here or the sleeper sees this job in its last
    // check.
    std::atomic_thread_fence(std::memory_order_seq_cst);
    if (sleepers_.load(std::memory_order_relaxed) != 0) {
        wake_sleeper(worker);
    }
    return true;
}

// The sleep protocol is as in try_submit_job: first the counter, then the queue, the fence, the sleepers. One fence for
// all jobs.
void JobSystem::submit_batch(JobCounter& counter, Job* jobs, u32 count) {
    Worker& worker = current_worker();
    counter.add(count);
    u32 pushed = 0;
    while (pushed < count && worker.deque.has_room()) {
        worker.deque.push(jobs[pushed++]);
    }
    WIMBLE_RACE_POINT();
    std::atomic_thread_fence(std::memory_order_seq_cst);
    for (u32 i = 0; i < pushed && sleepers_.load(std::memory_order_relaxed) != 0; ++i) {
        wake_sleeper(worker);
    }
    // Those that did not fit entered the counter, so unlike in submit_job they finish with execute.
    for (; pushed < count; ++pushed) {
        bump(worker.executed_inline);
        execute(worker, jobs[pushed]);
    }
}

// The sleep protocol is as in try_submit_job.
void JobSystem::submit_bound_job(u32 group_index, const Job& job, bool group_call) {
    Worker& worker = current_worker();
    WIMBLE_CHECK(group_index < group_count_ && groups_[group_index].worker_count != 0, "core group %u has no worker",
                 group_index);
    Group& group = groups_[group_index];
    if (job.counter != nullptr) {
        job.counter->add();
    }
    group.lock();
    WIMBLE_RACE_POINT();
    if (group.staying == 0) {
        group.unlock();
        Job copy = job;
        bump(worker.executed_inline);
        execute(worker, copy);
        return;
    }
    const u32 count = group.count.load(std::memory_order_relaxed);
    WIMBLE_CHECK(count < group.capacity, "more than %u jobs wait for core group %u", group.capacity, group_index);
    group.jobs[(group.first + count) & (group.capacity - 1)] = {job, group_call};
    group.count.store(count + 1, std::memory_order_relaxed);
    group.unlock();
    WIMBLE_RACE_POINT();
    std::atomic_thread_fence(std::memory_order_seq_cst);
    wake_bound_sleeper(worker, group);
}

StealResult JobSystem::take_bound(Group& group, Job& job, bool& group_call) {
    if (group.count.load(std::memory_order_relaxed) == 0) {
        return StealResult::empty;
    }
    if (!group.try_lock()) {
        return StealResult::lost;
    }
    WIMBLE_RACE_POINT();
    const u32 count = group.count.load(std::memory_order_relaxed);
    if (count != 0) {
        const BoundJob& taken = group.jobs[group.first & (group.capacity - 1)];
        job = taken.job;
        group_call = taken.group_call;
        ++group.first;
        group.count.store(count - 1, std::memory_order_relaxed);
    }
    group.unlock();
    return count != 0 ? StealResult::taken : StealResult::empty;
}

// For a worker that is about to leave at shutdown. False if it is the last one and a bound job has arrived meanwhile.
bool JobSystem::leave_group(Group& group) {
    group.lock();
    const bool can_leave = group.staying > 1 || group.count.load(std::memory_order_relaxed) == 0;
    group.staying -= can_leave ? 1u : 0u;
    group.unlock();
    return can_leave;
}

void JobSystem::wait(JobCounter& counter) {
    Worker& worker = current_worker();
#if defined(WIMBLE_ASSERTS)
    for (const RunningJob* it = worker.running; it != nullptr; it = it->below) {
        WIMBLE_ASSERT(it->counter != &counter, "a job waits for itself or for a job below it on the same stack");
    }
#endif
    Job job;
    while (next_job(worker, &counter, job)) {
        execute(worker, job);
    }
    counter.clear_waiter();
}

void JobSystem::call_function(Worker& worker, Job& job) {
#if defined(WIMBLE_ASSERTS)
    const RunningJob current{job.counter, worker.running};
    worker.running = &current;
#endif
    job.function(worker.index, job.payload);
#if defined(WIMBLE_ASSERTS)
    worker.running = current.below;
#endif
}

void JobSystem::execute(Worker& worker, Job& job) {
    JobCounter* const counter = job.counter;
    call_function(worker, job);
    // Before the decrement: the thread returning from wait sees this job as counted.
    bump(worker.executed);
    if (counter != nullptr) {
        WIMBLE_RACE_POINT();
        const u32 waiter = counter->complete();
        // The counter may be gone by now. The wake address is in the system's memory; if the waiter has long returned,
        // the only effect of incrementing is a wake for no reason.
        WIMBLE_RACE_POINT();
        if (waiter != 0) {
            wake_worker(worker, waiter - 1);
        }
    }
}

// --- Looking for jobs and sleeping ---

// Called with every job taken, so the system call is made only when the kind of work changes.
void JobSystem::set_urgent(Worker& worker, bool urgent) {
    if (worker.urgent != urgent) {
        worker.urgent = urgent;
        platform::set_current_thread_priority(urgent ? platform::urgent_thread_priority() : worker.usual_priority);
    }
}

StealResult JobSystem::search(Worker& worker, Job& job) {
    bool group_call = false;
    const StealResult bound = take_bound(*worker.group, job, group_call);
    if (bound == StealResult::taken || worker.deque.pop(job)) {
        set_urgent(worker, group_call && urgent_group_calls_);
        return StealResult::taken;
    }
    bool lost = bound == StealResult::lost;
    for (u32 i = 0; i + 1 < worker_count_; ++i) {
        WIMBLE_RACE_POINT();
        const StealResult result = workers_[worker.victims[i]].deque.steal(job);
        if (result == StealResult::taken) {
            bump(worker.stolen);
            set_urgent(worker, false);
            return StealResult::taken;
        }
        lost = lost || result == StealResult::lost;
    }
    return lost ? StealResult::lost : StealResult::empty;
}

// True when a job is found. If there is a counter, false when it reaches zero, otherwise false at shutdown when no job
// is left.
bool JobSystem::next_job(Worker& worker, JobCounter* counter, Job& job) {
    // A submitter woke this worker for its own job and that job has not been looked for yet.
    bool owes_search = false;
    bool spinning = false;
    u64 spin_start = 0;
    u32 pauses = 1;
    for (;;) {
        if (counter != nullptr && counter->done()) {
            // Returning without looking for a job. If the wake were not passed on, everyone would sleep while the job
            // waits in the queue.
            if (owes_search) {
                pass_wake_on(worker);
            }
            return false;
        }
        const StealResult result = search(worker, job);
        if (result == StealResult::taken) {
            // The job taken may not be the waker's job. If the one woken for this job had also looked and returned
            // empty, nobody would be responsible for the job left behind. Never dropping the debt is not enough: a
            // worker woken twice holds two debts as one. A worker without a debt does not do this scan.
            if (owes_search && worker.group->count.load(std::memory_order_relaxed) != 0) {
                wake_bound_sleeper(worker, *worker.group);
            }
            for (u32 i = 0; owes_search && i + 1 < worker_count_; ++i) {
                if (workers_[worker.victims[i]].deque.size() != 0) {
                    wake_sleeper(worker);
                    break;
                }
            }
            return true;
        }
        if (result == StealResult::empty) {
            // All queues were empty: someone else took the waker's job.
            owes_search = false;
            if (counter == nullptr && stopping_.load(std::memory_order_acquire) != 0 && leave_group(*worker.group)) {
                return false;
            }
        }

        const u64 now = platform::now_ns();
        if (!spinning) {
            spinning = true;
            spin_start = now;
            pauses = 1;
        }
        // If the race was lost it does not sleep even when the time is up: the debt would be forgotten if the last look
        // in sleep found another job.
        if (result == StealResult::lost || now - spin_start < spin_ns_) {
            // Scans pull in the cache lines of the ones working, so they get rarer and rarer.
            for (u32 i = 0; i < pauses && (counter == nullptr || !counter->done()); ++i) {
                cpu_relax();
            }
            pauses = pauses < max_pauses ? pauses * 2 : max_pauses;
            continue;
        }

        WIMBLE_ASSERT(!owes_search);
        const SleepResult slept = sleep(worker, counter, job);
        if (slept == SleepResult::job) {
            return true;
        }
        owes_search = slept == SleepResult::claimed;
        spinning = false;
    }
}

JobSystem::SleepResult JobSystem::sleep(Worker& worker, JobCounter* counter, Job& job) {
    const u64 bit = u64{1} << worker.index;
    // Read first: any later wake changes the value and the sleep does not start. Acquire pairs with the release in
    // wake_worker: if the raised value was read, the check below sees what the raiser wrote to the counter or to the
    // shutdown flag.
    const u32 seen = worker.wake_value.load(std::memory_order_acquire);
    WIMBLE_RACE_POINT();
    // Release: the read above comes before the increment of the submitter that takes the bit. Acquire: the job of a
    // wake passed on before this bit was set is seen.
    sleepers_.fetch_or(bit, std::memory_order_acq_rel);
    WIMBLE_RACE_POINT();
    bool finished = counter != nullptr && !counter->add_waiter(worker.index);
    // Pairs with the fence in try_submit_job and submit_batch.
    std::atomic_thread_fence(std::memory_order_seq_cst);
    WIMBLE_RACE_POINT();

    StealResult result = StealResult::empty;
    while (!finished) {
        finished = counter != nullptr ? counter->done() : stopping_.load(std::memory_order_acquire) != 0;
        if (finished) {
            break;
        }
        result = search(worker, job);
        if (result != StealResult::lost) {
            break;
        }
        cpu_relax();
    }

    if (!finished && result == StealResult::empty) {
        bump(worker.sleeps);
        worker.asleep.store(1, std::memory_order_relaxed);
        WIMBLE_RACE_POINT();
        platform::wait_on_address(worker.wake_value, seen);
        worker.asleep.store(0, std::memory_order_relaxed);
    }

    WIMBLE_RACE_POINT();
    // Acquire pairs with the fetch_and of the submitter that takes the bit: its job shows up in the next search.
    const bool claimed = (sleepers_.fetch_and(~bit, std::memory_order_acq_rel) & bit) == 0;
    if (result == StealResult::taken) {
        // The job found may not be the waker's job.
        if (claimed) {
            pass_wake_on(worker);
        }
        return SleepResult::job;
    }
    return claimed ? SleepResult::claimed : SleepResult::released;
}

// Wakes exactly one if any is asleep. Looks at the caller's L3 group first.
void JobSystem::wake_sleeper(Worker& waker) {
    u64 sleepers = sleepers_.load(std::memory_order_relaxed);
    while (sleepers != 0) {
        const u64 nearby = sleepers & waker.group_workers;
        const u32 target = static_cast<u32>(std::countr_zero(nearby != 0 ? nearby : sleepers));
        const u64 bit = u64{1} << target;
        WIMBLE_RACE_POINT();
        const u64 before = sleepers_.fetch_and(~bit, std::memory_order_acq_rel);
        if ((before & bit) != 0) {
            WIMBLE_RACE_POINT();
            wake_worker(waker, target);
            return;
        }
        sleepers = before;
    }
}

// The same among the workers of group only: the others do not see its jobs.
void JobSystem::wake_bound_sleeper(Worker& waker, const Group& group) {
    u64 sleepers = sleepers_.load(std::memory_order_relaxed) & group.workers;
    while (sleepers != 0) {
        const u32 target = static_cast<u32>(std::countr_zero(sleepers));
        const u64 bit = u64{1} << target;
        WIMBLE_RACE_POINT();
        const u64 before = sleepers_.fetch_and(~bit, std::memory_order_acq_rel);
        if ((before & bit) != 0) {
            WIMBLE_RACE_POINT();
            wake_worker(waker, target);
            return;
        }
        sleepers = before & group.workers;
    }
}

// A wake whose job was not looked for may have been for a job of the group or for any other.
void JobSystem::pass_wake_on(Worker& worker) {
    if (worker.group->count.load(std::memory_order_relaxed) != 0) {
        wake_bound_sleeper(worker, *worker.group);
    }
    wake_sleeper(worker);
}

void JobSystem::wake_worker(Worker& waker, u32 target) {
    std::atomic<u32>& wake_value = workers_[target].wake_value;
    wake_value.fetch_add(1, std::memory_order_release);
    WIMBLE_RACE_POINT();
    platform::wake_one(wake_value);
    bump(waker.wakes);
}

// --- parallel_for ---

struct JobSystem::RangeSet {
    JobSystem* system;
    RangeFunction function;
    const void* context;
    usize count;
    usize grain;
    JobCounter counter;
};

// [first, last) are part numbers. Submits the upper half and goes on with the lower half: thieves take the largest
// part. The halves are gathered and submitted together, so each does not pay for its own fence.
void JobSystem::run_chunks(RangeSet* set, usize first, usize last, u32 worker) {
    constexpr u32 max_halves = 16; // a single submission up to 65,536 parts
    Job halves[max_halves];
    u32 half_count = 0;
    while (last - first > 1) {
        const usize middle = first + (last - first) / 2;
        if (half_count == max_halves) {
            submit_batch(set->counter, halves, half_count);
            half_count = 0;
        }
        halves[half_count++] = make_job(&set->counter, [set, middle, last](u32 runner) {
            set->system->run_chunks(set, middle, last, runner);
        });
        last = middle;
    }
    if (half_count != 0) {
        submit_batch(set->counter, halves, half_count);
    }
    const usize begin = first * set->grain;
    const usize left = set->count - begin;
    set->function(set->context, begin, begin + (left < set->grain ? left : set->grain), worker);
}

void JobSystem::run_ranges(usize count, usize grain, RangeFunction function, const void* context) {
    const u32 worker = current_worker().index;
    if (count == 0) {
        return;
    }
    const usize step = grain != 0 ? grain : 1;
    const usize chunks = count / step + (count % step != 0 ? 1 : 0);
    RangeSet set{this, function, context, count, step, {}};
    run_chunks(&set, 0, chunks, worker);
    wait(set.counter);
}

// --- Calls on a whole group ---

struct JobSystem::GroupCall {
    JobSystem* system;
    RangeFunction function;
    const void* context;
    u32 group;
    JobCounter counter;
};

void JobSystem::spread_call(GroupCall* call, u32 first, u32 last, u32 worker) {
    while (last - first > 1) {
        const u32 middle = first + (last - first) / 2;
        submit_bound_job(call->group, make_job(&call->counter, [call, middle, last](u32 runner) {
            call->system->spread_call(call, middle, last, runner);
        }), true);
        last = middle;
    }
    call->function(call->context, first, last, worker);
}

void JobSystem::run_group(u32 group, RangeFunction function, const void* context) {
    Worker& worker = current_worker();
    WIMBLE_CHECK(group < group_count_ && groups_[group].worker_count != 0, "core group %u has no worker", group);
    const bool was_urgent = worker.urgent;
    const u32 count = groups_[group].worker_count;
    GroupCall call{this, function, context, group, {}};
    if (worker.group_index == group) {
        set_urgent(worker, urgent_group_calls_);
        spread_call(&call, 0, count, worker.index);
    } else {
        submit_bound_job(group, make_job(&call.counter, [target = &call, count](u32 runner) {
            target->system->spread_call(target, 0, count, runner);
        }), true);
    }
    wait(call.counter);
    set_urgent(worker, was_urgent);
}

// --- Information ---

JobSystem::Worker& JobSystem::current_worker() const {
    WIMBLE_CHECK(t_binding.system == this, "the calling thread is not a worker of this job system");
    return workers_[t_binding.index];
}

u32 JobSystem::worker_index() const {
    return current_worker().index;
}

u32 JobSystem::worker_group(u32 worker) const {
    WIMBLE_ASSERT(worker < worker_count_);
    return workers_[worker].group_index;
}

u32 JobSystem::worker_rank(u32 worker) const {
    WIMBLE_ASSERT(worker < worker_count_);
    return workers_[worker].rank;
}

u32 JobSystem::group_worker_count(u32 group) const {
    return group < group_count_ ? groups_[group].worker_count : 0;
}

u64 JobSystem::worker_mask(u32 worker) const {
    WIMBLE_ASSERT(worker < worker_count_);
    return workers_[worker].mask;
}

WorkerSnapshot JobSystem::snapshot(u32 worker) const {
    WIMBLE_ASSERT(worker < worker_count_);
    const Worker& source = workers_[worker];
    // Acquire pairs with the fetch_or in sleep: if the bit was seen, asleep cannot be left over from an earlier sleep,
    // and the counters the worker raised before sleeping are visible.
    const bool claimable = (sleepers_.load(std::memory_order_acquire) & (u64{1} << worker)) != 0;
    const bool asleep = source.asleep.load(std::memory_order_relaxed) != 0;
    WorkerSnapshot result;
    result.state = !asleep ? WorkerState::awake : claimable ? WorkerState::sleeping : WorkerState::waking;
    result.queued = source.deque.size();
    result.stats = {
        .executed = source.executed.load(std::memory_order_relaxed),
        .stolen = source.stolen.load(std::memory_order_relaxed),
        .executed_inline = source.executed_inline.load(std::memory_order_relaxed),
        .sleeps = source.sleeps.load(std::memory_order_relaxed),
        .wakes = source.wakes.load(std::memory_order_relaxed),
    };
    return result;
}

} // namespace wimble
