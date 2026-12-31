#include "support/job_scope.h"

#include "support/test.h"
#include "wimble/core/log.h"

#include <thread>

namespace wimble::test {

namespace {

const char* state_name(WorkerState state) {
    switch (state) {
    case WorkerState::awake:
        return "awake";
    case WorkerState::sleeping:
        return "sleeping";
    case WorkerState::waking:
        return "waking";
    }
    return "?";
}

void report_job_system(const void* context) {
    const JobSystem& system = *static_cast<const JobSystem*>(context);
    log_error("job system: workers=%u", system.worker_count());
    for (u32 i = 0; i < system.worker_count(); ++i) {
        const WorkerSnapshot worker = system.snapshot(i);
        log_error("  worker %u: %s queued=%lld executed=%llu stolen=%llu inline=%llu sleeps=%llu wakes=%llu", i,
                  state_name(worker.state), worker.queued, worker.stats.executed, worker.stats.stolen,
                  worker.stats.executed_inline, worker.stats.sleeps, worker.stats.wakes);
    }
}

} // namespace

JobScope::JobScope(const JobSystemDesc& desc) {
    system_.init(desc);
    add_watchdog_report(report_job_system, &system_);
}

JobScope::~JobScope() {
    // The registration is removed afterwards so that a deadlock in the shutdown is reported too. If the watchdog writes
    // its report exactly while the shutdown ends it can read memory that was given back, but that run is about to end
    // the process anyway.
    system_.shutdown();
    remove_watchdog_report(&system_);
}

bool JobScope::is_asleep(u32 worker) const {
    return system_.snapshot(worker).state == WorkerState::sleeping;
}

void JobScope::wait_until_others_sleep() const {
    const u32 self = system_.worker_index();
    for (u32 i = 0; i < system_.worker_count(); ++i) {
        while (i != self && !is_asleep(i)) {
            std::this_thread::yield();
        }
    }
}

WorkerStats JobScope::total_stats() const {
    WorkerStats total{};
    for (u32 i = 0; i < system_.worker_count(); ++i) {
        const WorkerStats stats = system_.snapshot(i).stats;
        total.executed += stats.executed;
        total.stolen += stats.stolen;
        total.executed_inline += stats.executed_inline;
        total.sleeps += stats.sleeps;
        total.wakes += stats.wakes;
    }
    return total;
}

} // namespace wimble::test
