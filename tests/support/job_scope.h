#pragma once

#include "wimble/core/config.h"
#include "wimble/core/types.h"
#include "wimble/jobs/job_system.h"

namespace wimble::test {

// In slow builds the repeat counts are divided by this.
#if defined(WIMBLE_ASAN) || defined(_DEBUG)
inline constexpr u32 slow_divisor = 10;
#else
inline constexpr u32 slow_divisor = 1;
#endif

// A job system open for the whole test. If there is a deadlock, including one in the shutdown, the watchdog prints its
// state.
class JobScope {
public:
    explicit JobScope(const JobSystemDesc& desc);
    ~JobScope();
    JobScope(const JobScope&) = delete;
    JobScope& operator=(const JobScope&) = delete;

    JobSystem& operator*() { return system_; }
    JobSystem* operator->() { return &system_; }

    [[nodiscard]] bool is_asleep(u32 worker) const;
    // Waits without running jobs until all workers except the caller are asleep.
    void wait_until_others_sleep() const;
    [[nodiscard]] WorkerStats total_stats() const;

private:
    JobSystem system_;
};

} // namespace wimble::test
