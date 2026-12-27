#pragma once

#include "wimble/core/config.h"
#include "wimble/core/types.h"
#include "wimble/jobs/job_system.h"

namespace wimble::test {

// Yavaş derlemelerde tekrar sayıları buna bölünür.
#if defined(WIMBLE_ASAN) || defined(_DEBUG)
inline constexpr u32 slow_divisor = 10;
#else
inline constexpr u32 slow_divisor = 1;
#endif

// Test boyunca açık bir job system. Kilitlenme olursa, kapanıştaki de dahil, gözcü durumunu yazar.
class JobScope {
public:
    explicit JobScope(const JobSystemDesc& desc);
    ~JobScope();
    JobScope(const JobScope&) = delete;
    JobScope& operator=(const JobScope&) = delete;

    JobSystem& operator*() { return system_; }
    JobSystem* operator->() { return &system_; }

    [[nodiscard]] bool is_asleep(u32 worker) const;
    // Çağıran dışındaki bütün worker'lar uyuyana kadar iş çalıştırmadan bekler.
    void wait_until_others_sleep() const;
    [[nodiscard]] WorkerStats total_stats() const;

private:
    JobSystem system_;
};

} // namespace wimble::test
