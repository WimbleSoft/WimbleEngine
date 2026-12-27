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

// Bir kez kurulur, bellek ayırmadan tekrar tekrar çalışır:
// init, add_task ve add_dependency çağrıları, build, sonra istenen sayıda run.
class TaskGraph {
public:
    TaskGraph() = default;
    TaskGraph(const TaskGraph&) = delete;
    TaskGraph& operator=(const TaskGraph&) = delete;

    // Bellek arenadan alınır ve graf kullanıldıkça geçerli kalmalıdır. Yetmezse false.
    [[nodiscard]] bool init(Arena& arena, u32 max_tasks, u32 max_dependencies);
    // Sınırı aşan ekleme WIMBLE_CHECK.
    TaskId add_task(TaskFunction function, void* context);
    // after, before bitmeden başlamaz.
    void add_dependency(TaskId before, TaskId after);
    // Döngü varsa WIMBLE_CHECK.
    void build();

    // system'in worker'larından çağrılır, bir işin içinden de olabilir. Bütün düğümler bitince döner.
    // Aynı graf aynı anda iki kez çalıştırılırsa WIMBLE_CHECK.
    void run(JobSystem& system);

private:
    static constexpr u32 none = 0xFFFFFFFF;

    // Farklı worker'lar farklı düğümlerin sayaçlarını azaltır, her düğüm kendi satırında.
    struct alignas(64) Task {
        TaskFunction function = nullptr;
        void* context = nullptr;
        std::atomic<u32> pending{0}; // bitmemiş öncüller
        u32 predecessor_count = 0;
        u32 first_successor = 0; // successors_ içinde
        u32 successor_count = 0;
        u32 next_ready = none; // yalnızca düğümü hazır bulan thread kullanır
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
