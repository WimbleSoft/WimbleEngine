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
    u32 worker_count = 0; // çağıran thread dahil, 0 ise sürecin mantıksal çekirdek sayısı
    u32 queue_capacity = 4096; // worker başına, ikinin kuvveti
    u64 spin_ns = 20'000; // iş bulamayan worker uyumadan önce bu kadar döner
    bool pin_workers = true;
};

// Kurulumdan beri toplam.
struct WorkerStats {
    u64 executed; // satır içi çalıştırılanlar dahil
    u64 stolen;
    u64 executed_inline; // kuyruk dolu olduğu için gönderen thread'de
    u64 sleeps;
    u64 wakes; // bu worker'ın yaptığı uyandırma çağrıları
};

enum class WorkerState : u8 {
    awake,
    sleeping,
    waking, // bir gönderen uyandırdı, henüz uyanmadı
};

struct WorkerSnapshot {
    WorkerState state;
    i64 queued;
    WorkerStats stats;
};

// init'i çağıran thread 0. worker olur, shutdown'ı da o çağırır. submit, wait ve parallel_for yalnızca bu
// sistemin worker'larından çağrılır, başka thread WIMBLE_CHECK ile durur.
//
// Kuyruk doluysa iş submit'in içinde çalışır. Bu yüzden gönderen, işin ihtiyaç duyduğu bir kilidi tutamaz ve iş,
// gönderenin sonradan yapacağı bir şeyi bekleyemez.
//
// Bir iş yalnızca kendi gönderdiği işleri ve onların gönderdiklerini bekler, başka bağımlılıklar TaskGraph ile
// kurulur. wait başka işleri aynı yığında çalıştırır; onlardan biri altta askıda duran bir işi beklerse ikisi de
// bitmez. Denetimli derlemede bu, assert ile durur.
class JobSystem {
public:
    static constexpr u32 max_workers = 64;

    JobSystem() = default;
    ~JobSystem();
    JobSystem(const JobSystem&) = delete;
    JobSystem& operator=(const JobSystem&) = delete;

    // Bellek yetmezse WIMBLE_CHECK.
    void init(const JobSystemDesc& desc);
    // Gönderilmiş bütün işler, onların gönderdikleri de dahil, bitince döner. Bir işin içinden çağrılamaz.
    void shutdown();

    // function(u32 worker). Kopyalanarak saklanır. counter null olabilir.
    template <class F>
    void submit(JobCounter* counter, const F& function) {
        Job job = make_job(counter, function);
        submit_job(job);
    }

    // Kuyruk doluysa false döner ve iş gönderilmemiş olur.
    template <class F>
    [[nodiscard]] bool try_submit(JobCounter* counter, const F& function) {
        return try_submit_job(make_job(counter, function));
    }

    void wait(JobCounter& counter);

    // function(usize begin, usize end, u32 worker). Hepsi bitince döner. Parçalar her zaman
    // [k * grain, min((k + 1) * grain, count)) aralıklarıdır, worker sayısına ve zamanlamaya bağlı değildir.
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
    // Çağıran thread'in numarası.
    [[nodiscard]] u32 worker_index() const;
    // Bağlama kapalıysa 0.
    [[nodiscard]] u64 worker_mask(u32 worker) const;
    // Her thread'den, init ile shutdown arasında.
    [[nodiscard]] WorkerSnapshot snapshot(u32 worker) const;

private:
    struct Worker;
    struct RangeSet;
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
    // İşlerin hepsi counter'ı taşır. Kuyruğa sığmayanlar burada çalışır.
    void submit_batch(JobCounter& counter, Job* jobs, u32 count);
    void run_ranges(usize count, usize grain, RangeFunction function, const void* context);
    void run_chunks(RangeSet* set, usize first, usize last, u32 worker);

    [[nodiscard]] Worker& current_worker() const;
    static void call_function(Worker& worker, Job& job);
    void execute(Worker& worker, Job& job);
    [[nodiscard]] StealResult search(Worker& worker, Job& job);
    [[nodiscard]] bool next_job(Worker& worker, JobCounter* counter, Job& job);
    [[nodiscard]] SleepResult sleep(Worker& worker, JobCounter* counter, Job& job);
    void wake_sleeper(Worker& waker);
    void wake_worker(Worker& waker, u32 target);

    Worker* workers_ = nullptr;
    u32 worker_count_ = 0;
    u64 spin_ns_ = 0;
    u64 caller_mask_ = 0; // 0. worker'ın bağlanmadan önceki maskesi
    Arena storage_;

    // Uyuyan ya da uyumak üzere olan her worker için bir bit. Biti silen gönderen, o worker'ı uyandırmakla yükümlüdür.
    alignas(64) std::atomic<u64> sleepers_{0};
    alignas(64) std::atomic<u32> stopping_{0};
};

} // namespace wimble
