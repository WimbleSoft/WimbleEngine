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

// wait başka işleri aynı yığında çalıştırır, iç içe beklemeler için pay bırakılır. Yalnızca adres ayrılır.
constexpr usize worker_stack_bytes = 4 * mib;

// Taramalar arasındaki en uzun bekleme, yaklaşık 0,8 us.
constexpr u32 max_pauses = 64;

struct ThreadBinding {
    const JobSystem* system;
    u32 index;
};

constinit thread_local ThreadBinding t_binding{nullptr, invalid_worker};

// Yalnızca sahibi artırır, bu yüzden kilitli bir işlem gerekmez.
void bump(std::atomic<u64>& counter) {
    counter.store(counter.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
}

#if defined(WIMBLE_ASSERTS)
// Bir worker'ın yığınındaki bitmemiş işler, en üstteki başta. Her halka, işi çağıran fonksiyonun yığınında durur.
struct RunningJob {
    const JobCounter* counter; // null olabilir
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

    // Uyandıranlar artırır, yalnızca sahibi bu adreste uyur.
    alignas(64) std::atomic<u32> wake_value{0};
    std::atomic<u32> asleep{0}; // yalnızca snapshot için

    alignas(64) std::atomic<u64> executed{0};
    std::atomic<u64> stolen{0};
    std::atomic<u64> executed_inline{0};
    std::atomic<u64> sleeps{0};
    std::atomic<u64> wakes{0};
#if defined(WIMBLE_ASSERTS)
    const RunningJob* running = nullptr; // yalnızca sahibi kullanır
#endif

    // Kurulumdan sonra değişmez.
    alignas(64) JobSystem* system = nullptr;
    u64 group_workers = 0; // aynı L3 grubundaki worker'ların bitleri
    u64 mask = 0;
    u32 index = 0;
    u8 victims[max_workers] = {}; // çalma sırası, önce aynı grup
    platform::Thread thread;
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
    const usize total_bytes = worker_bytes + count * queue_bytes;
    check_memory(storage_.init({.tag = MemoryTag::jobs, .reserve_bytes = total_bytes}), MemoryTag::jobs, total_bytes);
    u8* const memory = static_cast<u8*>(storage_.alloc(total_bytes, alignof(Worker)));
    check_memory(memory != nullptr, MemoryTag::jobs, total_bytes);

    workers_ = reinterpret_cast<Worker*>(memory);
    worker_count_ = count;
    spin_ns_ = desc.spin_ns;
    sleepers_.store(0, std::memory_order_relaxed);
    stopping_.store(0, std::memory_order_relaxed);

    for (u32 i = 0; i < count; ++i) {
        Worker* const worker = new (&workers_[i]) Worker;
        worker->deque.init(reinterpret_cast<JobDeque::Slot*>(memory + worker_bytes + i * queue_bytes),
                           desc.queue_capacity);
        worker->system = this;
        worker->mask = placements[i].mask;
        worker->index = i;
        // Her worker taramaya kendisinden sonrakinden başlar, hırsızlar aynı kuyruğa yığılmaz.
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

    t_binding = {this, 0};
    caller_mask_ = desc.pin_workers ? bind_current_thread(workers_[0].mask) : 0;
    // Thread'ler diğer kuyruklara bakar, hepsi kurulduktan sonra başlar.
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
        } else if (result == StealResult::empty) {
            break;
        } else {
            cpu_relax();
        }
    }

    // Buradan sonra bu kuyruğa kimse iş ekleyemez: yalnızca bu thread ekler ve artık iş çalıştırmaz. Hâlâ çalışan
    // işlerin gönderdikleri kendi worker'larının kuyruğundadır, o worker kuyruğu boşalmadan çıkmaz.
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
    WIMBLE_ASSERT(sleepers_.load(std::memory_order_relaxed) == 0);

    if (caller_mask_ != 0) {
        (void)bind_current_thread(caller_mask_);
    }
    t_binding = {nullptr, invalid_worker};
    workers_ = nullptr;
    worker_count_ = 0;
    storage_.destroy();
}

void JobSystem::worker_main(void* argument) {
    Worker& worker = *static_cast<Worker*>(argument);
    JobSystem& system = *worker.system;
    t_binding = {&system, worker.index};
    if (worker.mask != 0) {
        (void)bind_current_thread(worker.mask);
    }
    Job job;
    while (system.next_job(worker, nullptr, job)) {
        system.execute(worker, job);
    }
}

// --- Gönderme ve bekleme ---

void JobSystem::submit_job(Job& job) {
    if (try_submit_job(job)) {
        return;
    }
    // Sayaca hiç girmez: iş, gönderen dönmeden biter.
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
    // İş yayınlandığı anda bitebilir, sayaç önce artar.
    if (job.counter != nullptr) {
        job.counter->add();
    }
    worker.deque.push(job);
    WIMBLE_RACE_POINT();
    // sleep'teki çitle eşleşir: ya burada uyuyanın biti görülür ya da uyuyan son denetimde bu işi görür.
    std::atomic_thread_fence(std::memory_order_seq_cst);
    if (sleepers_.load(std::memory_order_relaxed) != 0) {
        wake_sleeper(worker);
    }
    return true;
}

// Uyku protokolü try_submit_job'daki gibi: önce sayaç, sonra kuyruk, çit, uyuyanlar. Çit bütün işler için bir kez.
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
    // Sığmayanlar sayaca girdi, bu yüzden submit_job'dakinin tersine execute ile biter.
    for (; pushed < count; ++pushed) {
        bump(worker.executed_inline);
        execute(worker, jobs[pushed]);
    }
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
    // Azaltmadan önce: wait'ten dönen thread bu işi sayılmış görür.
    bump(worker.executed);
    if (counter != nullptr) {
        WIMBLE_RACE_POINT();
        const u32 waiter = counter->complete();
        // Sayaç artık yok olmuş olabilir. Uyandırma adresi sistemin belleğinde, bekleyen çoktan dönmüşse
        // artırmanın tek etkisi sebepsiz bir uyanmadır.
        WIMBLE_RACE_POINT();
        if (waiter != 0) {
            wake_worker(worker, waiter - 1);
        }
    }
}

// --- İş arama ve uyuma ---

StealResult JobSystem::search(Worker& worker, Job& job) {
    if (worker.deque.pop(job)) {
        return StealResult::taken;
    }
    bool lost = false;
    for (u32 i = 0; i + 1 < worker_count_; ++i) {
        WIMBLE_RACE_POINT();
        const StealResult result = workers_[worker.victims[i]].deque.steal(job);
        if (result == StealResult::taken) {
            bump(worker.stolen);
            return StealResult::taken;
        }
        lost = lost || result == StealResult::lost;
    }
    return lost ? StealResult::lost : StealResult::empty;
}

// İş bulunca true. counter varsa sayaç sıfırlanınca, yoksa kapanışta iş kalmayınca false.
bool JobSystem::next_job(Worker& worker, JobCounter* counter, Job& job) {
    // Bir gönderen bu worker'ı kendi işi için uyandırdı ve o iş henüz aranmadı.
    bool owes_search = false;
    bool spinning = false;
    u64 spin_start = 0;
    u32 pauses = 1;
    for (;;) {
        if (counter != nullptr && counter->done()) {
            // İş aranmadan dönülüyor. Uyandırma başkasına devredilmezse iş kuyrukta beklerken herkes uyurdu.
            if (owes_search) {
                wake_sleeper(worker);
            }
            return false;
        }
        const StealResult result = search(worker, job);
        if (result == StealResult::taken) {
            // Alınan iş, uyandıranın işi olmayabilir. Bu iş için uyandırılan da arayıp boş dönmüşse geride kalan
            // işten kimse sorumlu olmazdı. Borcu hiç düşürmemek yetmez: iki kez uyandırılan worker iki borcu
            // tek borç olarak tutar. Borcu olmayan bu taramayı yapmaz.
            for (u32 i = 0; owes_search && i + 1 < worker_count_; ++i) {
                if (workers_[worker.victims[i]].deque.size() != 0) {
                    wake_sleeper(worker);
                    break;
                }
            }
            return true;
        }
        if (result == StealResult::empty) {
            // Bütün kuyruklar boştu: uyandıranın işini başkası almıştır.
            owes_search = false;
            if (counter == nullptr && stopping_.load(std::memory_order_acquire) != 0) {
                return false;
            }
        }

        const u64 now = platform::now_ns();
        if (!spinning) {
            spinning = true;
            spin_start = now;
            pauses = 1;
        }
        // Yarış kaybedildiyse süre dolsa da uyunmaz: sleep'in son bakışı başka bir iş bulursa borç unutulurdu.
        if (result == StealResult::lost || now - spin_start < spin_ns_) {
            // Taramalar çalışanların önbellek satırlarını çeker, bu yüzden giderek seyrekleşir.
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
    // Önce okunur: sonra gelen her uyandırma değeri değiştirir ve uyku başlamaz. Acquire, wake_worker'daki
    // release ile eşleşir: artmış değer okunduysa aşağıdaki denetim, artıranın sayaca ya da kapanış bayrağına
    // yazdığını görür.
    const u32 seen = worker.wake_value.load(std::memory_order_acquire);
    WIMBLE_RACE_POINT();
    // Release: yukarıdaki okuma, biti alan gönderenin artırmasından önce gelir. Acquire: bu bit konmadan önce
    // devredilmiş bir uyandırmanın işi görülür.
    sleepers_.fetch_or(bit, std::memory_order_acq_rel);
    WIMBLE_RACE_POINT();
    bool finished = counter != nullptr && !counter->add_waiter(worker.index);
    // try_submit_job ve submit_batch'teki çitle eşleşir.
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
    // Acquire, biti alan gönderenin fetch_and'iyle eşleşir: onun işi sonraki aramada görünür.
    const bool claimed = (sleepers_.fetch_and(~bit, std::memory_order_acq_rel) & bit) == 0;
    if (result == StealResult::taken) {
        // Bulunan iş, uyandıranın işi olmayabilir.
        if (claimed) {
            wake_sleeper(worker);
        }
        return SleepResult::job;
    }
    return claimed ? SleepResult::claimed : SleepResult::released;
}

// Uyuyan varsa tam birini uyandırır. Önce çağıranın L3 grubuna bakar.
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

// [first, last) parça numaralarıdır. Üst yarıyı gönderir, alt yarıyla sürer: hırsızlar en büyük parçayı alır.
// Yarılar toplanıp birlikte gönderilir, her biri ayrı bir çit ödemez.
void JobSystem::run_chunks(RangeSet* set, usize first, usize last, u32 worker) {
    constexpr u32 max_halves = 16; // 65.536 parçaya kadar tek gönderim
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

// --- Bilgi ---

JobSystem::Worker& JobSystem::current_worker() const {
    WIMBLE_CHECK(t_binding.system == this, "the calling thread is not a worker of this job system");
    return workers_[t_binding.index];
}

u32 JobSystem::worker_index() const {
    return current_worker().index;
}

u64 JobSystem::worker_mask(u32 worker) const {
    WIMBLE_ASSERT(worker < worker_count_);
    return workers_[worker].mask;
}

WorkerSnapshot JobSystem::snapshot(u32 worker) const {
    WIMBLE_ASSERT(worker < worker_count_);
    const Worker& source = workers_[worker];
    // Acquire, sleep'teki fetch_or ile eşleşir: bit görüldüyse asleep önceki uykudan kalmış olamaz ve
    // worker'ın uyumadan önce artırdığı sayaçlar görünür.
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
