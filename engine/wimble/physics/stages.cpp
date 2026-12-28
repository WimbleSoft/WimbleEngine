#include "wimble/physics/stages.h"

#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/core/race_point.h"
#include "wimble/physics/storage.h"

namespace wimble::physics {

namespace {

// Kendi parçaları biten worker, başkasınınkilere bakmadan önce bu kadar bekler (yaklaşık 0,2 us). Dengeli aşama o
// sırada zaten biter; hemen bakmak ise çalışanların önbellek satırlarını çekerdi.
constexpr u32 pauses_before_stealing = 16;
// Yaklaşık 25 us. Bundan uzun bekleyen, büyük olasılıkla işletim sisteminin durdurduğu bir thread'i bekliyordur.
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
    // Tek worker parça parça ilerlemenin bedelini ödemez.
    const u32 step = worker_count_ == 1 && item_count != 0 ? item_count : items_per_part;
    const u32 part_count = item_count / step + (item_count % step != 0 ? 1u : 0u);
    WIMBLE_CHECK(part_count < (1u << part_bits), "stage has too many parts: %u", part_count);
    stages_[stage_count_] = {function, context, item_count, step, part_count, added_phase_};
    return stage_count_++;
}

void StageRunner::run(JobSystem& jobs) {
    for (u64& phase : phase_ns_) {
        phase = 0;
    }
    phase_ = no_phase;
    phase_start_ = platform::now_ns();
    yields_.store(0, std::memory_order_relaxed);
    // Sınırı aşan biletin üst biti imlece sığmaz, parçalar hiç ilerlemezdi. Burada içeride kimse yok, baştan başlanır.
    if (first_ticket_ + capacity_ >= ticket_limit) {
        first_ticket_ = 1;
        for (Cursor& cursor : cursors_) {
            cursor.next.store(0, std::memory_order_relaxed);
        }
    }
    // Önceki run'ın bütün worker'ları çıktı. Yeni işler bunları kuyruğun release'i üzerinden görür.
    open_.store(not_open, std::memory_order_relaxed);
    started_.store(0, std::memory_order_relaxed);

    // Worker başına bir iş. Yarılayarak yaydığı için çağıran yalnızca log2 kadar worker uyandırır. Hiçbir worker'a
    // geçmemiş iş, sondaki beklemede burada çalışıp kapanmış listeyi görür ve hemen döner; başlamış olan ise beklenir,
    // bu yüzden dönüşten sonra kimse içeride değildir.
    jobs.parallel_for(worker_count_, 1, [this](usize, usize, u32 worker) { work(worker); });

    first_ticket_ += stage_count_;
}

void StageRunner::work(u32 worker) {
    // İlk aşamayı ilk giren açar, belirli bir iş değil: kuyruk doluysa herhangi bir iş göndermenin içinde çalışır ve
    // sırası gelemeyecek olanı sonsuza kadar beklerdi.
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
        // Bilet acquire ile okundu, onu açanın yazdığı aşama görünür. Açılmış aşama bir daha değişmez.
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
            continue; // aşama bitti
        }
        u32 stolen = 0;
        for (u32 offset = 1; offset < worker_count_; ++offset) {
            stolen += run_parts(stage, ticket, (home + offset) % worker_count_, worker);
        }
        if (stolen != 0) {
            finish_parts(ticket, stolen, worker);
        }
        // Bütün parçalar alındı, bu aşamada yapacak iş kalmadı.
    }
    if (yields != 0) {
        yields_.fetch_add(yields, std::memory_order_relaxed);
    }
}

u64 StageRunner::wait_for_change(u64 ticket, u64& yields) const {
    for (u32 pauses = 0;; ++pauses) {
        // Acquire, open_from'daki release ile eşleşir: önceki aşamaların bütün yazdıkları görünür.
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

// owner'a ayrılan parçalardan alabildiklerini çalıştırır, sayısını döndürür.
//
// Alma relaxed'dır: tek görevi parçayı bir kişiye vermektir ve bunu CAS'ın bölünmezliği sağlar. Verinin sırasını
// open_ ve remaining_ kurar. Aşama bittiyse bütün imleçler onun biletinde sona gelmiş ya da ilerlemiştir; geç kalan
// worker'ın okuduğu değer eski olabilir, ama CAS her zaman son değere bakar ve başarısız olur.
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
        const u64 taken = (ticket << part_bits) | (part + 1);
        if (!next.compare_exchange_weak(seen, taken, std::memory_order_relaxed, std::memory_order_relaxed)) {
            continue;
        }
        WIMBLE_RACE_POINT();
        const u32 begin = part * stage.items_per_part;
        const u32 left = stage.item_count - begin;
        stage.function(stage.context, begin, begin + (left < stage.items_per_part ? left : stage.items_per_part),
                       worker);
        ++done;
        seen = next.load(std::memory_order_relaxed);
    }
    return done;
}

void StageRunner::finish_parts(u64 ticket, u32 done, u32 worker) {
    WIMBLE_RACE_POINT();
    // Release: bu worker'ın yazdıkları sıradakini açana görünür. Acquire: son bitiren herkesin yazdığını görür.
    // Aradaki her değişiklik RMW olduğundan zincir kopmaz.
    const u32 before = remaining_.fetch_sub(done, std::memory_order_acq_rel);
    WIMBLE_ASSERT(before >= done);
    if (before == done) {
        open_from(static_cast<u32>(ticket - first_ticket_) + 1, worker);
    }
}

// Yalnızca önceki aşamayı bitiren worker'da: açık aşama yokken başka kimse bu alanlara dokunmaz.
void StageRunner::open_from(u32 index, u32 worker) {
    // stage_count_, burada çalışan aşamanın eklemesiyle büyüyebilir.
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
        // Relaxed yeter: azaltacak olanlar önce aşağıdaki release'i görür.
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
    // İlk evre run'ın başından sayılır.
    if (phase_ != no_phase) {
        const u64 now = platform::now_ns();
        phase_ns_[phase_] += now - phase_start_;
        phase_start_ = now;
    }
    phase_ = phase;
}

} // namespace wimble::physics
