#pragma once

#include "wimble/core/types.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/body.h"
#include "wimble/physics/contacts.h"
#include "wimble/physics/storage.h"
#include "wimble/physics/tree.h"
#include "wimble/physics/types.h"

#include <atomic>

namespace wimble::physics {

// step dışındaki değiştiren çağrılar yalnızca adımlar arasında ve tek thread'den yapılır.
class World {
public:
    World() = default;
    ~World() { destroy(); }
    World(const World&) = delete;
    World& operator=(const World&) = delete;

    // Bütün belleği bir kez ayırır, yetmezse WIMBLE_CHECK. Gereken işlemci komutları yoksa da durur.
    void init(const WorldDesc& desc);
    void destroy();

    // Üst sınırlardan biri doluysa geçersiz kimlik döner ve dünya değişmez. Bozuk tanımda WIMBLE_CHECK.
    BodyId create_body(const BodyDesc& desc);
    void destroy_body(BodyId id);
    [[nodiscard]] bool is_valid(BodyId id) const;
    // Son biten adımın sonundaki durum.
    [[nodiscard]] BodyState state(BodyId id) const;
    // Sabit gövdeye verilemez.
    void set_velocity(BodyId id, Vec3 linear, Vec3 angular);

    // step_dt kadar ilerletir. jobs'un bir worker'ından çağrılır.
    void step(JobSystem& jobs);

    // Yaşayan gövdelerin konum, dönüş ve hız bitleri, gövde numarası sırasıyla.
    [[nodiscard]] u64 state_hash() const;
    [[nodiscard]] const StepStats& stats() const { return stats_; }
    [[nodiscard]] const ContactSet& contacts() const { return contacts_; }

private:
    using RangeFunction = void (World::*)(usize begin, usize end, u32 worker);

    struct alignas(64) WorkerData {
        u32 new_pair_next; // new_pairs_ içinde bu worker'a ayrılmış parçanın boş kısmı
        u32 new_pair_end;
        u32 moved_shapes;
        u32 manifolds;
        u32 reused_manifolds;
        u32 points;
    };

    void run(JobSystem& jobs, u32 count, u32 grain, RangeFunction function);

    // Aralıkları worker'lara dağıtılan aşamalar.
    void find_pairs(usize begin, usize end, u32 worker);
    void collide_pairs(usize begin, usize end, u32 worker);
    void begin_bodies(usize begin, usize end, u32 worker);
    void integrate_velocities(usize begin, usize end, u32 worker);
    void integrate_positions(usize begin, usize end, u32 worker);
    void finish_bodies(usize begin, usize end, u32 worker);

    void update_pairs(JobSystem& jobs);
    void update_contacts(JobSystem& jobs);
    void move_bodies(JobSystem& jobs);
    void push_new_pair(WorkerData& data, u64 key);
    void add_new_pairs(u32 count);
    void build_static_tree();
    void build_moving_tree();
    [[nodiscard]] Aabb shape_box(const Shape& shape, const BodyRecord& record) const;

    [[nodiscard]] const BodyRecord* records() const { return records_[current_]; }

    WorldDesc desc_;
    Arena memory_;
    f32 substep_dt_ = 0.0f;
    u32 current_ = 0; // son biten adımın kopyası
    BodyRecord* records_[3] = {};
    Body* bodies_ = nullptr;
    IndexPool body_pool_;
    Shape* shapes_ = nullptr;
    Aabb* fat_boxes_ = nullptr; // şekil başına, ağaçtaki kutu
    IndexPool shape_pool_;
    u32* awake_bodies_ = nullptr; // hareketli ve kinematik, çözücü gövdesi bir fazlasında
    u32 awake_count_ = 0;
    SolverBody* solver_bodies_ = nullptr;

    BoxTree static_tree_;
    BoxTree moving_tree_;
    bool static_tree_dirty_ = false;
    bool moving_tree_dirty_ = false;
    u32 moved_since_build_ = 0;

    ContactSet contacts_;
    AtomicBits moved_; // çifti yeniden aranacak şekiller
    AtomicBits ended_; // kutuları ayrılan çiftler
    u32* shape_list_ = nullptr;
    u64* new_pairs_ = nullptr;
    u64* sort_scratch_ = nullptr;
    u32 new_pair_capacity_ = 0;
    WorkerData* workers_ = nullptr;
    alignas(64) std::atomic<u32> new_pair_cursor_{0};
    std::atomic<u32> new_pair_overflow_{0};

    alignas(64) StepStats stats_{};
    u64 parallel_ns_ = 0;
};

} // namespace wimble::physics
