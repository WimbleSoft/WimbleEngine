#pragma once

#include "wimble/core/types.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/body.h"
#include "wimble/physics/contacts.h"
#include "wimble/physics/joints.h"
#include "wimble/physics/solver_body.h"
#include "wimble/physics/solver_contact.h"
#include "wimble/physics/solver_joint.h"
#include "wimble/physics/sort.h"
#include "wimble/physics/stages.h"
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
    // Ondan bir önceki adımın sonundaki durum, çizim ikisinin arasını tamamlar. Gövdenin geçmişi yoksa state ile aynı.
    [[nodiscard]] BodyState previous_state(BodyId id) const;
    // Sabit gövdeye verilemez.
    void set_velocity(BodyId id, Vec3 linear, Vec3 angular);

    // Gövdelerden en az biri hareketli olmalı. Yer yoksa ya da iki gövdede birden boş renk kalmadıysa geçersiz kimlik
    // döner; gövde başına 16 ekleme kadar renk hep vardır. Gövdesi silinen eklem de silinir.
    JointId create_joint(const SphericalDesc& desc);
    JointId create_joint(const HingeDesc& desc);
    void destroy_joint(JointId id);
    [[nodiscard]] bool is_joint_valid(JointId id) const { return bodies_ != nullptr && joints_.is_valid(id); }

    // step_dt kadar ilerletir. jobs'un bir worker'ından çağrılır.
    void step(JobSystem& jobs);

    // Yaşayan gövdelerin konum, dönüş ve hız bitleri, gövde numarası sırasıyla.
    [[nodiscard]] u64 state_hash() const;
    [[nodiscard]] const StepStats& stats() const { return stats_; }
    [[nodiscard]] const ContactSet& contacts() const { return contacts_; }

private:
    friend struct WorldTesting;
    struct SolverStages;

    // Aşama sürelerinin toplandığı evreler. new_pairs ve colors yalnızca tek parçalı aşama içerir.
    enum Phase : u32 {
        phase_tree,
        phase_pairs,
        phase_new_pairs,
        phase_fill_pairs,
        phase_contacts,
        phase_colors,
        phase_color_changes,
        phase_prepare,
        phase_joints,
        phase_solve,
        phase_finish,
        phase_count,
    };
    static_assert(phase_count <= StageRunner::max_phases);

    struct alignas(64) WorkerData {
        u32 new_pair_next; // new_pairs_ içinde bu worker'a ayrılmış parçanın boş kısmı
        u32 new_pair_end;
        u32 moved_shapes;
        u32 manifolds;
        u32 reused_manifolds;
        u32 points;
    };

    // Aynı aşamada çözülen ardışık temas ya da eklem grupları: ya tek büyük renk ya da birkaç küçük renk. Küçükler tek
    // parçada, renk sırasıyla çözülür; her biri için bütün worker'ları beklemek çözmekten uzun sürerdi.
    struct SolverRun {
        World* world;
        u32 first_batch;
        u32 batch_count;
        u32 first_color;
        u32 end_color;
        u32 part_batches; // single_part değilse bir parçanın boyu
        bool single_part;
    };

    template <void (World::*Function)(u32 begin, u32 end, u32 worker)>
    static void stage(void* context, u32 begin, u32 end, u32 worker) {
        (static_cast<World*>(context)->*Function)(begin, end, worker);
    }

    // Aralıkları worker'lara dağıtılan aşamalar.
    void find_pairs(u32 begin, u32 end, u32 worker);
    void fill_new_pairs(u32 begin, u32 end, u32 worker);
    void collide_pairs(u32 begin, u32 end, u32 worker); // sekizer çiftlik öbekler
    void gather_color_changes(u32 begin, u32 end, u32 worker); // changed_ kelimeleri
    void finish_bodies(u32 begin, u32 end, u32 worker);
    // Tek parçalı aşamalar. Sonrakilerin boyu bunların sonucuna bağlıdır, listeye onları kendileri ekler.
    void update_pairs(u32, u32, u32);
    void number_new_pairs(u32, u32, u32);
    void remove_ended_pairs(u32, u32, u32);
    void update_colors(u32, u32, u32);
    void update_moving_tree(u32, u32, u32);

    void collect_moved_shapes();
    void push_new_pair(WorkerData& data, u64 key);
    [[nodiscard]] u32 choose_new_pairs(u32 count);
    void add_contact_stages();
    void retry_overflow();
    [[nodiscard]] bool evict_dynamic_manifold(u32& end);
    void add_run(SolverRun* runs, u32& run_count, u32 color, u32 first_batch, u32 batch_count, bool splittable);
    void add_solver_stages();
    // Bağlantı noktaları gövdelerin kökünde verilir.
    JointId add_joint(Joint& joint, BodyId a, BodyId b);
    void add_moving_tree_build();
    [[nodiscard]] Aabb shape_box(const Shape& shape, const BodyRecord& record) const;
    [[nodiscard]] bool is_dynamic(u32 body) const { return bodies_[body].type == BodyType::dynamic; }

    [[nodiscard]] const BodyRecord* records() const { return records_[current_]; }
    [[nodiscard]] BodyState state_in(const BodyRecord* copy, BodyId id) const;

    WorldDesc desc_;
    Arena memory_;
    f32 substep_dt_ = 0.0f;
    u32 worker_count_ = 0; // bu adımın
    u32 current_ = 0; // son biten adımın kopyası
    BodyRecord* records_[3] = {};
    Body* bodies_ = nullptr;
    IndexPool body_pool_;
    Shape* shapes_ = nullptr;
    Aabb* fat_boxes_ = nullptr; // şekil başına, ağaçtaki kutu
    IndexPool shape_pool_;
    u32* awake_bodies_ = nullptr; // hareketli ve kinematik
    u32 awake_count_ = 0;
    u32* solver_index_ = nullptr; // gövde başına: awake_bodies_ içindeki yeri + 1, sabit gövdede 0

    SolverBodies solver_{}; // adım başında doldurulur
    SolverBody* solver_bodies_ = nullptr;
    BodyInertia* inertias_ = nullptr;
    WorldInertia* gyroscopic_inertias_ = nullptr;
    u8* gyroscopic_lanes_ = nullptr;
    ContactSources contact_sources_{}; // adım başında doldurulur
    void* batches_ = nullptr; // ContactBatch<f32x8> ya da testte ContactBatch<f32x8_ref>
    SolverRun runs_[ContactSet::color_count] = {};
    u32 run_count_ = 0;
    u32 color_first_batch_[ContactSet::color_count] = {};
    JointSet joints_;
    JointSources joint_sources_{}; // adım başında doldurulur
    void* joint_batches_ = nullptr; // JointBatch<W>, W batches_'inkiyle aynı
    SolverRun joint_runs_[JointSet::color_count] = {};
    u32 joint_run_count_ = 0;
    bool reference_solver_ = false;

    BoxTree static_tree_;
    BoxTree moving_tree_;
    u32 moved_since_build_ = 0;

    ContactSet contacts_;
    u32 overflow_cursor_ = 0; // taşma kümesinde rengi yeniden aranacak ilk yer
    AtomicBits moved_; // kutusu değişen, sonraki adımda çifti aranacak şekiller
    AtomicBits searched_; // bu adımda çifti aranan şekiller
    AtomicBits ended_; // kutuları ayrılan çiftler
    AtomicBits changed_; // yüzeyi doğan ya da kaybolan, çözücüde henüz yer bulamayan çiftler
    ColorRequest* color_changes_ = nullptr; // changed_ içindekiler, numara sırasıyla
    u32* color_change_first_ = nullptr; // changed_ kelimesinin color_changes_ içindeki ilk yeri
    u32 color_change_count_ = 0;
    u32* shape_list_ = nullptr; // searched_ içindekiler, numara sırasıyla
    u32 searched_count_ = 0;
    // Çift arama sürerken yeni çiftler, öncesinde ve adımın sonunda ağaç kurulumunun çalışma alanı.
    u64* new_pairs_ = nullptr;
    u64* sort_scratch_ = nullptr;
    u32 new_pair_capacity_ = 0;
    u32 new_pair_count_ = 0;
    KeySort new_pair_sort_;
    ContactSet::NewPairs reserved_pairs_{};
    WorkerData* workers_ = nullptr;
    alignas(64) std::atomic<u32> new_pair_cursor_{0};
    std::atomic<u32> new_pair_overflow_{0};

    alignas(64) StepStats stats_{};
    StageRunner runner_;
};

} // namespace wimble::physics
