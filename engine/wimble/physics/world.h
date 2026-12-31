#pragma once

#include "wimble/core/types.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/body.h"
#include "wimble/physics/contacts.h"
#include "wimble/physics/events.h"
#include "wimble/physics/joints.h"
#include "wimble/physics/query.h"
#include "wimble/physics/requests.h"
#include "wimble/physics/sleep.h"
#include "wimble/physics/solver_body.h"
#include "wimble/physics/solver_contact.h"
#include "wimble/physics/solver_joint.h"
#include "wimble/physics/sort.h"
#include "wimble/physics/stages.h"
#include "wimble/physics/storage.h"
#include "wimble/physics/sweep.h"
#include "wimble/physics/tiles.h"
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
    // Sabit gövdeye verilemez. Uyuyanı uyandırır.
    void set_velocity(BodyId id, Vec3 linear, Vec3 angular);

    // Malzeme tablosu, 0'dan max_materials - 1'e. init hepsini varsayılana çevirir: 0,6 sürtünme, 0 sekme. Değişiklik
    // sonraki adımda var olan temaslara da uygulanır. Uyuyanı uyandırmaz: tablodaki bir sayı bütün haritayı uyandırırdı,
    // uyuyan yenisini uyanınca görür.
    void set_material(u8 number, const Material& value);
    // Gövdenin bütün şekillerinin numarasını değiştirir. Onu ve ona değenleri uyandırır. Kendi üçgenleri malzeme taşıyan
    // modelde etkisi yoktur.
    void set_body_material(BodyId id, u8 number);

    // Yarım saniye duran, birbirine değen ya da ekli cisimler birlikte uyur. Uyanma da birliktedir ve sonraki step'in
    // içinde olur; max_awake doluysa yer açılınca.
    void wake(BodyId id);
    // Sabit gövde hiç uyanık değildir, kinematik gövde hep uyanıktır.
    [[nodiscard]] bool is_awake(BodyId id) const;
    [[nodiscard]] u32 awake_count() const { return awake_count_; }

    // Gövdelerden en az biri hareketli olmalı. Yer yoksa ya da iki gövdede birden boş renk kalmadıysa geçersiz kimlik
    // döner; gövde başına 16 ekleme kadar renk hep vardır. Gövdesi silinen eklem de silinir.
    JointId create_joint(const SphericalDesc& desc);
    JointId create_joint(const HingeDesc& desc);
    void destroy_joint(JointId id);
    [[nodiscard]] bool is_joint_valid(JointId id) const { return bodies_ != nullptr && joints_.is_valid(id); }

    // Köşesi (256 x, 256 z) olan karoyu koyar, değiştirir ya da tile null ise kaldırır; WorldDesc::has_tiles ister.
    // Sonraki adımların başında, istek sırasıyla, adımda en çok iki karo uygulanır. Karonun belleği, kaldırıldığı ya da
    // değiştirildiği adım bitene kadar yaşamalı, bittiğini is_tile_used söyler. x ve z'si 16'nın katı kadar uzak iki
    // karo birlikte duramaz: yeri başkası tutuyorsa false döner, önce o kaldırılmalı.
    //
    // Karo gelince üstündeki uyuyanlar uyanır. Kaldırılınca üstündekiler yerinde bekler, hızları saklanır.
    bool set_tile(i32 x, i32 z, const Tile* tile);
    // Karo bir yerde duruyor ya da konmayı bekliyor mu. Değilse belleği bırakılabilir.
    [[nodiscard]] bool is_tile_used(const Tile* tile) const;
    // Uygulanmış karolardan, temasın gördüğü yüzeyin yüksekliği. Karosu ya da arazisi olmayan yerde ve delikte eksi
    // sonsuz.
    [[nodiscard]] f32 terrain_height(f64 x, f64 z) const;

    // Son biten adımın durumunda. Adım sürmezken her thread'den aynı anda çağrılabilirler. rays[i]'nin sonucu
    // hits[i]'dedir; ardışık sekiz sorgu birlikte yürür, birbirine yakın olanları yan yana koymak hızlandırır. Gövde
    // eklendikten ya da silindikten sonra, bir sonraki adıma kadar doğru ama yavaştırlar.
    void raycast(const Ray* rays, Hit* hits, u32 count) const;
    void sweep(const SweepQuery* sweeps, Hit* hits, u32 count) const;
    // Şekle değen gövdelerin en küçük numaralı capacity tanesi, numara sırasıyla. Dönen, değenlerin toplamıdır. Karolar
    // hepsi birlikte bir gövde sayılır, geçersiz kimlikle ve en sonda.
    u32 overlap(const OverlapQuery& query, BodyId* out, u32 capacity) const;

    // step_dt kadar ilerletir. jobs'un bir worker'ından çağrılır.
    void step(JobSystem& jobs);

    // Son adımın çarpışmaları ve sürtünmeleri, sonraki adıma kadar geçerli.
    [[nodiscard]] const StepEvents& events() const { return events_; }

    // Her thread'den, adım sürerken de çağrılabilir. İstekler, yazar yok olduktan sonra başlayan ilk adımın başında,
    // (stream, key) sırasıyla uygulanır. Bir adıma giden iki parça aynı anahtarı ancak aynı thread'den, art arda
    // yazıldıysa paylaşabilir.
    [[nodiscard]] RequestWriter requests(u32 stream, u64 key);

    // Köprü için. Konumu son adımda değişmiş olabilecek gövdeler: uyanıklar, o adımda uyuyanlar ve taşınanlar.
    [[nodiscard]] const u32* awake_bodies() const { return awake_bodies_; }
    [[nodiscard]] const u32* new_sleepers() const { return sleepers_; }
    [[nodiscard]] u32 new_sleeper_count() const { return settle_steps_ == 2 ? sleeper_count_ : 0u; }
    template <class F>
    void for_each_placed(const F& visit) const {
        if (has_placed_) {
            placed_.for_each(body_pool_.end(), visit);
        }
    }
    // Bütün gövde numaraları bundan küçüktür.
    [[nodiscard]] u32 body_end() const { return body_pool_.end(); }
    // Yuva boşsa geçersiz kimlik.
    [[nodiscard]] BodyId body_at(u32 index) const {
        const u32 generation = bodies_[index].generation;
        return (generation & 1) != 0 ? BodyId{index, generation} : BodyId{};
    }
    [[nodiscard]] u64 user(BodyId id) const { return users_[id.index]; }
    [[nodiscard]] const WorldDesc& desc() const { return desc_; }

    // Yaşayan gövdelerin konum, dönüş ve hız bitleri, gövde numarası sırasıyla.
    [[nodiscard]] u64 state_hash() const;
    [[nodiscard]] const StepStats& stats() const { return stats_; }
    [[nodiscard]] const ContactSet& contacts() const { return contacts_; }

private:
    friend struct WorldTesting;
    struct SolverStages;

    // Aşama sürelerinin toplandığı evreler. new_pairs, colors ve sleep_lists yalnızca tek parçalı aşama içerir.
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
        phase_sleep,
        phase_sleep_lists,
        phase_events,
        phase_event_lists,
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
        u32 rested_bodies;
        u32 unlisted_surfaces; // zincire sığmayan üçgen model yüzeyleri
        u32 staged_surface; // staged_ içinde bu worker'ın aldığı boş yer ya da no_index
        u32 swept_bodies;
        u32 lifted_bodies;
        u32 lively_bodies;
        u32 quick_bodies;
        u32 suspended_bodies;
    };

    // Çözücü gövdesinin, çiftlerine son bakıldığı andaki hızı.
    struct SeenMotion {
        Vec3 velocity;
        Vec3 angular_velocity;
        f32 radius;
        f32 unused;
    };
    static_assert(sizeof(SeenMotion) == 8 * sizeof(f32));
    // Adımın ortasında bulunan temas. Çiftin zaten çözülen yüzeyi varsa is_extra: yalnızca bu adımda yaşar.
    struct LateContact {
        Manifold surface;
        ContactPair pair;
        u32 index; // çiftin numarası
        bool is_extra;
    };
    static constexpr u32 late_batch_capacity = 32;
    static constexpr u32 late_capacity = late_batch_capacity * 8;

    static constexpr u32 event_candidates = 8192;
    struct EventCandidates {
        u64* keys = nullptr; // gücü ve çiftin numarası
        std::atomic<u32> count{0}; // event_candidates'i aşabilir
    };
    // Değen çiftin bu adımı, dünya eksenlerinde.
    struct ContactMeasure {
        DVec3 position;
        Vec3 normal;
        f32 impulse;
        f32 approach_speed;
        f32 energy;
        Vec3 impact_slide; // adımın başında
        f32 normal_force;
        f32 friction_force;
        Vec3 slide; // adımın sonunda
        f32 slide_speed;
        Vec3 advance;
        f32 rolling_speed;
        u8 material_a;
        u8 material_b;

        [[nodiscard]] bool is_impact() const;
        [[nodiscard]] bool is_friction() const;
        [[nodiscard]] f32 friction_power() const;
    };

    struct CastResult {
        SurfaceHit surface;
        u32 body; // değmediyse no_index, karoda yuvanın gövdesi
        u32 shape;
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
    void find_suspended(u32 begin, u32 end, u32 worker); // uyanıklar listesindeki yerler
    void find_pairs(u32 begin, u32 end, u32 worker);
    void fill_new_pairs(u32 begin, u32 end, u32 worker);
    void collide_pairs(u32 begin, u32 end, u32 worker); // sekizer çiftlik öbekler
    void finish_new_surfaces(u32 begin, u32 end, u32 worker); // touched_ ve grown_ kelimeleri
    void gather_color_changes(u32 begin, u32 end, u32 worker); // changed_ kelimeleri
    void finish_bodies(u32 begin, u32 end, u32 worker);
    void wake_bodies(u32 begin, u32 end, u32); // uyanıklar listesine yeni girenler
    void list_woken_pairs(u32 begin, u32 end, u32); // changing_pairs_ kelimeleri
    void settle_bodies(u32 begin, u32 end, u32);
    void begin_islands(u32 begin, u32 end, u32);
    void join_pairs(u32 begin, u32 end, u32);
    void join_joints(u32 begin, u32 end, u32);
    void find_restless(u32 begin, u32 end, u32);
    void put_to_sleep(u32 begin, u32 end, u32);
    void drop_sleeping_colors(u32 begin, u32 end, u32);
    void find_deflected(u32 begin, u32 end, u32); // sekizer gövdelik öbekler
    void find_late_contacts(u32 begin, u32 end, u32); // deflected_ kelimeleri
    void gather_events(u32 begin, u32 end, u32); // yaşayan çiftler
    void fill_impacts(u32 begin, u32 end, u32);
    void fill_frictions(u32 begin, u32 end, u32);
    // Tek parçalı aşamalar. Sonrakilerin boyu bunların sonucuna bağlıdır, listeye onları kendileri ekler.
    void start_search(u32, u32, u32);
    void update_pairs(u32, u32, u32);
    void number_new_pairs(u32, u32, u32);
    void place_new_surfaces(u32, u32, u32);
    void remove_ended_pairs(u32, u32, u32);
    void finish_wake(u32, u32, u32);
    void count_color_changes(u32, u32, u32);
    void update_colors(u32, u32, u32);
    void finish_step(u32, u32, u32);
    void select_events(u32, u32, u32);
    void end_step(u32, u32, u32);
    void choose_sleepers(u32, u32, u32);
    void finish_sleep(u32, u32, u32);

    void init_events(u32 body_count);
    void begin_events();
    void add_event_stages();
    [[nodiscard]] bool measure_contact(const ContactPair& pair, ContactMeasure& result) const;
    [[nodiscard]] u32 choose_events(EventCandidates& list, bool impacts, u32 limit, u32& dropped);

    void apply_requests();
    void apply_request(const RequestSlot& request);
    void apply_forces();
    void move_body(u32 index, const DVec3& position, const Quat& rotation);
    void cover_motion(u32 body);

    void apply_tile_changes();
    [[nodiscard]] bool has_tile(i32 x, i32 z) const;
    [[nodiscard]] bool has_ground(u32 body) const;
    [[nodiscard]] bool is_on_new_tile(u32 body) const;
    void hold_suspended(u32 begin, u32 end); // uyanıklar listesindeki yerler
    // Hareketli ama bu adımda yerinde duran gövde: askıda ya da uyuyor.
    [[nodiscard]] bool is_held(u32 body) const {
        return is_dynamic(body) && (solver_index_[body] == 0 || bodies_[body].suspended);
    }
    [[nodiscard]] const BodyRecord& contact_record(u32 body, BodyRecord& copy) const;
    [[nodiscard]] Aabb box_in_tile(const Aabb& box, u32 slot) const;
    template <class F>
    void query_tiles(const Aabb& box, const F& visit) const;
    [[nodiscard]] bool has_left(const ContactPair& pair) const;

    void cast_group(const Caster* casters, const u32* masks, u32 count, CastResult* results, u32 jointed_body) const;
    [[nodiscard]] Hit make_hit(const CastResult& result) const;
    template <class Query>
    void cast_all(const Query* queries, Hit* hits, u32 count) const;
    [[nodiscard]] f32 smallest_inner_radius(u32 body) const;
    [[nodiscard]] bool is_fast(u32 body, const SolverBody& moved) const;
    void stop_at_surface(u32 body, f32 angle, const BodyRecord& from, BodyRecord& to) const;
    [[nodiscard]] bool lift_above_terrain(u32 body, const BodyRecord& from, BodyRecord& record) const;

    void collect_moved_shapes();
    void push_new_pair(WorkerData& data, u64 key);
    [[nodiscard]] u32 choose_new_pairs(u32 count);
    void add_contact_stages();
    void search_later(u32 shape);
    void retry_dropped_pairs();
    void refresh_new_pair(WorkerData& data, u32 index);
    void mark_surface(u32 manifold);
    [[nodiscard]] u32 count_touched_pairs();
    void make_room_for_surfaces(u32 mesh_surfaces);
    void finish_mesh_pair(WorkerData& data, ContactPair& pair, bool reused);
    void count_contact(WorkerData& data, const ContactPair& pair, bool reused);
    void retry_overflow();
    [[nodiscard]] bool evict_dynamic_manifold(u32& end);
    void add_run(SolverRun* runs, u32& run_count, u32 color, u32 first_batch, u32 batch_count, bool splittable);
    void add_solver_stages();
    void remember_motions(u32 begin, u32 end); // uyanıklar listesindeki yerler
    [[nodiscard]] BodyRecord solved_record(u32 body) const;
    [[nodiscard]] u32 place_late_contacts();
    [[nodiscard]] u32 late_place(u32 manifold) const;
    void drop_extra_surfaces();
    [[nodiscard]] f32 late_seconds() const { return static_cast<f32>(late_substeps_) * substep_dt_; }
    // Bağlantı noktaları gövdelerin kökünde verilir.
    JointId add_joint(Joint& joint, BodyId a, BodyId b);
    void add_tree_stages(BoxTree& tree);
    void update_trees();
    [[nodiscard]] bool is_dynamic(u32 body) const { return bodies_[body].type == BodyType::dynamic; }

    [[nodiscard]] bool is_asleep(u32 body) const { return solver_index_[body] == 0 && is_dynamic(body); }
    [[nodiscard]] bool is_driven(u32 body) const;
    void request_wake(u32 body);
    void wake_touched(const ContactPair& pair);
    [[nodiscard]] bool wake_islands();
    void move_shapes(BoxTree& from, BoxTree& to);
    [[nodiscard]] bool update_rest_timer(u32 body, const BodyRecord& record);
    [[nodiscard]] bool is_rested(u32 body) const;
    void add_island_stages();
    void join_bodies(u32 a, u32 b);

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
    u32 mesh_shape_count_ = 0;
    Material materials_[max_materials];

    // Dünyanın çevresinde dönen 16 x 16 tablo. Yuvanın gövde kaydı max_bodies'ten sonradır, konumu karonun köşesi.
    struct TilePlace {
        i32 x;
        i32 z;
    };
    struct TileChange {
        TilePlace place;
        const Tile* tile;
    };
    const Tile* tiles_[tile_slots] = {};
    TilePlace tile_places_[tile_slots] = {};
    u32 tile_count_ = 0;
    TileChange tile_changes_[tile_slots] = {}; // yuva başına en çok bir tane, istek sırasıyla
    u32 tile_change_count_ = 0;
    static constexpr u32 tile_changes_per_step = 2;
    u32 new_tiles_[tile_changes_per_step] = {}; // bu adımda gelenlerin yuvaları
    u32 new_tile_count_ = 0;
    ShapeTable all_shapes_{nullptr}; // shapes_ ve karolarınkiler

    u32* awake_bodies_ = nullptr; // hareketli ve kinematik
    u32 awake_count_ = 0;
    u32* solver_index_ = nullptr; // gövde başına: awake_bodies_ içindeki yeri + 1, sabit ve uyuyan gövdede 0

    SolverBodies solver_{}; // adım başında doldurulur
    SolverBody* solver_bodies_ = nullptr;
    BodyInertia* inertias_ = nullptr;
    WorldInertia* gyroscopic_inertias_ = nullptr;
    u8* gyroscopic_lanes_ = nullptr;
    ContactSources contact_sources_{}; // adım başında doldurulur
    // ContactBatch<f32x8> ya da testte ContactBatch<f32x8_ref>. Çözücü çalışmazken aynı bellek new_pairs_, sort_scratch_
    // ve color_changes_'tır, temas hesabı sürerken de staged_.
    void* batches_ = nullptr;
    SolverRun runs_[ContactSet::color_count] = {};
    u32 run_count_ = 0;
    u32 color_first_batch_[ContactSet::color_count] = {};

    // Temas adımda bir kez aranır. Adımın içinde başka bir cisme çarpıp yolundan sapan gövdenin çiftlerine her alt
    // adımda, konumlar ilerlemeden yeniden bakılır. Bulunanların rengi yoktur, sırayla çözülürler.
    bool any_quick_ = false; // bu adımda, bir komşusuna derin girecek kadar hızlı gövde olabilir
    u32 late_substeps_ = 0; // sürenle birlikte, kalan alt adımlar
    SeenMotion* seen_ = nullptr; // uyanıklar listesindeki yere göre
    AtomicBits deflected_; // uyanıklar listesindeki yerler
    LateContact* late_found_ = nullptr; // bu turda bulunanlar, sırasız
    void* late_batches_ = nullptr; // ContactBatch<W>, W batches_'inkiyle aynı
    u32 late_batch_count_ = 0;
    u32 late_sizes_[late_batch_capacity] = {}; // grubun yüzey sayısı
    u32 late_surfaces_[late_capacity] = {}; // grup başına sekiz yer
    u32 late_extras_[late_capacity] = {}; // adım sonunda bırakılacak yüzeyler
    u32 late_extra_count_ = 0;

    JointSet joints_;
    JointSources joint_sources_{}; // adım başında doldurulur
    void* joint_batches_ = nullptr; // JointBatch<W>, W batches_'inkiyle aynı
    SolverRun joint_runs_[JointSet::color_count] = {};
    u32 joint_run_count_ = 0;
    bool reference_solver_ = false;

    BoxTree static_tree_;
    BoxTree moving_tree_; // yalnızca uyanıklar
    BoxTree sleeping_tree_;

    u32 step_index_ = 0;
    u32 sleeping_count_ = 0;
    RestTimer* rest_timers_ = nullptr; // gövde başına
    IslandLink* island_links_ = nullptr; // gövde başına, yalnızca uyuyanda geçerli
    SleepingIsland* sleeping_islands_ = nullptr; // IslandLink::island ile dizinlenir
    IndexPool sleeping_island_pool_;
    IslandForest islands_;
    AtomicBits restless_; // uyanıklar listesindeki yerler: grubu uyuyamayanlar
    AtomicBits wake_requests_; // grubu uyandırılacak, uyuyan gövdeler
    AtomicBits changing_pairs_; // uyuyan ya da uyanan gövdelerin, uyanıklık listesi değişen çiftleri
    AtomicBits changing_shapes_; // aynı gövdelerin ağaç değiştiren şekilleri
    u32* sleepers_ = nullptr; // son uyuyanlar
    u32 sleeper_count_ = 0;
    u32 settle_steps_ = 0; // sleepers_ kaç adım daha yazılacak
    bool search_started_ = false; // bu adımın çift araması. Uyandırma ondan önce de sonra da olabilir
    bool any_held_ = false; // bu adımda, kayıttaki hızıyla gitmeyecek gövde olabilir
    u32 first_woken_ = 0; // son uyandırılanların awake_bodies_ içindeki ilk yeri
    u32 first_woken_pair_ = 0; // çiftlerininki, ContactSet::live_pairs içinde

    ContactSet contacts_;
    u32 overflow_cursor_ = 0; // taşma kümesinde rengi yeniden aranacak ilk yer
    AtomicBits moved_; // kutusu değişen ya da gövdesi uyanan, sonraki adımda çifti aranacak şekiller
    AtomicBits searched_; // bu adımda çifti aranan şekiller
    AtomicBits waiting_; // çifti yer olmadığı için düşen, sırası gelince yeniden aranacak şekiller
    u32 waiting_count_ = 0;
    u32 waiting_cursor_ = 0; // waiting_ içinde sıradaki kelime
    AtomicBits ended_; // kutuları ayrılan çiftler
    AtomicBits grown_; // yüzeyleri zincirine sığmayan üçgen model çiftleri
    // Bu adımda değmeye başlayan çiftler, üçgen modelinkiler hariç. Yüzeyleri staged_'de bekler: gerçek numaralar tek
    // çekirdekte, çift numarası sırasıyla verilir. staged_'de yer bulamayan çiftin manifold'u no_index kalır.
    AtomicBits touched_;
    Manifold* staged_ = nullptr;
    u32 staged_capacity_ = 0;
    IndexPool::Batch new_surfaces_{};
    AtomicBits changed_; // doğan ya da noktası kalmayan, gövdesi uyanan, çözücüde henüz yer bulamayan yüzeyler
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

    u64* users_ = nullptr; // gövde başına, karoda 0
    RequestQueue requests_;
    u32 request_parts_ = 0; // bu adımın aldığı parçalar
    bool has_forces_ = false; // parçalar, uyandırmadan sonraki apply_forces'a kadar bırakılmaz
    AtomicBits placed_; // bu adımın başında taşınan gövdeler
    bool has_placed_ = false;

    AtomicBits lively_; // kayıt eşiğini aşabilecek hızda olan gövdeler, bu adım
    StepEvents events_{};
    ImpactEvent* impacts_ = nullptr;
    FrictionEvent* frictions_[2] = {}; // bu ve önceki adımın
    // Kaydın çifti. Numaralar yeniden verildiği için gövdelerin nesli de durur.
    struct FrictionSource {
        u32 pair;
        BodyId body_a;
        BodyId body_b;
    };
    FrictionSource* friction_sources_[2] = {}; // kayıtlarla aynı sırada
    u32 friction_side_ = 0;
    u32 previous_friction_count_ = 0;
    u64* event_scratch_ = nullptr;
    alignas(64) EventCandidates impact_candidates_;
    alignas(64) EventCandidates friction_candidates_;

    alignas(64) std::atomic<u32> new_pair_cursor_{0};
    std::atomic<u32> new_pair_overflow_{0};
    alignas(64) std::atomic<u32> staged_cursor_{0};
    alignas(64) std::atomic<u32> late_found_count_{0}; // late_capacity'yi aşabilir

    alignas(64) StepStats stats_{};
    StageRunner runner_;
};

} // namespace wimble::physics
