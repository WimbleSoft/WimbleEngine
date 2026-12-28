# Fizik çekirdeği, 1. bölüm: uygulama planı

> **Kodu yazanlara:** Her görev `.claude-runner` kuyruğundan giden bir CLI işidir. İşlerin kabuğu yok: testi ve kodu birlikte yazar, derleme ve test yönetici oturumda çalışır. Kutular (`- [ ]`) ilerlemeyi gösterir.

**Hedef:** 2.000 hareketli cismi işlemcide, sonucu tekrarlanabilir biçimde ve Chaos'tan hızlı yürüten fizik çekirdeği.

**Mimari:** Alt adımlı yumuşak kısıt çözücü, kalıcı renk grupları, 8'li SIMD. Bir adım, çekirdek başına tek iş içinde aşama aşama yürür. Dünya 64 bit konumda, hesap göreli 32 bitte.

**Araçlar:** C++20, MSVC 14.52, AVX2 ve NEON, var olan job system, arena ve ECS. Hazır kütüphane yok.

**Tasarım:** `docs/superpowers/specs/2026-12-28-fizik-motoru-design.md` (T), `docs/fizik-ayrinti.md` (A). Plan onları tekrar etmez, her iş üçünü de okur. Çelişkide sıra: A, plan, T.

## Genel kısıtlar

- `docs/asama-1.md` kod kuralları: istisna, RTTI, STL kapsayıcısı, heap yok; `/W4 /WX`; `/fp:precise`; yorumlar Türkçe ve kısa, isimler İngilizce.
- İlk iş dışında `CMakeLists.txt` değişmez. Kaynaklar kendiliğinden toplanır.
- `physics/` ECS'i bilmez. `<immintrin.h>` ve `<arm_neon.h>` yalnızca `core/simd.h` içinde.
- `rcp`, `rsqrt`, C kitaplığının `sin` ve `cos`'u yok. Worker'lar arasında kayan noktalı toplama yok.
- Aynı girdi 1, 2, 7 ve 32 worker'da aynı `state_hash()` değerini verir. Her yeni özellik bu teste eklenir.
- Isınmadan sonra 300 adımda 0 heap, 0 commit.
- Tek test `debug`'da 2 saniyeyi geçmez; uzun olanlar `test::slow_divisor` ile kısalır, sayısal eşik kısalmaz.
- Box3D'den kod kopyalanmaz.

## Bilgisayarda ölçülen dayanak

Box3D (804557e, AVX2, MSVC), 28 Aralık 2026, 9950X3D'nin 32 MB'lık grubu. Bilgisayarda o sırada başka işler de vardı (yük yaklaşık %23).

| Sahne | 1 thread | 4 thread | 7 thread |
|---|---|---|---|
| S1'in aynısı: 36 piramit, 1.980 kutu, 100 adım, 20 turun ortancası | 0,91 ms | 0,33 ms | 0,27 ms |
| `rain`, ortalama 2.376 ragdoll parçası | 3,30 ms (3 tur) | 1,17 ms (3 tur) | 0,72 ms (10 tur) |

Adım 2'nin kapısı 0,40 ms, ulaşılmak istenen 0,27 ms.

## Dikkat edilecek girdiler

Tasarımın ima ettiği ama kolayca atlanan durumlar. Her birinin testi sahibi olan görevde.

1. Tam üst üste doğan iki cisim: sonuç sonlu kalır, NaN çıkmaz (Görev 3).
2. Üst sınır dolunca cisim ekleme: geçersiz `BodyId` döner, dünya çalışmaya devam eder (Görev 2).
3. Adımlar arasında silinen cismin temasları ve eklemleri: sonraki adım temiz geçer, komşular uyanır (Görev 3, 5, 6).
4. Sıfır ya da NaN boyut, kütle, dönüş: `create_body` `WIMBLE_CHECK` ile durur (Görev 2).
5. Yüklü olmayan karonun üstündeki cisim: düşmez, askıda kalır, karo gelince sürer (Görev 7).

## Dosyalar

| Yol | İçerik |
|---|---|
| `engine/wimble/core/simd.h` | `f32x8`, `f32x8_ref` |
| `engine/wimble/math/` | `vec.h`, `quat.h`, `mat3.h`, `pose.h`, `trig.h` |
| `engine/wimble/physics/types.h` | kimlikler, tanımlar, sınırlar |
| `engine/wimble/physics/world.h/.cpp` | `World`: kurulum, cisim, eklem, adımın sırası |
| `engine/wimble/physics/hull.h/.cpp` | dışbükey gövdenin çalışma biçimi, kutu |
| `engine/wimble/physics/collide_*.h/.cpp` | çift başına temas hesabı |
| `engine/wimble/physics/tree.h/.cpp` | arama ağacı |
| `engine/wimble/physics/contacts.h/.cpp` | çift ve yüzey havuzu, renkler |
| `engine/wimble/physics/stages.h/.cpp` | aşama dağıtıcısı |
| `engine/wimble/physics/solver_*.h/.cpp` | hazırlama, temas ve eklem çekirdekleri |
| `engine/wimble/physics/sleep.*`, `tiles.*`, `query.*`, `events.*` | adındaki konu |
| `engine/wimble/physics/cook/` | gövde, üçgen ağacı, karo üretimi |
| `engine/wimble/physics_ecs/` | köprü |
| `samples/physics/` | S1-S6 sahne kurucuları, test, ölçüm ve görüntüleyici ortak kullanır |
| `tests/math/`, `tests/physics/`, `bench/physics_bench.cpp` | testler ve ölçüm |

---

## Durum (28 Aralık 2026, Fatih "safe bir noktada dur" dedi)

Görev 1-9 bitti. `8e25037` bütün testlerden geçen son sürüm. Kuyruk boş, tahminen 168 dolar harcandı, 180 sınırına 12 dolar kaldı.

Yarım kalanlar:

1. **Malzeme tablosu** (`f1-11-malzeme`, Fatih istedi): beş preset derleniyor. `material_change_applies_next_step` kalıyor (`tests/physics/material_tests.cpp:220`, cisim uyumuyor). S1-S4 hash'i ve süreler karşılaştırılmadı. `docs/fizik-ayrinti.md` güncellenecek.
2. **Chaos karşılaştırması** (`f1-10b-chaos`): `bench/unreal/run_physics.ps1` yazıldı, hiç derlenmedi. Başlıklardan görülen bir eksik: Chaos, bir ekseni kilitli eklemde SLerp sürücüsünü yok sayıyor, menteşe sürtünmesi için `SetAngularTwistVelocityDriveEnabled(true)` gerek.
3. **Hakemin bizde bulduğu zayıflıklar** (4 alt adım, sınır %99'da 10 mm, en çok 30 mm): S2 tamburda %99'da 16,6 mm ve en çok 76 mm, taştan taşa ve çoğunlukla kısa süreli; alt adımı artırmak düzeltmiyor (8'de en çok 179 mm). S3'te %99'da 13,6 mm ve en çok 43 mm, farklı ragdoll'ların uzuvları arasında ve kalıcı. S3 2 alt adımda dağılıyor. S1 ve S4 4 alt adımda geçiyor.

2. bölüm Fatih'in ayrı onayını bekler.

### Görev 1: SIMD ve matematik (tasarım adımı 1)

**Dosyalar:** `CMakeLists.txt` (`/arch:AVX2` bütün x64 preset'lerine), `memory/budget.h/.cpp` (`MemoryTag::physics` 64 MiB, `physics_geometry` 128 MiB), `core/simd.h`, `math/*`, `tests/core/simd_tests.cpp`, `tests/math/math_tests.cpp`.

**Üretir:**

```cpp
struct f32x8;      // AVX2'de __m256, ARM64'te iki float32x4_t
struct f32x8_ref;  // float[8], aynı işlemler; her platformda derlenir
// İkisi için: load, load_aligned, store, splat, + - * /, neg, abs, min, max, sqrt,
// fma(a,b,c)=a*b+c, fnma(a,b,c)=c-a*b, less, less_equal, equal, mask_and, mask_or, mask_not,
// select(mask,a,b), any(mask), bits(mask)->u32, gather/scatter yerine transpose8x8(f32x8(&)[8]).
void check_cpu_features();                    // AVX2 ve FMA yoksa WIMBLE_CHECK
struct Vec3 { f32 x, y, z; };  struct DVec3 { f64 x, y, z; };
struct Quat { f32 x, y, z, w; };  struct Mat3 { Vec3 cx, cy, cz; };
struct Pose { f64 position[3]; f32 rotation[4]; };
struct SinCos { f32 sin, cos; };  SinCos sin_cos(f32 radians);  f32 atan2_approx(f32 y, f32 x);
template <class W> struct Vec3W { W x, y, z; };   // çözücü çekirdekleri W üzerinden şablondur
```

- [x] `simd_ref_matches_native`: 100.000 rastgele girdi (sıfır, eksi sıfır, sonsuz, NaN, denormal dahil), her işlemde `memcmp` ile aynı bit. NaN sonuçlarında yalnızca NaN olması aranır. `min` ve `max`, AVX kuralı: karşılaştırma yanlışsa ikinci girdi.
- [x] `simd_transpose_round_trip`; `fma` tek yuvarlamalı (skaler karşılığı `std::fma`).
- [x] `sin_cos_accuracy`: [-2π, 2π] içinde hata en çok 1e-6. `atan2_approx`: en çok 1e-5 radyan.
- [x] `quat_integrate_stays_unit`: 10.000 döndürmeden sonra uzunluk 1 ± 1e-5. `mat3_from_quat` ortonormal, 1e-6.
- [x] Bütün preset'ler derlenir, var olan testler ve kalabalık özetleri değişmeden geçer.

### Görev 2: Cisimler, kutular, çift arama, temas (adım 2'nin ilk yarısı)

**Dosyalar:** `physics/types.h`, `world.*`, `hull.*`, `collide_hull.*`, `tree.*`, `contacts.*`, `tests/physics/{world,hull_collide,tree,contact}_tests.cpp`.

**Kullanır:** Görev 1. **Üretir:**

```cpp
namespace wimble::physics {
struct BodyId { u32 index = 0; u32 generation = 0; };      // generation 0 geçersiz
enum class BodyType : u8 { fixed, kinematic, dynamic };
enum class ShapeType : u8 { sphere, capsule, hull };
struct Material { f32 friction = 0.6f; f32 restitution = 0.0f; u8 id = 0; };
struct ShapeDesc { ShapeType type; Vec3 offset; Quat rotation; f32 radius; f32 half_height;
                   const Hull* hull; f32 density = 1000.0f; Material material; };
struct BodyDesc { BodyType type; DVec3 position; Quat rotation; Vec3 velocity; Vec3 angular_velocity;
                  const ShapeDesc* shapes; u32 shape_count; u64 user = 0; bool debris = false; };
struct WorldDesc { u32 max_bodies = 32768, max_awake = 4096, max_shapes = 65536, max_pairs = 65536,
                   max_manifolds = 98304, max_joints = 8192; u32 substeps = 4;
                   f32 gravity = 9.81f; bool allow_sleep = true; };
struct BodyState { DVec3 position; Quat rotation; Vec3 velocity; Vec3 angular_velocity; };
class World {
    void init(const WorldDesc&);  void destroy();
    BodyId create_body(const BodyDesc&);  void destroy_body(BodyId);
    bool is_valid(BodyId) const;  BodyState state(BodyId) const;
    void set_velocity(BodyId, Vec3 linear, Vec3 angular);
    void step(JobSystem&);                    // dt = 1/60
    u64 state_hash() const;                   // konum, dönüş, hız bitleri, gövde numarası sırasıyla
    const StepStats& stats() const;           // aşama süreleri, çift, yüzey, renk, düşenler, tek çekirdek süresi
};
Hull make_box(Vec3 half_extents);
}
```

`step` bu görevde yalnızca hız ilerletme, çift arama, temas ve konum ilerletme yapar; aşamalar henüz `parallel_for` ile yürür.

- [x] `box_box_faces`: üst üste, 1 mm iç içe iki kutu: 4 nokta, normal ±Y, derinlik 1 mm ± 0,01 mm.
- [x] `box_box_edges`: çapraz iki kutu: 1 nokta, kenar normali. `box_box_separated`: 21 mm arayla 0 nokta, 19 mm arayla nokta var.
- [x] `sat_matches_brute_force`: 10.000 rastgele kutu çiftinde ayrılma, bütün eksenleri deneyen yavaş sürümle 1e-4 m içinde aynı.
- [x] `tree_matches_brute_force`: 2.000 kutu, 100 adım rastgele hareket, çift kümesi kaba kuvvetle aynı.
- [x] `capacity_full_returns_invalid`, `bad_shape_checks` (child: sıfır yarı kenar, NaN konum, sıfır quaternion), `stale_id_is_invalid`.
- [x] `free_fall`: 2 saniye, alt adımlı formülden en çok 1 mm. `far_from_origin`: 100 km'de aynı düşüş.

### Görev 3: Çözücü, renkler, aşama dağıtıcısı, S1 (adım 2'nin ikinci yarısı)

**Dosyalar:** `stages.*`, `solver_prepare.cpp`, `solver_contact.h/.cpp`, `solver.cpp`, `contacts.*` (renkler), `world.cpp`, `samples/physics/scenes.h/.cpp`, `bench/physics_bench.cpp`, `tests/physics/{stages,solver,stack,determinism}_tests.cpp`.

**Üretir:**

```cpp
class StageRunner {  // çekirdek başına tek iş; A'daki "Dağıtım" maddesi
    void begin(u32 worker_count);
    u32 add(StageFunction function, void* context, u32 item_count, u32 items_per_part);
    void run(JobSystem&);
};
namespace samples::physics { void build_pyramids(World&, u32 pyramids, u32 base); }   // S1: 36, 10
template <class W> void solve_contacts(ContactBatch<W>*, SolverBody*, u32 begin, u32 end, bool use_bias);
```

- [x] `stages_run_each_part_once`: 10.000 rastgele aşama listesi, boş aşamalar dahil, 1, 2, 7, 32 worker. `stress`'te de.
- [x] `stage_overhead` ölçümü: 170 boş aşama, 7 worker, 50 µs altı (ölçüm, test değil).
- [x] `friction_slope`: 0,5 sürtünme; 25,5 derecede 10 s'de 1 cm'den az, 35 derecede 2 s'de 3,22 m ± %2.
- [x] `box_stack_10` ve `pyramid_55`: 30 s, tepe yatayda en çok 1 cm. `rest_gap`: -2 mm ile +0,5 mm.
- [x] `heavy_on_light`: 1.500 kg, dört adet 10 kg üstünde, 2 cm'den az gömülme, 2 s'de durulma.
- [x] `momentum`: 200 cisim, 10 s, 10 binde birden az kayma. `spinning_rod`: enerji en çok %1 artar. `restitution`: 1 m'den, 0,5 sekmeyle 22-27 cm (yaklaşma hızı adımın başından alındığı için elle hesap 22,6 cm).
- [x] `exact_overlap_is_finite`, `destroy_in_stack_is_clean`.
- [x] `colors_are_disjoint`: her adımda, bir renkte hiçbir hareketli gövde iki kez geçmez.
- [x] `wide_matches_ref`: S1, 120 adım, `f32x8` ve `f32x8_ref` aynı özet. `same_hash_any_workers`: S1, 600 adım, 1, 2, 7, 32.
- [x] `physics_step` ölçümü: S1, 1, 4, 7, 8, 16 worker, A'daki protokol, çekirdek maskesi ve aşama süreleri JSON'da.
- [x] **Kapı:** S1, 7 worker, ortalama 0,40 ms ya da altı. Aşarsa Görev 4'e geçilmez, en yavaş aşama düzeltilir. Ölçülen: 0,17 ms (1 worker 0,86, 4 worker 0,26). Aynı saatte Box3D 0,32, 1,0 ve 0,44 ms.

### Görev 4: Görüntüleyicide fizik sahnesi (adım 3)

**Dosyalar:** `samples/viewer/physics_scene.*`, `scene.h`, `apps/viewer/main.cpp`, `shaders/box.*`, `tests/gpu/physics_scene_tests.cpp`.

`Scene::advance(u32 steps, f32 alpha)`: `alpha`, son iki adımın arası, [0, 1). `Scene::max_steps()`: kalabalık 4, fizik 2. `World::previous_state(BodyId)` eklenir (üç kopyadan `k-1`).

- [x] `--scene physics`: S1, sonra yandan 60 m/s ile gelen 500 kg'lık kutu piramitleri yıkar. Başlıkta adım süresi, hareketli cisim, temas sayısı.
- [x] `interpolation_is_between_steps`, iki API'de aynı görüntü ölçüsü, kare başına 0 `new`. `--capture` PNG'sine gözle bakılır.

### Görev 5: Küre, kapsül, eklem, ragdoll (adım 4)

**Dosyalar:** `collide_round.*`, `solver_joint.h/.cpp`, `world.*`, `samples/physics/ragdoll.*`, testleri.

```cpp
struct JointId { u32 index = 0, generation = 0; };
struct SphericalDesc { BodyId a, b; Vec3 anchor_a, anchor_b; Quat frame_a, frame_b; f32 cone, twist, friction_torque; };
struct HingeDesc { BodyId a, b; Vec3 anchor_a, anchor_b; Quat frame_a, frame_b; f32 lower, upper, friction_torque; };
JointId World::create_joint(const SphericalDesc&);  JointId World::create_joint(const HingeDesc&);
void World::destroy_joint(JointId);
void samples::physics::spawn_ragdoll(World&, DVec3 position, Quat rotation, Vec3 velocity, BodyId (&out)[12]);
```

Eklemle bağlı iki cisim çarpışmaz. Çözüm renk ve tür başına 8'li.

- [x] `pendulum`: 2,01 s ± %1, açıklık en çok 2 mm. `joint_limits`: koni ve menteşe sınırı 3 dereceden çok aşılmaz.
- [x] Bütün şekil çiftlerinde (küre, kapsül, gövde) derinlik ve normal, kaba kuvvet örneklemeyle 1 mm içinde.
- [x] `ragdoll_drop`: 5 m'den, eklem açıklığı çarpma anında en çok 4,2 cm (hız x alt adım), dururken 5 mm. `destroy_jointed_body` eklemi de siler.
- [x] S3 (düz zemin) ölçüme ve aynılık testine girer. Box3D `rain` ile parça başına süre karşılaştırılır. Ölçülen: 7 worker'da parça başına 0,12 us (Box3D `rain` 0,30, sahneler aynı değil).

### Görev 6: Uyku ve uyanma (adım 5)

**Dosyalar:** `sleep.*`, `contacts.*`, `tree.*`, testleri. `void World::wake(BodyId)`, `bool World::is_awake(BodyId) const`, `u32 World::awake_count() const`.

- [x] `stack_sleeps`: 5 s'de uyur, 600 adım sonra bitler aynı. `island_sleeps_together`.
- [x] Uyandıranlar: dokunma, hız verme, desteğin silinmesi. Kinematik hareket ederken üstündeki uyumaz.
- [x] `wake_when_full`: 4.096 doluysa grup sabit davranır, yer açılınca uyanır. `debris_rule`: 2.000 aşılınca gevşek eşik.
- [x] `sleeping_is_free`: 0 ve 20.000 uyuyan arasında çözücü süresi farkı %5'ten az (ölçüm).
- [x] **Kapı:** S5 sabit şekiller olmadan, 7 worker, 0,06 ms. Ölçülen: 0,005 ms. 1.980 kutunun aynı adımda uyanması 0,17 ms.

### Görev 7: Karolar, arazi, moloz gövdeleri, üçgen modeller (adım 6'nın ilk yarısı)

**Dosyalar:** `cook/{hull,mesh,tile}_cook.*`, `tiles.*`, `collide_mesh.*`, `collide_hull.*` (genel gövde), testleri.

```cpp
// Bellek çağıranın arenasından. Yetersizse ya da girdi bozuksa null.
const Hull* cook_hull(Arena&, const Vec3* points, u32 count);              // en çok 32 köşe
const TriangleMesh* cook_mesh(Arena&, const Vec3* vertices, u32 vertex_count, const u32* indices, u32 triangle_count);
const Tile* cook_tile(Arena&, const TileDesc&);                            // 259 x 259 yükseklik, sabit parçalar
bool World::set_tile(i32 x, i32 z, const Tile* tile);                      // null: kaldır; sonraki adım başında uygulanır
f32 World::terrain_height(f64 x, f64 z) const;
```

- [x] `hull_cook_contains_points`: 1.000 rastgele nokta kümesi, her nokta içeride (1 mm), Euler sayısı 2, kütle ve eylemsizlik örneklemeyle %1 içinde.
- [x] `flat_mesh_slide`: sürtünmesiz, 10 m/s, dikey hız en çok 0,05 m/s, hız kaybı en çok %1; karo sınırından geçerken de.
- [x] `tile_edges_match`, `missing_tile_suspends_body`, `tile_swap_keeps_far_bodies`, `terrain_hole`.
- [x] `world_size_is_free`: 1.000 ve 1.000.000 sabit parça arasında adım farkı %5'ten az (ölçüm).
- [x] S3 arazide, S4, S5'in tamamı ölçüme girer. **Kapı:** S5 0,06 ms. Ölçülen, 7 worker: S5 0,011 ms, S3 arazide 0,26 ms, S4 arazide 0,41 ms.

### Görev 8: Hızlı cisim ve sorgular (adım 6'nın ikinci yarısı)

**Dosyalar:** `sweep.*`, `query.*`, `world.cpp`, testleri.

```cpp
struct Ray { DVec3 origin; Vec3 direction; f32 max_distance; u32 mask; };
struct Hit { BodyId body; DVec3 position; Vec3 normal; f32 distance; u8 material; bool hit; };
void World::raycast(const Ray*, Hit*, u32 count) const;
void World::sweep(const SweepQuery*, Hit*, u32 count) const;       // küre, kapsül, gövde
u32 World::overlap(const OverlapQuery&, BodyId* out, u32 capacity) const;   // dönen: toplam bulunan
```

- [x] `no_tunneling`: 10-200 m/s, 10.000 atış, kutu duvar, üçgen duvar ve arazi, sıfır geçiş.
- [x] `below_terrain_is_lifted`. Ragdoll'da yalnızca kalça, göğüs, baş süpürülür.
- [x] `queries_match_brute_force`: 10.000 rastgele ışın ve süpürme, uzaklık 1 mm içinde. 32 thread'den aynı anda aynı sonuç.
- [x] Işın başına süre ölçümü. Ölçülen, tek çekirdek: ışın 0,39-0,60 us, süpürme 1,5 us.

### Görev 9: Kayıtlar, istekler, ECS köprüsü (adım 7)

**Dosyalar:** `events.*`, `requests.*`, `physics_ecs/bridge.*`, `samples/viewer/physics_scene.*`, testleri.

```cpp
struct ImpactEvent;  struct FrictionEvent;                         // 64 bayt, A'daki alanlar
struct StepEvents { DVec3 origin; const ImpactEvent* impacts; u32 impact_count; const FrictionEvent* frictions;
                    u32 friction_count; u32 dropped_impacts; u32 dropped_frictions; };
const StepEvents& World::events() const;
class RequestWriter { void force(BodyId, Vec3); void impulse_at(BodyId, Vec3 impulse, DVec3 point);
                      void set_velocity(BodyId, Vec3, Vec3); void wake(BodyId); void move(BodyId, DVec3, Quat); };
RequestWriter World::requests(u32 stream, u64 key);                 // ECS komutlarındaki parça anahtarı
class physics_ecs::Bridge { void init(ecs::World&, World&); void before_step(JobSystem&); void after_step(JobSystem&); };
```

- [x] `impact_values`: 10 kg küre 5 m/s ile yere: impuls 50 N·s ± %2, yaklaşma hızı 5 m/s ± %2, yer 1 cm içinde.
- [x] `event_overflow_keeps_strongest`, `events_same_any_workers`, `requests_same_any_workers`, `request_overflow_checks` (child).
- [x] `bridge_pose_is_exact`, `dead_entity_removes_body`, `body_desc_creates_in_row_order`.
- [x] Görüntüleyicide çarpışan kutular parlar. Ölçülen, 7 worker: köprü 2.000 hareketli ve 20.000 uyuyanla 0,004 ms, kayıtlar yoğun sahnede 0,03-0,05 ms.

### Görev 10: Chaos karşılaştırması (adım 8)

**Dosyalar:** `samples/physics/scene_file.*`, `bench/unreal/Source/*`, `bench/unreal/run.ps1`, `bench/physics_judge/`, S2 sahnesi, `docs/fizik-karsilastirma.md` (sonucu yönetici yazar).

Ortak ikili sahne dosyası, her adımın konumlarını yazan çıktı ve ikisini okuyan hakem programı. Ayarlar, sınırlar ve karar kuralı A'nın "Chaos" bölümünde.

- [ ] `scene_file_round_trip`. `judge_finds_known_errors`: bilerek 20 mm gömülen, 5 cm kayan ve eklemi 4 cm açılan üç kaydı yakalar.
- [ ] S1-S4'te iki motorun bütün ayarları ölçülür, tablo yazılır, Fatih'e gösterilir. 2. bölüm onun onayıyla başlar.

### Her görevden sonra (yönetici oturum)

- [ ] `tools/build.ps1 -Preset release -Test`, ardından `debug`, `asan`, `stress`, `arm64` (yalnızca derleme).
- [ ] Hata çıkarsa çıktısıyla birlikte düzeltme işi. Geçince ölçüm ve commit.
- [ ] Görev 3, 6 ve 9'dan sonra yeni bir CLI işi bağımsız inceleme yapar ve testlerin yakalaması gereken bozuk sürümleri önerir.
