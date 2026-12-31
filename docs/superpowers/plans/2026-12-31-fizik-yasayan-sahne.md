# Fizik, 2. bölüm (yaşayan sahne): uygulama planı

> **Durum: taslak, 31 Aralık 2026. Fatih'in onayını bekliyor.** Her görev `.claude-runner` kuyruğundan giden bir CLI işidir. Derleme, test ve ölçüm yönetici oturumdadır.

**Hedef:** Tepelik arazide 1.000 yakın NPC, 30 araç ve bir patlamayla 2.000 hareketli cisim, aynı anda ve süre sınırları içinde.

**Kaynaklar:** `docs/superpowers/specs/2026-12-28-fizik-motoru-design.md` (T), `docs/fizik-ayrinti.md` (A). Plan sabitleri tekrar etmez. Çelişkide sıra: A, plan, T.

## Fatih'in karar vereceği

1. **2. bölüm bu kapsamla başlasın mı?** Öneri: evet. Su, gerçekçi araç, kaslı insan ve yıkım tasarımdaki gibi dışarıda kalır.
2. **Başlamak için 28 Ocak beklensin mi?** 31 günlük 200 $ sınırında yaklaşık 0,3 $ kaldı, 27-28 Ocak'ta yaklaşık 168 $ boşalır. Öneri: evet. Console yeni dönem kredisinin geldiğini gösteriyorsa sınırı yükseltip daha erken başlayabilirsin.
3. **Tambur denemesi 30 mm'ye inmezse ya da süreyi %10'dan çok artırırsa, açık bilinen sınır olarak kalsın mı?** Öneri: evet. Temasların %99'u sınırın içinde, hedef sahnede tambur yok.

## Maliyet (tahmin)

1. bölümün iş kayıtlarından: büyük yazma işleri çoğunlukla 5-9 $, düzeltmeler 0,2-7,5 $, incelemeler 1,5-4,1 $. 1. bölüm toplam 146 $ tuttu, tasarımdaki tahmin 40-60 $'dı.

| Görev | Yazdırma | Bağımlı olduğu |
|---|---|---|
| 11. Uzun cisim ve yuvarlanma direnci | 3-6 $ | - |
| 12. NPC yürüyüşü, sabit dünya | 7-9 $ | - |
| 13. NPC ve cisimler | 6-9 $ | 12 |
| 14. Ragdoll'a geçiş ve kalkış | 4-7 $ | 13 |
| 15. Yakın ve uzak NPC, tepelerde kalabalık | 5-8 $ | 13 |
| 16. Test aracı | 4-7 $ | 11, 13 |
| 17. Hedef sahne ve patlama | 4-7 $ | 14, 15, 16 |
| 18. Görüntüleyicide yaşayan sahne | 4-7 $ | 17 |
| 19. Hızlandırma, 0-5 tur | 0-25 $ | 17 |
| 20. Ayrılmış çekirdek denemesi | 3-6 $ | 17, varsa 19 |
| 21. Tambur: deneme, geçerse kod | 0,3-10 $ | 11 |
| Düzeltme turları | 10-30 $ | |
| İki inceleme (13 ve 17'den sonra) | 6-10 $ | |
| **Toplam** | **yaklaşık 55-140 $** | |

Tasarımdaki 25-45 $ tahmini artık geçerli değil. İşlerin `maxBudgetUsd` değeri en çok 10.

## Genel kısıtlar

- 1. bölüm planındaki genel kısıtlar aynen geçerli: heap yok, `physics/` ECS'i bilmez, worker'lar arasında kayan noktalı toplama yok.
- Yeni her durum `state_hash()`'e girer. Her yeni özellik 1, 2, 7 ve 32 worker'da aynı özeti verir ve ısınmadan sonra 300 adımda 0 heap, 0 commit yapar.
- Yeni özelliği kullanmayan S1-S5'in özeti Görev 11'in kutu değişikliği dışında bit bit aynı kalır, süreleri en çok %2 artar.
- Yeni bellek `physics` etiketinin 64 MB'ına sığar.
- Kabul ölçümü 7 worker ve saniyede 60 adımla yapılır. Ardışık ölçüm de yazılır.

## Dikkat edilecek girdiler

1. NPC'nin üstüne ya da içine doğan cisim: sonuç sonlu kalır, NPC 50 m/s'den hızlı fırlamaz (Görev 13).
2. Yüklü olmayan karodaki NPC ve araç: yerinde bekler, karo gelince sürer (Görev 12, 16).
3. NPC dolu yere kalkmaz, yer açılana kadar ragdoll kalır (Görev 14).
4. Işın aracın kendi gövdesinin içinden başlar. `Ray`'de dışlama yok, araç kendi gövdesini içeride atlamalı (Görev 16).
5. Patlama hafif cisme çok büyük hız verirse çözücü onu 400 m/s'de tutar, arama kutusu tutmaz ve çift sayısı şişer. Sahnenin impulsu buna göre seçilir (Görev 17).

---

### Görev 11: Uzun dönen cisim ve yuvarlanma direnci

**Amaç:** İki küçük çekirdek açığını kapatmak. Kutu büyütme bugün yalnızca doğrusal hıza bakıyor: 20 rad/s dönen 2 m'lik çubuğun ucu adımda 33 cm gider, pay en çok 10 cm.

**Dosyalar:** `world.cpp` (`grow_box`, `step_ahead`, `stays_inside`), `types.h`, `material.h`, `solver_contact.*`, `solver_prepare.cpp`, `contact_tests.cpp`, `solver_tests.cpp`, `material_tests.cpp`.

**Üretir:** `Material::rolling_resistance` (`f32`, varsayılan 0).

- Dönüşün payı kutuya eklenir, ama kutu cismin her duruşunu kapsayan küreyi aşmaz. Ortalanmış küre bu yüzden hiç büyümez.
- Direnç küre ve kapsül temasında dönüşe karşı torktur, sınırı `katsayı * yarıçap * normal impuls`. İki malzemede büyük olan geçerlidir.
- `Manifold` 192 baytta dolu olduğu için direncin impulsu adımlar arasında saklanmaz. Dirençli şeridi olmayan grup bu hesabı atlar.

**Testler:**
- [ ] `spinning_rod_finds_its_pair_in_time`: 2 m çubuk, 20 rad/s, yanında kutu. Çift değmeden önce kurulur, gömülme en çok 1 cm.
- [ ] `rolling_ball_stops`: katsayı 0,05, 2 m/s. 0,35 m/s² ile yavaşlar, 5,7 m'de durur (ikisi de ±%5).
- [ ] `rolling_resistance_holds_on_slope`: aynı top 2 derecede durur, 4 derecede 0,14 m/s² ile iner (±%10).
- [ ] `zero_rolling_resistance_changes_nothing`: katsayı 0 iken özet, alan eklenmeden öncekiyle aynı.
- [ ] Ölçüm: S1-S4 en çok %2 yavaşlar.

### Görev 12: NPC yürüyüşü, sabit dünya (tasarım adımı 9)

**Amaç:** 1.000 kapsülün arazide, basamakta ve duvar dibinde toplu yürümesi.

**Dosyalar:** `physics/walkers.h/.cpp` (yeni), `world.*`, `stages.h`, `samples/physics/town.h/.cpp` (yeni), `bench/physics_bench.cpp`, `tests/physics/walker_tests.cpp` (yeni).

**Üretir:**

```cpp
struct WalkerId { u32 index = 0, generation = 0; };
struct WalkerDesc { DVec3 position; Vec3 velocity; u64 user = 0; };   // position ayak tabanı
struct WalkerState { DVec3 position; Vec3 velocity; Vec3 ground_normal; bool on_ground; };
u32 WorldDesc::max_walkers = 0;                                       // en çok 1.024
WalkerId World::create_walker(const WalkerDesc&);                     // yer yoksa geçersiz
void World::destroy_walker(WalkerId);
bool World::is_valid(WalkerId) const;
WalkerState World::state(WalkerId) const;  WalkerState World::previous_state(WalkerId) const;
void World::set_wanted_velocity(WalkerId, Vec3);                      // adımlar arasında; farklı NPC'lere aynı anda
u64 StepStats::walkers_ns;
const Tile* samples::physics::cook_town(Arena&);                      // duvar, merdiven, rampa, yokuş
void samples::physics::build_town(World&, u32 walkers);
```

- Aşamalar ağaç yenilendikten sonra, çift aramadan önce çalışır.
- Zemin ışınları `World::raycast` ile atılmaz, taramada toplanan listeye karşı hesaplanır. Bütçe 7 worker'da NPC başına yaklaşık 2 us, tek bir dünya ışını 0,39-0,60 us ölçüldü.
- `StageRunner::max_phases` bugün 16, kullanılan evre 15: sınır büyütülür.

**Testler:**
- [ ] `walker_slopes_and_steps`: 40 derece ve 30 cm çıkar; 50 derece ve 40 cm çıkmaz, 50 derecede kayar.
- [ ] `walker_stops_at_wall`: 1,5 ve 5 m/s ile, köşede de, en çok 2 cm girer.
- [ ] `walker_free_fall`: 2 saniye, formülden en çok 1 cm. `walker_stays_on_ground_downhill`: 20 derece inişte hiç havalanmaz.
- [ ] `walker_crosses_tile_edge`, `walker_waits_for_missing_tile`, `walker_capacity_and_stale_id`.
- [ ] `walkers_same_hash_any_workers`: 1.000 NPC, 600 adım.
- [ ] **Kapı:** kasabada 1.000 NPC, 7 worker, ortalama 0,29 ms. Aşarsa önce tasarımdaki önlem denenir: tarama sonucu birkaç adım kullanılır, en yakın 300'ün dışı saniyede 30 kez hesaplanır.

### Görev 13: NPC ve cisimler (adım 9'un kalanı, adım 10'un itmesi)

**Amaç:** NPC eşyayı iter, araç ve moloz NPC'yi savurur, hareketli zemin onu taşır.

**Dosyalar:** `walkers.*`, `world.*`, `body.h`, `contacts.*`, `query.cpp`, `walker_tests.cpp`.

**Üretir:** `BodyId World::body_of(WalkerId) const`. Bu gövde hareketli ağaçta hep durur, sorgular onu bulur. Çözücüye yalnızca yanında uyanık cisim varken girer ve uyuyanı uyandırmaz.

**Testler:**
- [ ] `walker_pushes_with_300_newtons`: sürtünme 0,6 ile 40 kg kutu kayar, 60 kg kutu yerinde kalır ve uyuyorsa uyanmaz.
- [ ] `car_hits_walker`: 1.500 kg'lık kutu 10 m/s ile çarpar, %3-7 yavaşlar, NPC onun gittiği yöne savrulur.
- [ ] `walker_rides_platform`: asansör ve dönen köprüde 10 saniyede en çok 2 cm kayma.
- [ ] `walkers_separate`: üst üste doğan iki NPC adımda en çok 2 cm ayrılır, sonuç sonlu.
- [ ] `walker_does_not_keep_bodies_awake`, `ray_hits_walker`, `body_inside_walker_is_finite`.
- [ ] 200 kutuyla birlikte aynılık testi. Ölçüm: Görev 12'nin sahnesi, 200 uyanık kutuyla, NPC süresi 0,29 ms.
- [ ] Ardından **1. inceleme** (Görev 11-13) ve bozuk sürüm önerileri.

### Görev 14: Ragdoll'a geçiş ve kalkış (adım 10)

**Amaç:** Sert vuruş alan NPC'nin gövdeye dönüşmesi, durunca yeniden yürümesi.

**Dosyalar:** `walkers.*`, `events.h`, `samples/physics/ragdoll.*`, `samples/physics/ragdoll_pool.h/.cpp` (yeni), testleri.

**Üretir:**

```cpp
enum class WalkerChange : u8 { staggered, fell, landed, rose };
struct WalkerEvent { WalkerId walker; u64 user; WalkerChange change; Vec3 velocity; };
// StepEvents'e: const WalkerEvent* walkers; u32 walker_count;
class RagdollPool { void init(World&); void update(); u32 active_count() const; };   // adımlar arasında, tek thread'den
```

Darbe birikimi ve adım başına 25 sınırı motordadır. Gövdeyi kuran, 100 ragdoll sınırını tutan ve kaldıran havuz örnektedir, çünkü insan gövdesi oyun verisidir.

**Testler:**
- [ ] `hit_walker_becomes_ragdoll`: 10 m/s araç çarpmasından sonra en çok 4 adımda, NPC'nin hızı ±%5 korunarak.
- [ ] `weak_hit_only_staggers`: 2 m/s'lik hız farkında düşmez. `hard_landing_falls`: 7 m/s'nin üstünde düşer.
- [ ] `ragdoll_limits`: aynı adımda 60 vuruş 25, 25 ve 10 olarak dönüşür. 100 doluyken en uzaktaki duranın yeri kullanılır, duran yoksa NPC tek kapsül olarak yuvarlanır.
- [ ] `ragdoll_rises`: 1 saniye duran ve en az 2 saniyelik olan kalkar. `blocked_ragdoll_stays_down`.
- [ ] Aynılık testi. Ölçüm: 25 dönüşümün olduğu adımda tek çekirdekli işlerin toplamı en çok 0,20 ms, havuzun süresi dahil.

### Görev 15: Yakın ve uzak NPC, tepelerde 100.000 kişi (adım 10)

**Amaç:** Kalabalığın tepelerde yürümesi, yalnızca gerekenlerin tam fizik alması.

**Dosyalar:** `samples/living/crowd.h/.cpp` (yeni), `physics_ecs/bridge.*`, `bench/`, testleri. `samples/crowd` ve özeti değişmez, yalnızca `Grid`'i kullanılır.

**Üretir:**

```cpp
struct WalkerRef { u32 index = 0, generation = 0; };      // physics_ecs; generation 0: uzak
struct DangerZone { DVec3 center; f32 radius; };          // araç ya da patlama
class LivingCrowd { void init(JobSystem&, World& physics); void spawn(u32 agents);
                    void before_step(DVec3 player, const DangerZone*, u32 count); void after_step();
                    u32 near_count() const; };
```

Köprü yakın NPC'nin `Pose`'unu yazar, uzaktakininkini kalabalık yazar: yüksekliği `terrain_height`'tan gelir.

**Testler:**
- [ ] `near_set_is_bounded`: seyrek ve iki metrekareye bir kişilik kalabalıkta en çok 1.000 yakın, en çok 70 m.
- [ ] `near_set_does_not_flicker`: sınırda duran NPC 1 saniyeden önce yakınlıktan çıkmaz.
- [ ] `danger_zone_makes_near`: oyuncudan 500 m uzaktaki aracın 6 m çevresi yakın olur, en çok 300 yer.
- [ ] `near_far_switch_is_smooth`: geçişte yatay sıçrama 0, dikey en çok 5 cm.
- [ ] 100.000 kişiyle aynılık testi.
- [ ] **Kapı:** tarama, yürüyüş ve seçim birlikte 0,29 ms. Uzak kalabalığın süresi ayrı yazılır, 4 ve 7 worker'la.

### Görev 16: Test aracı (adım 11)

**Amaç:** Molozun üstünden geçen, insana çarpan bir araba.

**Dosyalar:** `physics/vehicle.h/.cpp` (yeni), `world.*`, `samples/physics/car.h/.cpp` (yeni), `tests/physics/vehicle_tests.cpp` (yeni).

**Üretir:**

```cpp
struct VehicleId { u32 index = 0, generation = 0; };
struct WheelDesc { Vec3 anchor; f32 radius; bool steers; bool drives; };
struct VehicleDesc { BodyId body; WheelDesc wheels[4]; };     // yay, sönüm ve kuvvetler A'daki sabitler
struct VehicleControls { f32 drive; f32 brake; f32 steer; };  // -1..1, 0..1, radyan
u32 WorldDesc::max_vehicles = 0;
VehicleId World::create_vehicle(const VehicleDesc&);  void World::destroy_vehicle(VehicleId);
void World::set_controls(VehicleId, const VehicleControls&);
```

Tekerlek ışınları kendi gövdesini ve NPC gövdelerini atlar. Tekerleğin yuvarlanma direnci sabittir (0,015) ve ışın kuvvetine eklenir, Görev 11'in temas torkunu kullanmaz. Gövdesi silinen araç da silinir.

**Testler:**
- [ ] `car_rests_on_springs`: yay 11,0 cm ± %5 sıkışır, 3 saniyede durulur. `parked_car_sleeps`.
- [ ] `car_accelerates_and_brakes`: 4,0 m/s² ± %5 hızlanır, 20 m/s'den 25 m'de durur (±%10).
- [ ] `car_coasts`: boşta 10 saniyede 1,5 m/s yavaşlar (±%10).
- [ ] `car_holds_on_slope`: frenle 20 derecede 10 saniyede en çok 1 cm kayar.
- [ ] `car_over_rubble`: 5 m/s ile 20 taşın üstünden geçer, devrilmez, hiçbir taş 10 m/s'yi aşmaz.
- [ ] `car_waits_for_missing_tile`, aynılık testi. Ölçüm: 30 araç, 7 worker, en çok 0,05 ms (tahminden konan sınır).

### Görev 17: Hedef sahne ve patlama (adım 12)

**Amaç:** S6'nın tamamı, tasarımdaki süre sınırlarıyla.

**Dosyalar:** `samples/living/scene.h/.cpp` (yeni), `bench/physics_bench.cpp`, testleri.

**Üretir:**

```cpp
class LivingScene { void init(JobSystem&); void step(); World& physics(); u64 state_hash() const; };
void explode(World&, DVec3 center, f32 radius, f32 impulse);   // var olan istek kuyruğuyla
```

Yerleşim, evreler ve ölçüm protokolü A'nın "Sahneler ve ölçüm" bölümündedir. Patlama motora girmez, örneğin fonksiyonudur.

**Testler:**
- [ ] `living_scene_counts`: patlamadan sonra 2.000 ± 50 hareketli cisim, 50 NPC iki adımda ragdoll, düşen çift ve yüzey 0.
- [ ] `living_scene_same_hash_any_workers`: 960 adım. `living_scene_settles`: 960. adımda molozun en az %90'ı uyur.
- [ ] Hiçbir cisim arazinin altında değil, bütün hızlar sonlu, 0 heap.
- [ ] **Kapı, 7 worker:** patlama evresinin ortalaması 0,58 ms, en yavaş %1 1,15 ms, en kötü adım 2,3 ms, NPC 0,29 ms. 1, 4, 8 ve 16 worker ile dokunulan bayt da yazılır.
- [ ] Ardından **2. inceleme** (Görev 14-17).

### Görev 18: Görüntüleyicide yaşayan sahne

**Amaç:** Tasarımın sonunda istenen görüntü ve ekranda fizik süresi.

**Dosyalar:** `samples/viewer/living_scene.h/.cpp` (yeni), `apps/viewer/main.cpp`, `shaders/`, `tests/gpu/`.

**Üretir:** `--scene living`. Arazi, moloz gövdeleri, kapsüller, araçlar ve kalabalık çizilir. Başlıkta fizik ve NPC süresi, hareketli cisim ve yakın NPC sayısı.

**Testler:**
- [ ] Arazinin çizilen yüksekliği `terrain_height` ile 1 mm içinde aynı. NPC'nin ayağı çizimde zeminden en çok 5 cm ayrık.
- [ ] İki API'de aynı görüntü ölçüsü, kare başına 0 `new`.
- [ ] Sakin, patlama ve durulma anlarının PNG'sine gözle bakılır.

### Görev 19: Hızlandırma (koşullu)

**Amaç:** Görev 17'nin aşılan kapısını kapatmak. Kapılar geçildiyse atlanır.

Her tur tek işe tek parça verir: en yavaş evre, ölçüm tablosu, denenecek sabitler ve kabul sınırı yazılıdır. En çok beş tur. Sonra tasarımdaki sıra uygulanır: uzak ragdoll'lar az parçaya iner, ardından konsol sınırı 1.500 cisme çekilir.

- [ ] Her turda bütün testler geçer, S1-S5 en çok %2 yavaşlar, kazanç aynı komutla yeniden ölçülür.

### Görev 20: Ayrılmış çekirdek denemesi (adım 13)

**Amaç:** "Önce hepsi" ile "fizik kendi dört çekirdeğinde" düzenini karenin tamamında karşılaştırmak.

**Dosyalar:** `jobs/job_system.*`, `jobs/worker_placement.*`, `samples/living/split_runner.h/.cpp` (yeni), `bench/`, `tests/jobs/`.

**Üretir:** `u64 JobSystemDesc::core_mask = 0` (0: bugünkü yerleşim).

İki sistem kare sınırında buluşur: köprü okur ve yazar, NPC istekleri verilir, kayıtlar tüketilir, sonraki adım başlar. Adım sürerken ana sistem yalnızca ECS'teki `Pose`'u okur, `World`'e dokunmaz. Bedeli bir karelik ek gecikmedir ve sonuçta yazılır.

**Testler:**
- [ ] `core_mask_is_respected`, `two_job_systems_do_not_overlap`.
- [ ] `split_layout_same_hash`: iki düzende fizik özeti aynı.
- [ ] Ölçüm: 100.000 kişi, S6 ve çizim birlikte; 7 ve 8 çekirdek; karenin ortalaması, en yavaş %1'i ve en kötüsü. Karenin tamamını kısaltan düzen kalır, fark %3'ün altındaysa bugünkü düzen kalır.

### Görev 21: Tamburda derin gömülme (koşullu)

**Amaç:** S2'de en çok gömülmeyi 60 mm'den 30 mm'nin altına indirmek.

**21a, deneme (0,3-1 $, geçici dal):** Adım 1/120 saniye ve 2 alt adımla S2 çalışır. Çözücünün alt adımı aynı kalır, temas iki kat sık aranır. 1/240 ve 1 alt adım da ölçülür. Bu, asıl kodu yazmadan gömülmenin nereye ineceğini ve sürenin kabaca üst sınırını gösterir.

- [ ] **Kapı:** 1/120'de en çok gömülme 30 mm ya da altı. Değilse 21b yazılmaz, soru 3'ün yanıtı uygulanır.

**21a yapıldı (31 Aralık, geçici kopyada, 7 çekirdek, art arda, tek ölçüm turu):**

| Bir karede arama x alt adım | S2 ms | S2 %99 / en çok mm | S1 ms | S3 ms | S4 ms |
|---|---|---|---|---|---|
| 1 x 4 (şimdiki) | 1,15 | 9,0 / 60 | 0,17 | 0,27 | 0,47 |
| 2 x 2 | 1,52 | 7,7 / 40 | 0,22 | 0,37 | 0,62 |
| **2 x 4** | 1,57 | 4,6 / 27 | 0,42 | 0,53 | 0,78 |
| 4 x 1 | 2,12 | 7,4 / 60 | 0,36 | 0,52 | 0,92 |
| 4 x 2 | 2,28 | 4,3 / 26 | 0,51 | 0,76 | 1,08 |

2 x 4 dört sahnede de sınırı geçiyor. Pay dar: 2 x 3, 5, 6, 7 ve 8'de S2'nin en çoğu 32, 35, 27, 24 ve 28 mm. Yalnızca alt adımı artırmak yetmiyor (1 x 8: 44-67 mm). Kapı geçildi. 21b'nin %10 süre sınırına bu yolla ulaşılamaz (%36), ucuzlaması aramanın yalnızca hızlı cisimlerde tekrarlanmasına bağlı. Sahneye göre açılan bir ayar olmalı, varsayılan kapalı.

**21b, kod (5-9 $):** Alt adımların ortasında temas, renk ve hazırlama evreleri güncel duruşla bir kez daha çalışır. Çift arama tekrarlanmaz.

**Dosyalar:** `world.*`, `contacts.*`, `solver.cpp`, `solver_prepare.cpp`, `events.cpp`. **Üretir:** `u32 WorldDesc::contact_passes = 1` (1 ya da 2).

- [ ] `deflected_body_does_not_sink_into_its_neighbor`: 10 m/s küre yandaki kutuya sapar, gömülme en çok 15 mm.
- [ ] Çarpışma kaydının impulsu iki geçişin toplamıdır. `contact_passes` 1 iken özet değişmez. Aynılık testi 2 ile de geçer.
- [ ] Ölçüm: S2 hakemden geçer (%99 10 mm, en çok 30 mm), en çok %10 yavaşlar. S1, S3 ve S4 2 ile de ölçülür ama varsayılan 1 kalır.

### Her görevden sonra (yönetici oturum)

- [ ] `tools/build.ps1 -Preset release -Test`, ardından `debug`, `asan`, `stress`, `arm64` (yalnızca derleme).
- [ ] Hata çıkarsa çıktısıyla düzeltme işi. Geçince ölçüm, gerçek maliyetin bu tabloya yazılması ve commit.
- [ ] Değişen sabitler `docs/fizik-ayrinti.md`'ye gerekçesiyle yazılır.

## Göze alınan riskler

1. **Cisim süresinin payı dar.** Saniyede 60 adımdaki S3 ve S4 ölçümlerinden 1.200 ragdoll parçası ve 770 moloz yaklaşık 0,51 ms eder (tahmin), sınır 0,58 ms. Araçlar, NPC gövdeleri ve köprü kalan paya sığmayabilir.
2. **NPC süresi hiç ölçülmedi.** NPC başına yaklaşık 2 us var, kalabalık kasabada aşılabilir. Bu yüzden kapı ilk NPC görevindedir.
3. **En kötü adım.** Uyanma, 25 ragdoll kurulumu ve yeni renkler aynı adıma düşebilir, bu işlerin bir kısmı tek çekirdekte.
4. **Tambur çözülmeyebilir.** Önceki iki iş sonuç vermedi, adım ortasında bir aramanın yetmeyeceğine dair bir hesap da var.
5. **Maliyet yine taşabilir.** 1. bölüm tahmininin 2,4-3,7 katını tuttu, buradaki üst sınır da kesin değil.
