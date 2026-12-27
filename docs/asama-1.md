# 1. aşama sözleşmesi

Bellek, job system, ECS ve bunların üstünde bir kalabalık sahnesi. Sahne Godot ile karşılaştırılır.

Bu dosya, birbirinden habersiz çalışan işlerin ortak zeminidir. API'yi yazan iş tasarlar, buradaki davranışlara uyar. Uyamadığı madde varsa sonucunda yazar, sessizce atlamaz.

Yanında iki dosya var: [derleme-notlari.md](derleme-notlari.md) (bu makinede denenmiş bayraklar ve tuzaklar), [godot-karsilastirma.md](godot-karsilastirma.md).

Kapsam dışı: pencere, grafik, girdi, asset, ağ, editör, job önceliği, fiber, ECS değişiklik takibi, 64'ten çok mantıksal çekirdek.

## Klasörler

```
CMakeLists.txt, CMakePresets.json
engine/wimble/core/      tipler, assert, log, platform katmanı
engine/wimble/memory/
engine/wimble/jobs/
engine/wimble/ecs/
samples/crowd/           test ve benchmark'ın ortak kullandığı kalabalık simülasyonu
tests/                   wimble_tests.exe
tests/support/           test iskeleti, heap sayacı
bench/                   wimble_bench.exe
bench/godot/             Godot projesi ve karşılaştırma betiği
tools/build.ps1
docs/
```

- Include kökü `engine/`: `#include "wimble/memory/arena.h"`. Kaynak dosyalar başlıkların yanında durur. Her şey `wimble` ad alanında.
- Bağımlılık yönü: core, memory, jobs, ecs, samples. Alttaki üsttekini bilmez.
- `CMakeLists.txt`, `CMakePresets.json` ve `.gitignore` ilk işe aittir. Kaynaklar `CONFIGURE_DEPENDS` ile kendiliğinden toplanır, sonraki işler bu dosyaları değiştirmez.

## Kod kuralları

- C++20. Derleyiciye özgü kod yalnızca `core/platform_windows.cpp` ve `core/config.h` içinde. PlayStation Clang, Xbox MSVC kullanıyor; kod ikisine de taşınabilmeli.
- Motor kodunda istisna, RTTI, STL kapsayıcısı, `std::function` ve heap ayırma (`new`, `malloc`) yok. Ayrılmış belleğe yerleştirme (placement new) serbest. `samples/crowd` da motor kodu sayılır.
- Motor kodunda serbest başlıklar: `<atomic>`, `<bit>`, `<cmath>`, `<concepts>`, `<cstddef>`, `<cstdint>`, `<cstring>`, `<limits>`, `<new>`, `<type_traits>`, `<utility>`. `<cstdio>` ve `<cstdarg>` yalnızca `core/` altındaki .cpp dosyalarında.
- Test ve benchmark kodu STL kullanabilir. Ölçülen bölgede STL yalnızca karşılaştırma temelinin kendisi olarak bulunur.
- Hazır kütüphane yok. Test ve benchmark iskeleti de küçük ve kendi yazımımız.
- `WIMBLE_ASSERT` yalnızca denetimli derlemelerde, `WIMBLE_CHECK` her derlemede çalışır. İkisi de mesajı stderr'e yazar, `fflush(nullptr)` çağırır ve süreci `TerminateProcess` ile 3 koduyla kapatır. `abort()` kullanılmaz.
- Makrolar: `WIMBLE_ASSERTS` (`debug`, `asan`, `stress`) ve `WIMBLE_STRESS` (`stress`). `#if defined(...)` ile bakılır. `NDEBUG`'a bakılmaz, çünkü `stress` de `NDEBUG` ile derlenir.
- Fonksiyon adresi kimlik olarak kullanılmaz ve karşılaştırılmaz: `release` aynı makine kodlu fonksiyonları birleştirir.
- Kod İngilizce adlandırılır. Yorumlar Türkçe ve kısa, yalnızca koddan anlaşılmayan nedeni anlatır.
- PowerShell betikleri 5.1 ile çalışır ve yalnızca ASCII içerir.

## Derleme

| Preset | Amaç |
|---|---|
| `debug` | Optimizasyonsuz, assert açık |
| `release` | `/O2 /Ob2`, LTCG, `/arch:AVX2`, assert kapalı, hata ayıklama bilgisi var |
| `asan` | AddressSanitizer, assert açık |
| `stress` | `/O2`, assert açık, yarış noktaları açık |

- Uyarı hatadır: `/W4 /WX /permissive-`. Yalnızca `C4324` kapatılır.
- `/fp:precise`. `/fp:fast` ve `/fp:contract` yok, simülasyon tekrarlanabilir olmalı.
- `tools/build.ps1 -Preset <ad> [-Test] [-Bench] [-Clean]`: Visual Studio'yu bulur, ortamı yükler, yapılandırır, derler, istenirse test ya da benchmark çalıştırır. Hata varsa sıfırdan farklı kodla çıkar. `-Clean` `build/<preset>` klasörünü siler ve normal derlemeye devam eder.

## Platform katmanı

`core/platform.h` arayüz, `core/platform_windows.cpp` tek uygulama. Windows başlıkları başka hiçbir dosyaya girmez.

- Sanal bellek: ayır, commit et, commit'i geri ver, bırak. Commit çağrıları sayılır.
- Thread: yığın boyutu ve adla oluştur, bekle, mantıksal çekirdek maskesine bağla. Bağlama önceki maskeyi döndürür.
- Bekletme ve uyandırma: `WaitOnAddress` ailesi. Süreli ve süresiz.
- Saat: QPC, nanosaniyeye çeviri.
- İşlemci topolojisi: fiziksel ve mantıksal çekirdekler, L3 grupları. Hepsi sürecin çekirdek maskesiyle (`GetProcessAffinityMask`) kesiştirilir, boş kalan grup atılır. `std::thread::hardware_concurrency` kullanılmaz, maskeyi yok sayıyor.
- Süreç bilgisi: private bellek, `QueryProcessCycleTime`.
- `core/config.h` içinde `cpu_relax()`.

## Bellek

- Motorun bütün belleği sanal bellek katmanından gelir.
- **Bütçe:** Her sistemin bir etiketi ve başlangıçta verilen sabit bir üst sınırı var. Commit edilen bayt etikete yazılır, anlık ve en yüksek değer okunur. Sınırı aşan istek commit edilmez.
- **Başarısızlık:** Sanal bellek, arena ve blok havuzu null ya da false döner ve `[[nodiscard]]`'dır. Kare belleği, ECS dünya işlemleri ve komutlar `WIMBLE_CHECK` kullanır; mesajda etiket, istenen ve sınır yazar.
- **Arena:** Büyük adres aralığı ayırır, gerektikçe commit eder. İşaret alıp geri sarma, sıfırlama. Sıfırlama commit'i korur. Hizalama 1 ile 4096 arasında. Geri sarma yalnızca sahibi tek olan arenada kullanılır ve araya `wait`, `submit` ya da `parallel_for` giremez.
- **Kare belleği:** Worker başına arena, iki kare dönüşümlü. N. karede alınan bellek N+1. karenin sonuna kadar geçerli. Yalnızca kare değişiminde sıfırlanır, geri sarma sunmaz: `wait` aynı worker'da başka işleri de çalıştırır ve geri sarma onların belleğini silerdi. Her arena başlangıçta ayarlanabilir sabit bir boyutu commit eder (varsayılan 256 KB), aşılırsa 64 KB adımlarla büyür. Bellek modülü job system'i bilmez, yuva numarasını çağıran verir.
- **Blok havuzu:** Sabit boyutlu bloklar, birden çok thread'den alınıp geri verilir. Boş liste bağları blokların içinde değil, ayrı bir `atomic<uint32_t>` dizisinde durur. Liste başı tek bir 64 bit atomiktir: 32 bit indeks ve her değişimde artan 32 bit etiket.
- **asan:** Yalnızca commit edilmiş aralık zehirlenir. Commit geri verilmeden ya da aralık bırakılmadan hemen önce zehir kaldırılır, çünkü `VirtualFree`'den sonra da kalır.
- **debug:** Geri verilen bellek belirgin bir desenle doldurulur.

**Heap sayacı** (`tests/support/heap_counter.h` ve `.cpp`): test ve benchmark programlarının ikisine de derlenir. Bu dosya `malloc` ve derleyiciye özgü kod yasağından muaf. `new(size_t)`, `new(size_t, align_val_t)` ve bunların `delete`'leri değiştirilir, diğer biçimler bunlara yönlenir. `malloc` yalnızca `_DEBUG` varken ve ASan yokken `_CrtSetAllocHook` ile sayılır. İki sayaç toplanmaz, ayrı raporlanır. Sıfır ayırma testi önce bilerek bir ayırma yapıp sayacın arttığını doğrular.

## Job system

- Worker sayısı ayarlanır, varsayılan sürecin kullanabildiği mantıksal çekirdek sayısı. Açıkça istenen sayı bunu aşabilir. Çağıran thread 0. worker'dır.
- `submit`, `wait`, `parallel_for` ve TaskGraph yalnızca sistemin worker'larından çağrılır. Thread'e özgü worker numarasının varsayılanı geçersiz bir değerdir. Worker olmayan thread'in çağrısı `WIMBLE_CHECK` ile durur.
- **İş:** 64 bayt: fonksiyon, sayaç, 48 bayt yük. Yük `trivially_copyable`, `trivially_destructible` ve en çok 16 bayt hizalı, `static_assert` ile denetlenir.
- **Kuyruk:** Worker başına sabit kapasiteli Chase-Lev kuyruğu, işler değer olarak durur. Bellek sıraları için temel: Lê ve diğerleri, 2013, "Correct and Efficient Work-Stealing for Weak Memory Models". `top` ve `bottom` `std::int64_t` (makaledeki `size_t` boş kuyrukta taşar). Kapasite ikinin kuvveti, doluluk `bottom - top >= kapasite`. Yuvalar relaxed atomik kelimelerle kopyalanır. Çalma üç sonuç döner: iş, boş, yarış kaybedildi.
- **Dolu kuyruk:** İş, gönderen thread'de hemen çalışır. Bu yüzden gönderen, işin ihtiyaç duyduğu bir kilidi tutamaz ve iş, gönderenin sonradan yapacağı bir şeyi bekleyemez.
- **parallel_for(adet, tane, fonksiyon):** Aralığı ikiye bölerek yayar. Yarıları topluca yayınlar: sayaç bir kez artar, tek çit, sonra en çok yayınlanan iş sayısı kadar uyandırma. Tane 0 ise 1 sayılır, adet 0 ise hemen döner.
- **Sayaç:** Çoğunlukla bekleyenin yığınında, kendi önbellek satırında durur. Sayacı sıfıra indiren iş, azaltmadan sonra sayacın belleğine dokunamaz. Azaltma acq_rel, sıfırı görme acquire.
- **Kim neyi bekleyebilir:** Bir iş yalnızca kendi gönderdiği işleri ve onların gönderdiklerini bekler. `wait` başka işleri aynı yığında çalıştırır; onlardan biri altta askıda duran bir işi beklerse ikisi de bitmez. Başka bağımlılıklar TaskGraph ile kurulur. Denetimli derlemede aynı yığında askıda duran bir işi beklemek assert ile durur.
- **TaskGraph:** Düğümler ve bağımlılıklar bir kez kurulur, bellek ayırmadan tekrar tekrar çalışır. Kök listesi kurulumda çıkarılır. Bütün bağımlılık sayaçları ilk düğüm gönderilmeden kurulur. Tek bir bitiş sayacı vardır; her düğüm onu ardıllarını dolaştıktan sonra azaltır ve sonra grafın belleğine dokunmaz. Kuyruğa sığmayan hazır düğümler özyinelemeyle değil, düğümlerin içindeki bir bağ alanıyla listelenip döngüde çalıştırılır. Aynı graf aynı anda iki kez çalıştırılırsa `WIMBLE_CHECK`. Boş graf hemen döner.
- **Uyuma:** İş bulamayan worker saatle ölçülen kısa bir süre döner (ayarlanabilir, varsayılan 20 us), sonra uyur. Uyuyan yoksa `submit` sistem çağrısı yapmaz.
  - Gönderen: işi yayınlar, `atomic_thread_fence(seq_cst)`, uyuyan bilgisini okur, uyuyan varsa uyandırma değerini değiştirip birini uyandırır.
  - Uyuyan: uyandırma değerini okur, kendini uyuyan olarak yazar, `atomic_thread_fence(seq_cst)`, bütün kuyrukları, beklediği sayacı ve kapanış bayrağını yeniden denetler, sonra okuduğu değerle uyur. Denetimde bir yarış kaybedilirse denetim baştan yapılır.
  - Devir: gönderenin uyandırdığı worker, o uyandırmayı bir işe borçludur. İş aramadan dönerse, ya da bir iş alır ve kuyruklarda başka iş kalırsa, uyuyan bir worker'ı uyandırıp borcu ona devreder. Arayıp bütün kuyrukları boş bulursa borç biter, çünkü o işi başkası almıştır. Kaybedilen yarış boş sayılmaz: worker borcu varken uyumaz, yeniden arar.
  - Uykular süresizdir. Kayıp uyandırma zaman aşımıyla gizlenmez, testte kilitlenme olarak görünür.
- **wait(sayaç):** Önce iş arar, kısa süre döner, sonra uyuyabilir. Sayacı sıfıra indiren iş, o sayaçta uyuyanı mutlaka uyandırır ama boştaki worker'ları uyandırmaz (31 uyuyanla ortak adreste `WakeByAddressAll` çağırana 110 us tutuyor). Bekleyenler boştakilerden ayrı bir adreste ya da worker başına adreste uyur. Kimin uyandırılacağı azaltmadan sonra sayaçtan okunamaz: bilgi azaltmanın döndürdüğü değerde ya da sistemin kendi belleğinde durur.
- **Topoloji:** Worker sayısı bir L3 grubunun fiziksel çekirdek sayısını aşmıyorsa hepsi L3'ü en büyük gruba konur (2. aşamada değişti). Aşıyorsa gruplara sırayla dağıtılır (`i mod grup sayısı`, dolan grup atlanır). Gruptaki worker sayısı fiziksel çekirdek sayısını aşmıyorsa maske her fiziksel çekirdekten tek mantıksal çekirdek içerir, aşıyorsa grubun tamamıdır. Bağlama kapatılabilir. Çalma önce aynı gruptan denenir.
- **Kapanış:** 0. worker çağırır. Kuyrukları boşaltır, bayrağı koyup herkesi uyandırır, worker'lar kendi kuyrukları boşken çıkar, 0. worker onları bekleyip kalan işleri çalıştırır. 0. worker'ın eski çekirdek maskesi geri yüklenir.
- **Sayaçlar:** Worker başına çalıştırılan, çalınan, satır içi çalıştırılan, uyunan, yapılan uyandırma çağrısı. Relaxed atomik, yalnızca sahibi load ve store ile artırır, ayrı önbellek satırında.
- **Yarış noktaları:** `stress` derlemesinde atomik adımların arasına rastgele kısa beklemeler koyan bir makro, diğerlerinde boş. MSVC'de ThreadSanitizer yok, yerine bu ve kod incelemesi kullanılıyor.

## ECS

- **Entity:** 32 bit indeks, 32 bit nesil. Nesil 0 geçersizdir. Nesli en büyük değere ulaşan yuva yeniden kullanılmaz. Silinmiş entity'nin tutamacı da hiç verilmemiş tutamaç da geçersizdir.
- **Bileşen:** `trivially_copyable`, en çok 64 bayt hizalı. Açık kayıt, süreç genelinde. Kalıcı kimlik kayıtta verilen ad metninin 64 bit özetidir, çakışma `WIMBLE_CHECK`. Maskelerdeki sıkı indeks ayrıdır ve kayıt çağrılarının sırasıyla verilir. Aynı tip ve adla yeniden kayıt aynı indeksi döner. Statik başlatıcılardan kayıt yapılmaz. Boş tipler etikettir, chunk'ta yer tutmaz. En az 256 tip.
- **Chunk:** 16 KB, bileşen başına ayrı ve 64 bayt hizalı dizi. Entity dizisi chunk'ın içindeki ilk dizidir. Üst veri (dolu satır sayısı gibi) chunk'ta değil, archetype'taki sıkı dizilerde durur, yoksa 16 KB hizalı başlıklar aynı L1 kümesine yığılır. Kapasite, bütün diziler için `align64(n * boyut)` toplamı 16384'ü aşmayan en büyük `n`. `n` sıfırsa bileşen adlarını yazan `WIMBLE_CHECK`.
- Entity tablosu sanal bellek üzerinde büyür, taşınmaz.
- **Sorgu:** Okunan ve yazılan bileşenler, `With` ve `Without`. Chunk ve entity bazında dolaşma, ikisinin de paralel sürümü. Archetype listesi yalnızca archetype oluşturulurken güncellenir, dolaşırken değişmez. Sorgu yalnızca alındığı dünyada ve o dünya yok edilene kadar kullanılır, denetimli derlemede assert yakalar.
- **Yapısal değişiklik:** Entity oluşturma, silme, bileşen ekleme, çıkarma. Sistem çalışmazken doğrudan yapılır. Sistemler çalışırken doğrudan yapısal değişiklik ve yeni sorgu oluşturma `WIMBLE_CHECK`; o sırada komut kaydedilir.
- **Komutlar:** Güncellemedeki bütün sistemler bittikten sonra çağıran thread'de bir kez, sırayla uygulanır. Aynı güncellemedeki sistemler sonucu görmez.
  - Sıra anahtarı: sistemin kayıt sırası, sistem içindeki paralel çağrı numarası, parçanın ilk öğe indeksi, parça içindeki sıra. Çalıştıran worker sırayı etkilemez.
  - Kayıt sırasında oluşturma gerçek `Entity` döndürmez. Yalnızca aynı akıştaki sonraki komutlara hedef olabilen `PendingEntity` döner. Bileşen verisine yazılamaz.
  - Ölü entity'ye verilen komut atlanır ve sayılır. Var olan bileşeni eklemek değerini değiştirir, olmayanı çıkarmak etkisizdir, son yazan kazanır.
  - Komut arenaları büyüklüğünü güncellemeler arasında korur. `commands` etiketi sınırının yarısını aşmışsa güncellemenin sonunda başlangıç boyuna iner, yoksa toplam worker sayısıyla büyürdü. Tek güncellemenin ihtiyacı sınırı aşarsa süreç durur. Sınır, süreçteki bütün Schedule'ların ortağıdır.
- **Sistemler:** Her sistem okuduğu ve yazdığı bileşenleri ve kaynakları bildirir. Kaynak, bileşen olmayan paylaşılan veridir (kalabalık ızgarası gibi) ve çakışma hesabına aynı kuralla girer. Aynı nesne yeniden kaydedilirse ilk kaydın indeksi döner. Çakışmayanlar aynı anda çalışır, çakışanlar kayıt sırasını korur. Çalıştırma TaskGraph üzerinden.
  - Sistem gövdesi kimliğini ve bildirdiği erişimi taşıyan bir bağlamı parametre olarak alır, her paralel parça kendi komut yazıcısını parametre olarak alır. İkisi de thread-local tutulmaz, çünkü bekleyen thread başka sistemin işini çalıştırır. Parçanın içinden açılan `parallel_for` içinde komut kaydedilemez, assert yakalar.
  - Denetimli derlemede bildirilmemiş erişim yakalanır.
  - Sistem başına iki süre kaydedilir: baştan sona duvar süresi (bekleme sırasında çalıştırılan başka işleri içerebilir) ve sistemin kendi işlerinin toplam süresi. Süre chunk başına değil, iş başına ölçülür.
- **Tekrarlanabilirlik:** Aynı girdi, kaç worker olursa olsun, dünyayı bit bit aynı duruma getirir. Derleyiciler arasında da aynı kalması için Clang preset'leri `-ffp-contract=off` ile derlenir.

## Kalabalık sahnesi

`N` ajan, `R` = 2 m, `dt` = 1/60 s. Kenar `L = sqrt(2 * N)`, alan XZ düzleminde `[0, L]`. Saklanan değerler float32.

Her adım:

1. Adımın başındaki konumlardan ızgara kurulur. Eksen başına hücre `c = max(1, ceil(L / R))`, hücre `min(int(konum / R), c - 1)`. Izgara, konumların hücre sırasına dizilmiş kopyasını tutar. Hücre içinde ajan numarası sırası.
2. `d = normalize(goal - pos) * pref_speed`. Sıfır vektörün normalize'ı sıfırdır.
3. `push = 0`. 3x3 hücrede her `j != i` için `r = |pos_i - pos_j|`, `0 < r < R` ise `push += (pos_i - pos_j) / r * (1 - r / R)`. Sıra: z satırı -1, 0, +1; içinde x -1, 0, +1; içinde ajan numarası.
4. `v += (d + push * 4 - v) * min(1, 8 * dt)`. `|v| > 2.5` ise 2,5 m/s'ye kısaltılır.
5. `pos += v * dt`, `[0, L]` aralığına sıkıştırılır.
6. Yeni konum hedefe 1 m'den yakınsa hedef sayacı `g` bir artar ve yeni hedef üretilir. Adım başına en çok bir kez.
7. 3x4 matris yazılır. `f = v / |v|` için satırlar `(fz, 0, fx, x)`, `(0, 1, 0, 0)`, `(-fx, 0, fz, z)`. `|v| < 1e-6` ise önceki dönüş korunur, başlangıçta birim matristir.

Rastgele sayı, `i` ajan numarası (0'dan), `k` kanal, bütün işlemler işaretsiz 32 bit:

```
h = i * 0x9E3779B1 + k * 0x85EBCA77
h ^= h >> 16;  h *= 0x21F0AAAD
h ^= h >> 15;  h *= 0x735A2D97
h ^= h >> 15
u = (h >> 8) * 2^-24
```

Kanal 0 başlangıç x, 1 başlangıç z, 2 `pref_speed = 1 + 0.8 * u`, `3 + 2g` ve `4 + 2g` `g`. hedefin x ve z'si (ilk hedef `g = 0`). Nokta `u * L`. Başlangıç hızı sıfır.

Denetim: `h(1,0) = 0x229DE055`, `h(7,1) = 0x8B877B07`, `h(999,2) = 0x8717D615`, `h(99999,3) = 0x0CCAB32F`, `h(99999,40) = 0x83F25B25`.

- Ajan numarası bir bileşendir. Durum özeti konum, hız, hedef ve hedef sayacının bitlerinden, alan alan, ajan numarası sırasıyla hesaplanır.
- Ajan sayısıyla büyüyen diziler (ızgara, sıralı konumlar) kare belleğinden alınmaz, kurulumda bir kez ayrılır.
- Izgara kurulumu da paralel olmalı. 100.000 ajanda tek thread'li kurulum, 32 worker'daki adımın yaklaşık yarısını tutar.

## Testler

- Her modülün testi var. Davranış bozulunca test de bozulmalı. Her zaman geçen test yazılmaz.
- `wimble_tests [--filter ad] [--list] [--repeat n]`.
- **Gözcü:** Testlerin artırdığı ilerleme sayacı 30 saniye değişmezse durumu yazıp süreci 3 koduyla kapatır.
- **Süreci kapatması beklenen durumlar:** Program kendini `--child <ad>` ile yeniden başlatır, çıkış kodunu ve stderr mesajını denetler. `WIMBLE_ASSERT`'e dayanan testler yalnızca `WIMBLE_ASSERTS` varken derlenir.
- En az şunlar:
  - **Bellek:** hizalama, geri sarma, bütçe aşımı, kare ömrü, çok thread'li havuz, asan'da zehirli adres denetimi.
  - **Jobs:** iç içe `parallel_for`, adet 0 ve tane 0, dolu kuyruk, hiç kullanılmamış kuyruktan alma, tek worker, yığındaki sayaç, worker olmayan thread'den çağrı, beklemeden kapatma. Boştakiler uyuduktan sonra uyuyan bekleyenin uyanması. Uyuyan worker'a tek iş gönderme, çok kez. Kur ve kapat: 2 worker ile 20.000, 32 worker ile 500 döngü (`debug` ve `asan`'da onda biri).
  - **TaskGraph:** sıra, aynı grafın en az 10.000 kez arka arkaya çalışması ve her düğümün tam bir kez çalışması, dolu kuyrukla 10.000 düğümlük zincir.
  - **ECS:** eski tutamaç, chunk sınırı, yalnızca etiketli archetype, chunk'a tek entity sığan archetype, ekleyip çıkarınca verinin korunması, sorgunun yeni archetype'ı görmesi, bildirilmemiş erişim, aynı kaynağı yazan ve okuyan sistemlerin sırası. Komutların 1, 2, 7 ve 32 worker'da aynı dünyayı vermesi. Rastgele işlemlerin basit bir referans modelle karşılaştırılması.
  - **Kalabalık:** N = 1.000, 5.000 ve 10.000 için 1, 2, 7 ve 32 worker'da aynı durum özeti (5.000'de kenar tam hücre sınırına gelir). 60 karelik ısınmadan sonraki 300 karede 0 heap ayırma ve 0 commit. Basit, tek thread'li, ECS'siz bir referans uygulamayla bit bit aynı sonuç, 100.000 ajanda da. 1.000 ajanın 60 adım sonraki durum özeti her derleyicide `0x5277AE02A8B90280`.

## Ölçüm

- `wimble_bench [--filter ad] [--json dosya]`. Isınma, tekrarlar, ortanca, en düşük ve p99.
- Ekrana ve JSON'a preset, makine, derleyici, worker sayısı, süreç maskesi, worker maskeleri ve commit yazılır. Preset `release` değilse uyarı basılır. Commit çalışma anında `WIMBLE_COMMIT` ortam değişkeninden okunur, onu `build.ps1 -Bench` doldurur.
- Karşılaştırma temeli de ölçülür: arena için `malloc`, job system için `std::thread` ve `std::for_each(par)`.
- **Boş iş:** Sayaçlı işlerle, bir turda kuyruk kapasitesinden az. Satır içi çalıştırılan 0 olmalı. Toplu gönderme ve tek tek gönder-bekle ayrı satırlarda. 8 ve 32 worker'da, diğerleri uyurken gönderme maliyeti ve iş başına uyandırma çağrısı da yazılır.
- **Ölçekleme:** `T1 / (n * Tn)`, 2, 4, 8, 16 ve 32 worker. Aynı süreçte, aynı bağlama kuralıyla, belleğe dokunmayan ve işlem hacmiyle sınırlı bir SIMD döngüsüyle.
- **ECS dolaşma:** `pos += vel * dt`, bileşenler `{float x, z}`, 1 worker. Temel, bileşen başına tek parça ve 64 bayt hizalı dizi: aynı struct'lar, aynı çekirdek fonksiyon. 10.000, 100.000 ve 1.000.000 entity.
- **Kalabalık:** 1.000, 10.000, 50.000 ve 100.000 ajan; 1, 8, 16 ve 32 worker. 60 adım ısınma, 61-360 arası ölçülür. Sistem süreleri ayrıca yazılır.
- Hedefler. Tutmazsa sebebiyle yazılır, ölçüm hedefe uydurulmaz:
  - Arena ayırma 5 ns altında.
  - Boş iş gönderme ve çalıştırma, 1 worker'da 50 ns altında.
  - Ölçekleme 16 worker'da en az %80.
  - ECS dolaşma, 100.000 entity'de tekrarların en düşük süresiyle, temelin en çok %10 gerisinde.

## İş bölümü

- Kodu `claude -p` işleri yazar. Bu işler derleme çalıştıramaz, o yüzden bitirmeden önce yazdıklarını derleyici gözüyle yeniden okurlar.
- Derleme, test, ölçüm ve inceleme etkileşimli oturumda yapılır. Bulunan hatalar yeni bir iş olarak geri gönderilir.
- Her işin maliyeti ve sonucu `docs/asama-1-sonuc.md` dosyasında toplanır.
