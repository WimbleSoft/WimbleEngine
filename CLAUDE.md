# Oyun motoru

Sıfırdan yazılan, üretim seviyesinde bir 3D oyun motoru. Bu dosya 27 Aralık 2026'daki planlama sohbetinin özeti.

## Durum

- 27 Aralık 2026: Fatih C++'ı seçti, 1. aşama bitti. Ne elde edildiği, ne harcandığı ve bilinen sınırlar: `docs/asama-1-sonuc.md`. Kodun uyduğu sözleşme: `docs/asama-1.md`.
- 2. aşama 27 Aralık'ta bitti, kodu `main` dalında. Sonuç, ölçümler ve denenmeyenler: `docs/asama-2-sonuc.md`. Sözleşme: `docs/asama-2.md`. Yeni bir aşamaya Fatih "başla" demeden geçme.
- Sıradaki iş fizik motoru (Fatih, 28 Aralık). Tasarım: `docs/superpowers/specs/2026-12-28-fizik-motoru-design.md`, sabitler ve biçimler: `docs/fizik-ayrinti.md`, araştırma: `docs/fizik-arastirma.md`. Fatih tasarımı ve 1. bölümü 28 Aralık'ta onayladı, 2. bölüm ayrı onay ister. Plan: `docs/superpowers/plans/2026-12-28-fizik-cekirdegi.md`.
- Bir program ya da kütüphane indirmeden önce Fatih'e sor.
- Kurulu: Visual Studio 2026 C++ (MSVC 14.52), Windows SDK 10.0.26100, Git. CMake 4.3 ve Ninja Visual Studio'nun içinde, PATH'te değil. Vulkan SDK 1.4.370.0 `C:\VulkanSDK` altında. MSVC'nin ARM64 derleyicisi yalnızca Visual Studio Build Tools'ta kurulu, `build.ps1 -Preset arm64` onu kendisi bulur.
- `.tools/` (git'e girmez): Godot 4.8, dışa aktarma şablonu ve godot-cpp, yalnızca `bench/godot/run.ps1` kullanıyor. Box3D (804557e, Fatih 28 Aralık'ta izin verdi) yalnızca hız ölçüsü, motora girmez. `shared/benchmarks.c` içinde piramit sayısı 14x14'ten 6x6'ya indirildi.
- Unreal Engine 5.9 `D:\Epic Games\UE_5.9` klasöründe kurulu. `bench/unreal/run.ps1` onunla aynı kalabalığı ve hafif döngüyü ölçer, sonuç: `docs/unreal-karsilastirma.md`.
- Derleme ve test: `tools/build.ps1 -Preset release -Test`. Diğer preset'ler `debug`, `asan`, `stress`, `arm64` (yalnızca derleme).

## Fatih'in kararları

- Motor sıfırdan yazılacak, kodu Claude yazacak.
- Çekirdek dili C++.
- En önemli hedef verim: CPU, RAM ve GPU'yu Unity ve Unreal gibi motorlardan daha verimli kullanmak.
- 3D. Grafik API'leri: DirectX, Vulkan, OpenGL.
- Platformlar: PC, PlayStation, Xbox. Linux da olabilir.
- Gerçek bir oyunu yayınlayabilecek seviyede olacak.
- Kapsam yalnızca motor. Oyun içeriği ayrı bir iş.
- Amaç (27 Aralık): gerçek olayların yaşandığı ve bir bilginin oyundaki bütün nesneler arasında iletilebildiği açık dünya. Etkileşim çoğunlukla yapay zekâ ile yapay zekâ, yapay zekâ ile oyuncu arasında. Ses gerçek fizikten çıkar. Araç, su, insan, hayvan ve yer çekimi gerçekçi fizikle hareket eder. Unreal'deki fazlalıklar olmadan, bu amaca uygun daha rafine bir motor.
- Odak motor sistemleridir, oyun mekaniği değil: Lumen ve Nanite'den iyi çalışan ışık ve render, Chaos ve PhysX'ten verimli fizik (27 Aralık).
- Önce fizik motoru yapılır, "optimum verimlilik gerekli" (28 Aralık).
- Fizikte oyunu etkileyen her cisim işlemcide, yalnızca görüntü olanlar ekran kartında. Hedef aynı anda 2.000 hareketli cisim ve tam kapsülle, yer çekimiyle yürüyen 1.000 yakın NPC. Uzaktaki NPC yalnızca zemin yüksekliğini izler (28 Aralık).
- Sistemler birbiriyle haberleşir. Birkaç çekirdek ayrı ayrı bu sistemlere ayrılır, kalanlar birlikte omurgayı taşır (27 Aralık).
- Fatih'in Unreal'de rahatsız olduğu görüntü: sürekli bulanıklık ve karakterlerin çevresindeki ince hale (27 Aralık).
- Yalnızca oyun motoru. Film, archviz gibi oyun dışı kullanımlar için özellik eklenmez (27 Aralık).
- Büyük ölçekli oyunlarda en az 60 fps hedeflenir (27 Aralık).
- Gelecek konsol nesline ve ARM işlemcilere hazır olunacak (27 Aralık).
- Oyun verisi 16 KB'lık bloklarla ECS'te durur. Oyuncu, boss, kapı gibi tekil nesneler için üstünde bir actor katmanı olur (27 Aralık).
- Kod, derleme, test ve çalıştırma Fatih'in Windows makinesinde yapılacak. Bulut oturumu kullanma.
- Ultra aboneliğiyle gelen aylık 200 $ API kredisi bu projede kullanılacak.

## Onay bekleyen öneriler

Bunları Claude önerdi, Fatih henüz onaylamadı. Varsayılan alınıyorlar, 27 Aralık'ta Fatih'e yazıldı.

1. **Grafik sırası: önce Vulkan ve DX12.** OpenGL'i Fatih istedi, Claude önermiyor: verime katkısı yok, bakım yükü getiriyor. Onayı olmadan kapsamdan çıkarma, sona bırak.
2. **Başarı ölçütü:** aynı sahne, aynı ekran kartı, eşit görüntü kalitesi, daha az milisaniye. Aydınlatmada rakip Lumen.
3. **Hazır kütüphaneler:** pencere ve girdi için SDL3, ses için FMOD ya da Wwise, shader derlemek için DXC. Fatih bunların da sıfırdan yazılmasını isterse süre tahminleri uzar. Fizik için Jolt öneriliyordu, Fatih kendi motorumuza odaklanılmasını istedi (27 Aralık). O zaman Jolt ve Box3D hazır parça değil, ölçü olur ve 3. aşama uzar.

## Mimari ilkeler (öneri)

- **CPU:** Simülasyon baştan bütün çekirdeklere dağıtılır, tek bir oyun thread'i olmaz.
- **Çekirdek düzeni:** Fizik gibi büyük bir sistem, aynı önbelleği paylaşan kendi çekirdek grubunda çalışır. İşi bitince o çekirdekler omurgaya yardım eder. Geç kalmaması gereken ses ve diskten yükleme hep ayrı kalır. Tam ayrılmış düzen de ölçülür, hızlısı kalır.
- **Haberleşme:** Bir sistem sonucunu ortak belleğe bir kez yazar (örneğin çarpışmanın yeri ve kuvveti), ses, yapay zekâ ve görüntü aynı kaydı kopyalamadan okur.
- **Veri:** ECS, struct-of-arrays, önbellek dostu erişim. Blok boyutu 3. aşamanın sahnesinde 4 ve 7 çekirdekle yeniden ölçülür. ECS'in düz diziye göre kaybı karenin %1'ini aşarsa karar yeniden açılır.
- **Actor katmanı:** Actor kendi verisini tutmaz, ECS'teki entity'ye erişen ince bir arayüzdür, yani eşitlenecek ikinci kopya olmaz. Mermi, kalabalık ve trafik gibi çok sayıdaki nesneler doğrudan ECS sistemleriyle yazılır. Actor başına maliyet yazılınca ölçülür. Unreal'da nesne başına bir actor'ın maliyeti: `docs/unreal-karsilastirma.md`.
- **RAM:** Her sistemin sabit bütçesi olur. Kare içinde heap'ten bellek ayrılmaz, arena ve havuz kullanılır. Dünya parça parça yüklenir.
- **GPU:** Render graph, bindless kaynaklar, önceden oluşturulmuş PSO'lar, build sırasında HLSL'den derlenmiş shader'lar.
- **Aydınlatma:** Radiance cache ve donanım ray tracing, az ışın, düşük çözünürlükte toplama. Kaliteyi ölçmek için ayrıca yavaş ama doğru bir referans path tracer.
- **Platform:** Her grafik API'si ortak bir arayüzün arkasında ayrı backend olur. Konsol backend'leri sonradan eklenebilmeli.
- **Konsol SDK'ları:** İçerikleri gizlilik anlaşmasına tabi. Şartlara bakılmadan bu depoya konmamalı ve Claude ile paylaşılmamalı. Fatih paylaşırsa uyar.

## Gelecek nesil (öneri)

Donanım bilgisi ve kaynaklar "Referans sayılar" bölümünde. PS6 rakamları sızıntı, kesinleşince güncelle.

- **60 fps:** Bütün sistemler 16,6 ms'ye sığar. Kare üretme (frame generation) ile çıkan kare sayılmaz. Çözünürlük GPU yüküne göre değişir. Simülasyon adımı çizimden ayrı olur, uzaktaki varlıklar daha seyrek güncellenir.
- **CPU:** Hedef oyuna 7 çekirdek. Taşınabilir cihaz için 4 çekirdekte de çalışmalı. Kalabalık testleri 4 ve 7 çekirdekle sınırlı da ölçülür.
- **Bellek bant genişliği:** GPU gücü bant genişliğinden hızlı artıyor. Render geçişleri okudukları ve yazdıkları bayt için de bütçe alır.
- **GPU:** Işın izleme ve yapay zekâyla büyütme/gürültü giderme baştan arayüzde yer alır, ama ikisi de olmadan çalışan bir yol kalır. GPU kendi işini üretir (indirect çizim, sonra work graphs).
- **ARM:** x86'ya özgü kod tek başlıkta toplanır, SIMD ince bir katmanın arkasında SSE/AVX ve NEON olur. ARM'ın bellek sıralaması daha gevşek, job system gerçek ARM işlemcide sınanmadan hazır sayılmaz.

## Ölçüm

- Ölçmeden verim iddiasında bulunma. Önce ölç, değiştir, yeniden ölç.
- Kare bütçesi 60 fps için 16,6 ms, 30 fps için 33,3 ms. Motor her sistemin süresini kendisi kaydeder.
- Kare başına 0 bayt heap ayrıldığını doğrulayan testler olur.
- Kritik fonksiyonların benchmark'ı olur, sonuçlar sürümler arasında karşılaştırılır.
- Motor bir kareyi PNG'ye, GPU sürelerini metin dosyasına yazabilir. Claude görüntüyü ve ölçümü buradan kontrol eder.
- Durma kuralı (öneri): art arda beş tur toplam %5'ten az kazandırırsa o parçayı bitmiş say.

## Aşamalar

| Aşama | İçerik | Süre tahmini | API karşılığı |
|---|---|---|---|
| 1 (bitti) | Bellek, job system, ECS, Godot ile karşılaştırma | Tahmin aynı gün, gerçek 5 saat 45 dakika | Tahmin 5-18 $, gerçek 24 $ kredi ve plan limitinden 260 $'lık token |
| 2 (bitti) | Pencere, grafik arayüzü, Vulkan ve DX12 ile ilk görüntü | Tahmin birkaç akşam, gerçek yaklaşık 2 saat | Tahmin 40-85 $, gerçek 22 $ kredi ve haftalık plan limitinin %1'i |
| 3 | Açık dünya demosu: actor katmanı, dünya yükleme, kalabalık, animasyon, fizik, aydınlatma | 1-2 ay | 50-175 $ |
| 4 | Üretim seviyesi: editör, asset pipeline, farklı ekran kartları, optimizasyon | En az bir yıl | 200-1.050 $ |
| 5 | PlayStation ve Xbox | Sony ve Microsoft onayına bağlı | Tahmin yok |

- Lumen'le ilk karşılaştırma başlangıçtan 3-6 hafta sonra.
- **Fizik, 3. aşamanın ilk parçası (28-31 Aralık):** 1. bölüm bitti, `claude/engine-goals` dalında, `main`'e birleştirilmedi. Chaos'a karşı eşit kararlılıkta 5,7 kat hızlı, tamburda gömülme sınırı açık: `docs/fizik-karsilastirma.md`. 2. bölüm (araç, NPC yürüyüşü, su) onay bekliyor.
- Süreler haftada 4-5 akşam ve akşamda 3 test turu varsayıyor.
- 3. aşama ve sonrası tahmin. Bir aşama bitince gerçek süre ve token kullanımıyla tabloyu güncelle.
- 1. aşamada kodu yazdırmak tahminin üst sınırının 1,3 katına mal oldu. Planlama, inceleme ve doğrulama API fiyatıyla bunun yaklaşık 11 katı tuttu ve plan limitinden düştü. 2. aşamada iş bölümü değişince tahminin altında kaldı. Sonraki aşamaların rakamı aşama başlarken hesaplanacak.

## Kredi ve token

- Etkileşimli oturum Ultra limitinden harcar, API kredisi orada geçmez.
- `claude -p`, krediye bağlı Console organizasyonunun API anahtarıyla çalışınca krediden harcar. Uzun ve tarifi net işleri buna ver: testleriyle bir modül, bir benchmark'ı hızlandırma, gece kod taraması.
- **İş bölümü (Fatih'in isteği, 27 Aralık):** Etkileşimli oturum yalnızca yönetir: kısa sözleşme, iş tarifi, derleme, test, ölçüm, sonucu kontrol etme. Kod, testler, hata düzeltme ve inceleme CLI işlerine verilir. Etkileşimli oturumda inceleme ajanı açılmaz, düzeltme önce burada denenip sonra CLI'ya yazdırılmaz.
- Her `claude -p` çalıştırmasına `--max-budget-usd` ile üst sınır koy.
- İşler medium eforla çalışıyor. Yetti: 1. aşamada on iki işin dokuzu, 2. aşamada beş kod işinin beşi ilk seferde derlendi ve testleri geçti. Fatih'in kararı: kod zayıf kalırsa max efor ve UltraCode. Zayıf olup olmadığını bağımsız inceleme söyler.
- Fatih, CLI işlerinin alt ajan açmasına, max efora ve UltraCode'a izin verdi (27 Aralık). İş dosyasında `"ultracode": true`. Harcama sınırları: iş başına 10 $, 31 günde 200 $ (Fatih 31 Aralık'ta 180'den çıkardı). 1. aşamadaki 26 inceleme ajanı API fiyatıyla yaklaşık 200 $ tuttu, yani böyle bir inceleme krediye sığmaz. Az ajan aç, kapsamlarını dar tut.
- **Düşünme işi de CLI'da (Fatih'in isteği, 31 Aralık):** Neden arama ve çözüm tasarımı da işe verilir. İşe ölçüm tablosu ve adım adım iz ver, denenecek sabitleri sor. İşler derleyemez, hedef ve kabul sınırı yazılı olsun.
- `claude -p` işlerini Fatih'e girdirme. `.claude-runner\inbox` klasörüne iş dosyası bırak, Windows oturumu açılınca arka planda başlayan çalıştırıcı işler. Biçim: `tools/claude-runner/README.md`. Çalıştırıcıyı Claude başlatmaz, çünkü masaüstü uygulamasından başlayan işler krediden düşmüyor.
- API anahtarı çalıştırıcı için Fatih'in bilgisayarında Windows şifrelemesiyle saklanır, anahtarı yalnızca Fatih girer. Depoya, bu dosyaya ya da sohbete yazılmaz. Claude anahtar dosyasını açmaz.
- Kullanılmayan kredi her fatura döneminin sonunda silinir.
- Kullanılmayan eklentiler kapalı kalsın, tanımları her adımda yeniden okunuyor.

## Çalışma şekli

- Fatih'le Türkçe konuş.
- Yeni bir aşamaya başlamadan önce ne yapacağını kısaca anlat ve onayını al.
- Bir karar değişince bu dosyayı güncelle.

## Referans sayılar

Aralık 2026'da bakıldı, çoğu otomatik özetten okundu. Bir karara dayanak yapmadan önce kaynağını aç.

- **Lumen:** Konsolda 1080p'de 60 fps için 4 ms, 30 fps için 8 ms bütçe. Yansımalar ve sis dahil. [Epic](https://dev.epicgames.com/documentation/en-us/unreal-engine/lumen-performance-guide-for-unreal-engine)
- **Lumen'in hafif modu:** UE 5.8 ile geldi, Epic'e göre High ayarından 2 kata kadar hızlı. Karşılaştırmada rakip bu mod da olmalı. [VGC](https://videogameschronicle.com/news/epic-introduces-major-unreal-engine-5-update-that-runs-twice-as-fast-on-nintendo-switch-2)
- **id Tech 8 (sunumdan okundu):** Dolaylı aydınlatmanın toplamı, yoğun bir sahnede: PS5 1440p 2,05 ms, Series X 1440p 1,9 ms, Series S 900p 2,11 ms, RTX 4080 ile 4K 1,7 ms. Async ile konsolda 1,4-1,8 ms. Işın izlemeli yansımalar konsolda kapalı. [Sunum](https://advances.realtimerendering.com/s2025/content/SOUSA_SIGGRAPH_2025_Final.pdf)
- **Unreal 5.9'un varsayılan çözünürlüğü (kurulu kaynaktan hesaplandı):** 2560x1440 ekranda kare yaklaşık 1551x873 çizilir, yani piksellerin %37'si, sonra TSR ile büyütülür. `BaseEngine.ini` içindeki `Rendering.AutoScreenPercentage`. Fatih'in gördüğü bulanıklığın muhtemel nedeni.
- **Chaos ve PhysX 3 (UE 5.0):** Tambur 4,76'ya 3,17 ms, ragdoll 8,18'e 5,30 ms ile PhysX önde. Arazi testinde Chaos önde, yaklaşık 5,3'e 10,82 ms. [Epic](https://www.unrealengine.com/en-US/tech-blog/chaos-scene-queries-and-rigid-body-engine-in-ue5)
- **Jolt (belgeden okundu):** Basit bir sahnede PhysX 4.1 ile denk, tek çekirdekte PhysX önde. İşler farklı çekirdek gruplarına dağılınca %27 yavaş. Yaklaşık 16 çekirdekten sonra hızlanmıyor. [Belge](https://jrouwe.nl/jolt/JoltPhysicsMulticoreScaling.pdf)
- **Box3D:** Haziran 2026'da çıktı, MIT lisanslı, C17, hâlâ alfa. Unreal ile yapılan bir oyunda Chaos'un yerini aldı. Chaos'a karşı süre yayımlanmadı. [Duyuru](https://box2d.org/posts/2026/06/announcing-box3d/)
- **Fizik, işlemci ve ekran kartı:** Az cisimde işlemci, binlerce uyanık cisimde ekran kartı hızlı. Sayılar, oyunlar ve kaynaklar: `docs/fizik-arastirma.md`.
- **AMD GI-1.0:** Tek bir sahnede 2,4 ms, aynı sahnede Lumen 2,6 ms. [Makale](https://arxiv.org/abs/2310.19855)
- **ReSTIR GI:** Benzer sürede 12-166 kat az hata, ama RTX 3090'da 9-18 ms. Konsol için pahalı. [Makale](https://doi.org/10.1111/cgf.14378)
- **Unreal Engine 5:** Oyun simülasyonu tek çekirdeğe dayanıyor, UE6'da değişmesi planlanıyor. [Haber](https://www.notebookcheck.net/The-future-of-game-development-Unreal-Engine-6-is-set-to-impress.1010918.0.html)
- **GTA 6:** PS5'te 1440p ve 30 fps, uzun patlamalı çatışmalarda 20'lerin ortası ([forum aktarımı](https://www.neogaf.com/threads/digital-foundry-grand-theft-auto-6-digital-foundry-tech-review-the-game-of-the-generation.1703495/)). Series S'te 720p ve sık sık 30'un altı ([VGC](https://www.videogameschronicle.com/news/gta-6-xbox-series-s-performance-analysis-admires-the-effort-but-says-significant-frame-drops-are-a-problem/)).
- **PS6 (sızıntı, Sony açıklamadı):** Oyuna 7 Zen 6c çekirdeği, 52 RDNA 5 birimi, 34-40 TFLOPS, 640 GB/s, 30 ya da 40 GB bellek. Taşınabilir model: oyuna 4 çekirdek, 16 birim. Çıkış 2027-2029 arası söyleniyor. [Wccftech](https://wccftech.com/roundup/playstation-6-everything-we-know-release-date-specs-price-games/)
- **Sony ve AMD'nin açıkladığı teknikler:** Radiance Cores (ışın izleme), Neural Arrays (yapay zekâ), Universal Compression (bellek trafiği). [Engadget](https://www.engadget.com/gaming/playstation/sony-and-amd-tease-the-gpu-tech-theyre-building-for-the-next-playstation-172500942.html)
- **60 fps kuralı:** PS6 için zorunluluk haberi bulunamadı. Tek stüdyodan gelen sızıntıya göre Sony, düşük güç modunda kareyi düşürmek yerine çözünürlüğü düşürüp 60'ı korumayı istiyor. [TheGamePost](https://thegamepost.com/new-playstation-6-handheld-leak-claims-sony-ps5-low-power-mode-60-fps-games-launch/)
- **Yeni Xbox (Project Helix):** Xbox ve PC oyunlarını çalıştıracak. [Microsoft](https://developer.microsoft.com/en-us/games/articles/2026/03/gdc-2026-building-for-the-future-with-xbox/)
- **Switch 2 (ARM):** Oyuna yaklaşık 1 GHz'lik 6 çekirdek ve 9 GB bellek. [Notebookcheck](https://www.notebookcheck.net/Digital-Foundry-confirms-Nintendo-Switch-2-specs-with-CPU-GPU-and-surprising-memory-allocation-details.1015981.0.html)
