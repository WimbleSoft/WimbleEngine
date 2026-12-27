# Oyun motoru

Sıfırdan yazılan, üretim seviyesinde bir 3D oyun motoru. Bu dosya 27 Aralık 2026'daki planlama sohbetinin özeti.

## Durum

- Henüz kod yok.
- Fatih "başla" demeden kod yazma, program kurma.
- "Başla" deyince önce araçları kontrol et (Visual Studio C++ bileşenleri, Windows SDK, CMake, Git, Vulkan SDK) ve eksikleri söyle. Sonra 1. aşamaya geç.

## Fatih'in kararları

- Motor sıfırdan yazılacak, kodu Claude yazacak.
- En önemli hedef verim: CPU, RAM ve GPU'yu Unity ve Unreal gibi motorlardan daha verimli kullanmak.
- 3D. Grafik API'leri: DirectX, Vulkan, OpenGL.
- Platformlar: PC, PlayStation, Xbox. Linux da olabilir.
- Gerçek bir oyunu yayınlayabilecek seviyede olacak.
- Kapsam yalnızca motor. Oyun içeriği ayrı bir iş.
- Kod, derleme, test ve çalıştırma Fatih'in Windows makinesinde yapılacak. Bulut oturumu kullanma.
- Ultra aboneliğiyle gelen aylık 200 $ API kredisi bu projede kullanılacak.

## Onay bekleyen öneriler

Bunları Claude önerdi, Fatih henüz onaylamadı. 1. maddeyi kod yazmadan önce sor. Diğerlerini varsayılan al, ama ilk mesajında söyle.

1. **Dil: C++ çekirdek.** PlayStation ve Xbox SDK'ları C/C++ için yapılmış ve GC yok. Karşı görüş: ekip C# biliyor. Alternatif, C# çekirdek ve NativeAOT. Bunun Xbox'ta örnekleri var, PS5'te kamuya açık örnek bulunamadı.
2. **Hedef tür: kalabalık ve yoğun simülasyonlu açık dünya.** Fatih'in GTA 6 örneğinden çıkarıldı.
3. **Grafik sırası: önce Vulkan ve DX12.** OpenGL'i Fatih istedi, Claude önermiyor: verime katkısı yok, bakım yükü getiriyor. Onayı olmadan kapsamdan çıkarma, sona bırak.
4. **Başarı ölçütü:** aynı sahne, aynı ekran kartı, eşit görüntü kalitesi, daha az milisaniye. Aydınlatmada rakip Lumen.
5. **Hazır kütüphaneler:** pencere ve girdi için SDL3, fizik için Jolt, ses için FMOD ya da Wwise, shader derlemek için DXC. Fatih bunların da sıfırdan yazılmasını isterse süre tahminleri uzar.

## Mimari ilkeler (öneri)

- **CPU:** Simülasyon baştan bütün çekirdeklere dağıtılır, tek bir oyun thread'i olmaz.
- **Veri:** ECS, struct-of-arrays, önbellek dostu erişim.
- **RAM:** Her sistemin sabit bütçesi olur. Kare içinde heap'ten bellek ayrılmaz, arena ve havuz kullanılır. Dünya parça parça yüklenir.
- **GPU:** Render graph, bindless kaynaklar, önceden oluşturulmuş PSO'lar, build sırasında HLSL'den derlenmiş shader'lar.
- **Aydınlatma:** Radiance cache ve donanım ray tracing, az ışın, düşük çözünürlükte toplama. Kaliteyi ölçmek için ayrıca yavaş ama doğru bir referans path tracer.
- **Platform:** Her grafik API'si ortak bir arayüzün arkasında ayrı backend olur. Konsol backend'leri sonradan eklenebilmeli.
- **Konsol SDK'ları:** İçerikleri gizlilik anlaşmasına tabi. Şartlara bakılmadan bu depoya konmamalı ve Claude ile paylaşılmamalı. Fatih paylaşırsa uyar.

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
| 1 | Bellek, job system, ECS, Godot ile karşılaştırma | Aynı gün | 5-18 $ |
| 2 | Pencere, grafik arayüzü, Vulkan ve DX12 ile ilk görüntü | Birkaç akşam | 10-35 $ |
| 3 | Açık dünya demosu: dünya yükleme, kalabalık, animasyon, fizik, aydınlatma | 1-2 ay | 50-175 $ |
| 4 | Üretim seviyesi: editör, asset pipeline, farklı ekran kartları, optimizasyon | En az bir yıl | 200-1.050 $ |
| 5 | PlayStation ve Xbox | Sony ve Microsoft onayına bağlı | Tahmin yok |

- Lumen'le ilk karşılaştırma başlangıçtan 3-6 hafta sonra.
- Süreler haftada 4-5 akşam ve akşamda 3 test turu varsayıyor.
- Bunların hepsi tahmin. 1. aşama bitince gerçek süre ve token kullanımıyla tabloyu güncelle.

## Kredi ve token

- Etkileşimli oturum Ultra limitinden harcar, API kredisi orada geçmez.
- `claude -p`, krediye bağlı Console organizasyonunun API anahtarıyla çalışınca krediden harcar. Uzun ve tarifi net işleri buna ver: testleriyle bir modül, bir benchmark'ı hızlandırma, gece kod taraması.
- Her `claude -p` çalıştırmasına `--max-budget-usd` ile üst sınır koy.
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
- **id Tech 8:** PS5'te 1440p'de yaklaşık 2 ms. Işın izlemeli yansımalar konsolda kapalı. [Sunum](https://advances.realtimerendering.com/s2025/content/SOUSA_SIGGRAPH_2025_Final.pdf)
- **AMD GI-1.0:** Tek bir sahnede 2,4 ms, aynı sahnede Lumen 2,6 ms. [Makale](https://arxiv.org/abs/2310.19855)
- **ReSTIR GI:** Benzer sürede 12-166 kat az hata, ama RTX 3090'da 9-18 ms. Konsol için pahalı. [Makale](https://doi.org/10.1111/cgf.14378)
- **Unreal Engine 5:** Oyun simülasyonu tek çekirdeğe dayanıyor, UE6'da değişmesi planlanıyor. [Haber](https://www.notebookcheck.net/The-future-of-game-development-Unreal-Engine-6-is-set-to-impress.1010918.0.html)
- **GTA 6:** PS5'te 1440p ve 30 fps, uzun patlamalı çatışmalarda 20'lerin ortası ([forum aktarımı](https://www.neogaf.com/threads/digital-foundry-grand-theft-auto-6-digital-foundry-tech-review-the-game-of-the-generation.1703495/)). Series S'te 720p ve sık sık 30'un altı ([VGC](https://www.videogameschronicle.com/news/gta-6-xbox-series-s-performance-analysis-admires-the-effort-but-says-significant-frame-drops-are-a-problem/)).
