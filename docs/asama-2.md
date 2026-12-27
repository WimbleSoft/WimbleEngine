# 2. aşama sözleşmesi

Pencere, ortak grafik arayüzü, DX12 ve Vulkan arka uçları. Sonunda 1. aşamanın kalabalığı iki API ile de ekrana çizilir.

[asama-1.md](asama-1.md) dosyasındaki kod kuralları, derleme ve bellek bölümleri burada da geçerli. Aşağıda ayrıca yazan yerde bu dosya geçerlidir. API'yi yazan iş tasarlar, buradaki davranışlara uyar. Uyamadığı madde varsa sonucunda yazar, sessizce atlamaz. Denenmiş bayraklar ve tuzaklar: [derleme-notlari.md](derleme-notlari.md).

Kapsam dışı: render graph, doku yükleme, GPU belleğini alt parçalara bölme, çok thread'li komut kaydı, compute, ışın izleme, mesh shader, culling, LOD, gölge, HDR, klavye ve fare (Esc dışında), OpenGL, SDL3.

## Klasörler

```
engine/wimble/window/    pencere, Win32
engine/wimble/image/     PNG yazma
engine/wimble/gpu/       ortak arayüz ve iki arka ucun paylaştığı kod
engine/wimble/gpu/dx12/
engine/wimble/gpu/vulkan/
shaders/                 HLSL
samples/viewer/          sahneler
apps/viewer/             wimble_viewer.exe, yalnızca main ve argümanlar
tests/gpu/, tests/window/, tests/image/
```

- Bağımlılık yönü: core, memory, jobs, ecs; core, memory, window, image, gpu; en üstte samples. gpu ile ecs ve jobs birbirini bilmez.
- Windows başlıkları yalnızca `core/platform_windows.cpp`, `window/*_windows.cpp`, `gpu/dx12/*.cpp` ve `gpu/vulkan/*.cpp` içinde ve o klasörlerin iç başlıklarında. DX12 ve Vulkan başlıkları kendi klasörlerinden dışarı çıkmaz.
- COM nesneleri elle bırakılır ya da `gpu/dx12` içindeki küçük bir sarmalayıcıyla. WRL ve hazır kütüphane yok.

## Shader'lar

- Tek HLSL kaynağı, iki çıktı: DXIL ve SPIR-V. Dosya adı `<ad>.vs.hlsl` ya da `<ad>.ps.hlsl`, giriş noktası `main`, ortak kod `.hlsli`.
- CMake her dosyayı derleme sırasında dxc ile derler ve başlık olarak yazar: `shaders/<ad>.vs.dxil.h`, `shaders/<ad>.vs.spv.h`. Çalışırken dosya okunmaz. Bir `.hlsli` değişince bütün shader'lar yeniden derlenir. SPIR-V `spirv-val` ile denetlenir. Shader uyarısı hatadır.
- Kaynaklara yalnızca indeksle ulaşılır (bindless). Bağlama bildirimleri tek bir ortak `.hlsli` dosyasında durur, derleme notlarındaki denenmiş biçimle.
- Köşe girişi yok: köşeler `ByteAddressBuffer`'dan `SV_VertexID` ile okunur.
- Matris `Load<floatNxM>` ile okunmaz ve push sabitine matris tipiyle konmaz. Satır satır `float4` okunur, `dot` ile çarpılır. Satır/sütun düzeni iki derleyicide böyle aynı kalır.

## Grafik arayüzü

- **Seçim:** API çalışma zamanında seçilir (`dx12`, `vulkan`). Bir çağrı en çok bir dolaylı çağrı ekler. Arka uç ayrıntısı arayüze sızmaz, konsol arka ucu sonradan aynı arayüze eklenebilmeli.
- **Pencereli ve penceresiz:** Aygıt penceresiz de kurulur, testler ve görüntü alma öyle çalışır.
- **Kaynaklar:** Buffer, texture, pipeline. Tutamaç 32 bit indeks ve nesil taşır, sabit kapasiteli tablolarda durur. Eski tutamaç denetimli derlemede assert ile yakalanır. Shader'daki indeks tutamaçtan sorulur.
- **Silme:** Kaynak, onu kullanabilecek son kare GPU'da bitince silinir. Çağıran beklemez.
- **Kare:** En çok iki kare aynı anda uçuşta. `begin_frame`, iki önceki kare GPU'da bitene kadar bekler. Bu bekleme ayrıca ölçülür, CPU işine sayılmaz.
- **Yükleme belleği:** Kare başına sürekli eşlenmiş sabit bir bölge. Ayırma işaretçi ve buffer içi konum döner. Dönen belleğe birden çok worker aynı anda yazabilir. Bölge dolarsa `WIMBLE_CHECK`.
- **Komutlar:** Açık bir komut listesi nesnesi üzerinden. Bu aşamada kare başına bir liste var, ama arayüz listenin tek olduğunu varsaymaz.
  - Buffer kopyalama, texture'ı okunabilir belleğe kopyalama, geçişler, çizim (indeksli, örnekli), viewport ve scissor.
  - Push sabiti en çok 128 bayt.
- **Geçişler:** Çağıran önceki ve sonraki kullanımı açıkça verir. DX12'de Enhanced Barriers, Vulkan'da synchronization2. Eski `ResourceBarrier` kullanılmaz.
- **Render pass:** Renk ve derinlik hedefleri, her biri için yükle, temizle, sakla ya da at. Vulkan'da dynamic rendering.
- **Pipeline:** Vertex ve pixel shader, hedef biçimleri, derinlik sınaması, arka yüz eleme. Üçgen listesi.
- **Koordinatlar:** Dünya sağ el, +Y yukarı. Ters derinlik (yakın 1, sonsuz 0), D32. Kırpma uzayında +Y yukarı, Vulkan'da viewport yüksekliği eksi verilir. Aynı sahne iki API'de aynı yöne bakar ve aynı yüzler elenir.
- **Renk:** Sahne sRGB bir ara hedefe çizilir, ekrana oradan aktarılır. Görüntü ara hedeften alınır, böylece pencereli ve penceresiz sonuç aynıdır.
- **Süre:** Kare başına en az 16 adlandırılmış GPU bölgesi. Sonuç, o kare bitince okunur, okumak için beklenmez.
- **Bilgi:** Kart adı, sürücü, video belleği, ışın izleme ve mesh shader desteği okunur. Kullanılmazlar.
- **Hatalar:** Kurulum başarısızlığı false ve log. Aygıt kaybı nedenini yazan `WIMBLE_CHECK`.
- **Doğrulama katmanları:** Denetimli derlemede DX12 debug layer ve Vulkan `VK_LAYER_KHRONOS_validation` açılır. Uyarı ve hata sayılır ve loglanır, sayı okunur. Katman kurulu değilse log yazılır; testte bu başarısızlıktır, sessizce geçilmez.
- **Bellek:** Motorun kendi verisi yeni bir `gpu` etiketiyle bütçeden gelir. Sürücünün ve API'nin ayırdığı bellek kuralların dışındadır.

**DX12:** Feature level 12_0, kaynak bağlama tier 3, shader model 6.6, Enhanced Barriers. Eksikse aygıt kurulmaz ve hangisinin eksik olduğu yazılır. Flip model swapchain.

**Vulkan:** 1.3 ve descriptor indexing. `vulkan-1.dll` çalışırken yüklenir, fonksiyonlar elle alınır, `vulkan-1.lib` bağlanmaz. SDK yalnızca derlemede ve doğrulama katmanı için gerekir.

## Pencere

- Aç, kapat, olayları işle, boyut değişimini ve Esc'i bildir, başlık yaz. DPI farkındalığı süreç başlangıcında açılır, boyut fiziksel pikseldir.
- Simge durumuna küçültülünce çizilmez, süreç CPU'yu boşa harcamaz.
- Pencere mesajları yalnızca pencereyi açan thread'de işlenir.

## Görüntüleyici

`wimble_viewer --api dx12|vulkan --scene triangle|crowd`, isteğe bağlı: `--agents N` (10000), `--threads T` (hepsi), `--width`, `--height` (1920x1080), `--adapter N` (en hızlısı), `--vsync 0|1` (1), `--frames N`, `--headless`, `--capture <png>`, `--stats <json>`. Bilinmeyen ya da eksik argüman 2 koduyla çıkar.

- `--frames` verilince kare başına tam bir simülasyon adımı çalışır ve kamera kare numarasından hesaplanır: aynı komut hep aynı görüntüyü verir. Verilmezse simülasyon gerçek zamana göre 1/60 saniyelik adımlarla ilerler, karede en çok dört adım.
- `--capture` son karenin görüntüsüdür.
- **triangle:** Üç renkli bir üçgen. Arayüzün en küçük denemesi.
- **crowd:** `crowd::Simulation`. Ajan başına dönüşüm ECS'ten worker'larla paralel olarak doğrudan yükleme belleğine yazılır, sonra GPU'nun kendi belleğine kopyalanır. Tek bir örnekli çizim. Ajan, önü belli olan az üçgenli bir insan biçimi (yaklaşık 1,8 m), rengi numarasından. Zemin, yönlü ışık, ortam ışığı, uzakta sise karışma. Kamera alanın etrafında yavaşça döner ve kalabalık kareyi doldurur.
- Pencere başlığında saniyede bir: API, ajan sayısı, kare süresi, CPU ve GPU süresi.
- **İstatistik, JSON:** `api`, `adapter`, `driver`, `width`, `height`, `scene`, `agents`, `threads`, `preset`, `validation_messages` ve kare başına nanosaniye dizileri: `frame_ns` (baştan başa), `simulate_ns`, `upload_ns`, `record_ns` (kayıt ve gönderme), `wait_ns` (GPU ve ekran beklemesi), `gpu_ns`, ayrıca bölge başına GPU süreleri. İlk 60 kare yazılmaz. Özet hesaplanmaz.

## ARM

- `arm64` preset'i motoru, örnekleri, testleri ve programları derler. Çalıştırılamaz, çünkü makine x64.
- x86'ya özgü kod `core/config.h` içinde toplanır. Ölçüm programındaki elle vektörlü döngülerin NEON karşılığı da orada değil, ölçüm klasöründeki tek bir başlıkta durur.

## Worker yerleşimi

1. aşamanın kuralı değişti: worker sayısı bir L3 grubunun fiziksel çekirdek sayısını aşmıyorsa hepsi tek gruba, L3'ü en büyük olana konur. Eşitlikte ilk grup. Aşıyorsa eski kural geçerli. Neden: 8 worker iki gruba bölününce kalabalık %28 yavaşladı ([unreal-karsilastirma.md](unreal-karsilastirma.md)).

## Hedefler

Ryzen 9 9950X3D, RTX 4080 SUPER, `release`, 2560x1440, vsync kapalı, 300 kare.

| Ölçüm | Hedef |
|---|---|
| 100.000 ajan, simülasyon dahil bir kare | iki API'de de 16,6 ms'nin altında |
| Çizimin CPU işi (`upload_ns` + `record_ns`), 8 thread | 1 ms'nin altında |
| Isınmadan sonra kare başına heap ayırma (bizim kod) | 0 |
| Doğrulama katmanı mesajı | 0 |
| Aynı karenin DX12 ve Vulkan görüntüsü | piksellerin en az %99,9'unda kanal farkı en çok 2 |

Aynı sahne işlemcideki AMD grafik biriminde de doğru çizilmeli, hız hedefi yok.
