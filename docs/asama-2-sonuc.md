# 2. aşama sonucu

27 Aralık 2026. Sözleşme: [asama-2.md](asama-2.md). Dal: `claude/stage-2`.

1. aşamanın kalabalığı DX12 ve Vulkan ile ekrana çiziliyor. Denemek için (Esc kapatır):

```powershell
C:\Projects\WimbleEngine\build\release\wimble_viewer.exe --api vulkan --scene crowd --agents 100000
```

## Hedefler

Ryzen 9 9950X3D, RTX 4080 SUPER, `release`, 2560x1440, pencereli, vsync kapalı, 300 kare, ortanca. Makinede başka programlar açıktı.

| Ölçüm | Hedef | DX12 | Vulkan |
|---|---|---|---|
| 100.000 ajan, simülasyon dahil bir kare, 8 thread | 16,6 ms altında | 1,44 ms | 1,26 ms |
| Aynı ölçümün en yavaş karesi | | 2,56 ms | 2,41 ms |
| Çizimin CPU işi, 8 thread | 1 ms altında | 0,29 ms | 0,23 ms |
| Kare başına heap ayırma (bizim kod) | 0 | 0 | 0 |
| Doğrulama katmanı mesajı | 0 | 0 | 0 |
| İki API'nin görüntüsünde kanal farkı 2'yi aşan piksel | en çok %0,1 | %0,0020 | |

Ek ölçümler:

| | DX12 | Vulkan |
|---|---|---|
| 1.000.000 ajan, 32 thread, bir kare | 10,4 ms (en yavaş 34 ms) | 11,0 ms (en yavaş 12,6 ms) |
| 100.000 ajan, işlemcideki AMD grafik birimi | 23,9 ms | 24,0 ms |

- 100.000 ajanda her karede 8,4 milyon üçgen çiziliyor. Culling ve LOD yok, onlar 3. aşamada.
- 1.000.000 ajanın önceki ölçümünde Vulkan'ın bir karesi 63,5 ms sürdü. Nedeni araştırılmadı.
- Vsync açıkken GPU süreleri iki API'de de oynuyor (çizim 0,8-1,9 ms). Olası neden, boş kalan kartın saatini düşürmesi. Hız vsync kapalıyken ölçülmeli.
- `gpu_ns` pencereye kopyayı iki API'de de içermez.
- Kalan piksel farkı, aynı derinlikte üst üste gelen yüzeylerde beklenir: hangisinin öne çıkacağı API'ye göre değişebilir. Farklı pikseller tek tek incelenmedi.

## Denenenler

- `debug`, `release`, `asan`, `stress` testleri geçiyor. Görüntüleyicinin iki API ile çalışması ve hatalı argümanı da test ediliyor.
- Üçgen ve kalabalık iki kartta da iki API ile çiziliyor.
- Gerçek pencere: art arda boyutlandırma, büyütme, küçültme (CPU kullanımı sıfır), F10, Esc ve kapatma. Doğrulama mesajı yok.

- ARM64: motor, testler, ölçüm programı ve görüntüleyici `arm64` preset'iyle ilk seferde uyarısız derlendi. Makine x64 olduğu için hiçbiri çalıştırılmadı.

Denenmeyenler: ARM64 programlarının çalışması ve hızı, Alt+Boşluk menüsü gerçek tuşla, farklı DPI'lı iki ekran arasında taşıma, aygıt kaybı.

## Worker yerleşimi

8 worker'ı tek L3 grubunda toplamak, art arda alınan ölçümlerde 100.000 ajanlık adımı 1,46 ms'den 1,13 ms'ye indirdi. 3D V-Cache'li grup (96 MB) bu sahnede diğerinden hızlı değil: 1,02 ms'ye karşı 0,88 ms, ikinci turda 1,13 ms'ye karşı 1,06 ms. Kural şimdilik L3'ü en büyük olanı seçiyor. 3. aşamanın sahnesinde yeniden ölçülmeli.

## Harcama

| İş | Kredi (tahmini) |
|---|---|
| Temel: shader derleme, pencere, PNG, ARM hazırlığı | 2,43 $ |
| Ortak arayüz ve DX12 | 4,54 $ |
| Vulkan | 4,14 $ |
| Kalabalık sahnesi | 2,64 $ |
| Dört inceleme | 5,41 $ |
| Düzeltmeler | 3,10 $ |
| **Toplam** | **22,26 $** |

Tahmin 40-85 $ idi. Haftalık plan limiti aynı sürede %36'dan %37'ye çıktı. Kodun tamamını CLI işleri yazdı. Her iş dört derlemede de ilk seferde uyarısız derlendi.

İncelemeler çökme, yarış ya da bellek hatası bulmadı. En önemli bulgular: Vulkan'da sahne çizimi gereksiz yere ekranı bekliyordu, Alt ve F10 pencereyi donduruyordu. İkisi de düzeltildi.
