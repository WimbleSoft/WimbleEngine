# Unreal Engine karşılaştırması

27 Aralık 2026, Unreal Engine 5.9 (kurulu sürüm), Ryzen 9 9950X3D. [godot-karsilastirma.md](godot-karsilastirma.md) dosyasındaki kalabalık ve [asama-1-sonuc.md](asama-1-sonuc.md) dosyasındaki hafif döngü, Unreal'ın içinde. Görüntü, animasyon, fizik ve yapay zekâ yok: bu sayılar Unreal'la yapılmış bir oyunun hızını göstermez.

## Sonuç

- **Unreal'daki karşılığı Mass.** O da archetype'lı bir ECS. Varsayılan bloğu 128 KB, bizimki 16 KB.
- **Hafif döngüde tek thread'de ayırt edilemiyorlar.** 100.000 nesnede `wimble` 12,9 mikrosaniye (turlar 12,5-17,0), Mass 15,8 (12,6-16,7). Kendi düz dizilerinin %14 ve %17 gerisindeler. Mass 16 KB'lık blokla 19,0 mikrosaniyeye çıkıyor, blok başına maliyeti bizimkinden yüksek.
- **Kalabalıkta tek thread'de fark gürültünün içinde, çok thread'de `wimble` önde.** 100.000 ajanda Mass'in iki ayarından iyisi 8 thread'de %13 (turlarda %5-14), 16'da %36, 32'de %24 daha uzun sürüyor. 10.000 ajanda 16 ve 32 thread'de iki katı, ama fark 0,1 milisaniye.
- **Kalabalıktaki farkın çoğu Mass'ten gelmiyor.** 10.000 ve 100.000 ajanda Unreal'ın içindeki düz dizi de geride kalıyor. Olası neden Unreal'ın iş dağıtıcısının maliyeti, ayrıca ölçülmedi. İstisna 8 thread'de 100.000 ajan: orada düz dizi `wimble`'a eşit, fark Mass'in.
- **Asıl fark actor'la.** Alışılmış yol, nesne başına bir actor ve `Tick`: 100.000 ajanda 67, toplu tick açıkken 33 milisaniye. Aynı iş `wimble`'da tek thread'de 7,6, 32 thread'de 0,74. 60 fps'te bir kare 16,7 milisaniye.

## Kalabalık

Adım süresi, milisaniye. Turların ortancası.

| Ajan | Thread | `wimble` (ECS) | Mass, varsayılan | Mass, ayarlı | Unreal'da düz dizi | Actor | Actor, toplu tick |
|---|---|---|---|---|---|---|---|
| 1.000 | 1 | 0,059 | 0,065 |  | 0,064 | 0,48 | 0,28 |
| 1.000 | 8 | 0,017 | 0,061 | 0,029 | 0,026 |  |  |
| 1.000 | 16 | 0,028 | 0,062 | 0,038 | 0,031 |  |  |
| 1.000 | 32 | 0,030 | 0,064 | 0,051 | 0,044 |  |  |
| 10.000 | 1 | 0,781 | 0,612 |  | 0,772 | 4,11 | 2,55 |
| 10.000 | 8 | 0,095 | 0,157 | 0,116 | 0,113 |  |  |
| 10.000 | 16 | 0,086 | 0,230 | 0,187 | 0,174 |  |  |
| 10.000 | 32 | 0,097 | 0,232 | 0,194 | 0,191 |  |  |
| 100.000 | 1 | 7,625 | 9,396 |  | 7,834 | 66,66 | 32,99 |
| 100.000 | 8 | 0,867 | 0,985 | 0,979 | 0,880 |  |  |
| 100.000 | 16 | 0,707 | 0,995 | 0,959 | 0,866 |  |  |
| 100.000 | 32 | 0,740 | 0,997 | 0,914 | 0,850 |  |  |

- **Mass, ayarlı:** 16 KB'lık blok ve dengeli `ParallelFor`. Tek thread'de ayrıca ölçülmedi.
- **Toplu tick:** `tick.AllowBatchedTicks=1`. Varsayılanı kapalı.
- Actor sürümünde yalnızca tek thread var, çünkü actor tick'i varsayılan olarak oyun thread'inde çalışır.

Yukarıdaki adımlar art arda çalışır. Adımlar 1/60 saniye arayla başlayınca, yani worker'lar her karede yeniden uyanınca, 32 thread:

| Ajan | `wimble` | Mass, varsayılan | Mass, ayarlı |
|---|---|---|---|
| 10.000 | 0,198 | 0,358 | 0,335 |
| 100.000 | 0,952 | 1,253 | 1,126 |

Ajan başına bellek, 100.000 ajan, tek thread, bayt: `wimble` 129, Unreal'da düz dizi 103, Mass 177, actor 1.984. Mass'inkine, ölçüm programının ızgara için tuttuğu konum kopyası da giriyor (en az 8 bayt).

## Hafif döngü

`konum += hız * dt`, mikrosaniye. Turların ortancası. Oranlar aynı program içindeki düz diziye göre.

| Nesne | Thread | `wimble` | Mass, 128 KB | Mass, 128 KB dengeli | Mass, 16 KB | `wimble` / düz dizi | Mass 128 KB / düz dizi |
|---|---|---|---|---|---|---|---|
| 100.000 | 1 | 12,9 | 15,8 |  | 19,0 | 1,14 | 1,17 |
| 100.000 | 8 | 3,6 | 8,5 | 8,7 | 11,4 | 1,02 | 1,11 |
| 100.000 | 16 | 10,3 | 14,1 | 14,3 | 27,9 | 0,99 | 1,24 |
| 100.000 | 32 | 10,8 | 14,7 | 14,0 | 23,3 | 1,00 | 1,24 |
| 1.000.000 | 1 | 164,2 | 142,8 |  | 253,9 | 1,48 | 1,22 |
| 1.000.000 | 8 | 27,6 | 31,2 | 35,7 | 107,6 | 1,10 | 1,16 |
| 1.000.000 | 16 | 73,5 | 107,9 | 102,5 | 195,2 | 1,05 | 1,08 |
| 1.000.000 | 32 | 82,5 | 117,9 | 128,5 | 184,5 | 1,00 | 1,12 |

- Nesne başına bir actor, 100.000 nesne, tek thread: 41,8 milisaniye, toplu tick ile 11,7.
- Çok thread'de 100.000 nesnede `wimble` 1,3-2,4 kat hızlı. 8 thread'de farkın çoğu Unreal'ın düz dizisinde de var. 16 ve 32 thread'de çoğu Mass'in dolaşmasından geliyor.
- 1.000.000 nesnede tek thread'in sonucu güvenilir değil: `wimble`'ın düz diziye oranı aynı günkü ölçümlerde 1,00 ile 1,55 arasında oynadı.
- Çok thread'de düz dizi parçalara bölünür: Unreal'da bir blok büyüklüğünde, `wimble`'da ECS döngüsünün parçalarıyla aynı.

## Nasıl ölçüldü

- Unreal tarafı `Shipping` derlemesi, `-nullrhi`. Mass doğrudan sorguyla çağrılır, işlemci sistemi ve komut arabelleği yok. `wimble` çok thread'de bir sistemin içinden `parallel_for_each_chunk` ile dolaşır.
- Unreal tarafındaki kalabalık hesabı, Godot karşılaştırmasındaki C++ dosyasının aynısı. Her sürümün 60. adımdaki durumu `wimble`'ınkiyle karşılaştırıldı: sapan ajan yok.
- Kalabalık: 60 adım ısınma, 300 ölçülen adım. Hafif döngü: 10 ısınma, 300 örnek. Sürümler sırayla çalışır, her turda sıra ters döner.
- 8 thread'li kalabalık yedi tur, diğerleri beş tur. Hafif döngü ve 100.000 ajanın tek thread'li satırları, betikteki kusurlar düzeltildikten sonra ayrıca ölçüldü.
- 1 ve 8 thread'de iki taraf da birinci L3 grubunda, fiziksel çekirdek başına bir thread. 16'da iki grupta, yine çekirdek başına bir. 32'de Unreal kendi seçimiyle 30 worker ve oyun thread'i kullanır. 8 ve 16 thread'de Unreal worker'larının maskesi dışarıdan okunup doğrulandı.
- Ölçüm ve belge ayrı incelemelerden geçti. İki tarafa da haksızlık eden yerler bulundu, düzeltilip yeniden ölçüldü.

## Sınırlar

- Makinede başka programlar da çalışıyordu. Aynı satır turdan tura çoğunlukla 1,6 kata, en kötüsünde 2,3 kata kadar oynuyor. %20'nin altındaki farklara tek başına güvenilmez.
- 100.000 ajanın tek thread'li süreleri bu yüzden yüksek: `wimble`'ın en iyi turu 6,2, Mass'inki 6,3 milisaniye.
- Unreal'ın kurulu sürümünde motorun kendisi bağlama zamanı en iyileştirmesi olmadan derlenmiş, `wimble` bununla derleniyor. Etkisi ölçülmedi.
- Actor'ların thread'li tick'i (`bRunOnAnyThread`) ve Mass'in hazır kalabalık eklentileri denenmedi.

## Bizim motor için çıkan iş

`wimble` 8 worker'la ve maskesiz başlatılınca worker'ları iki L3 grubuna 4+4 böler. Kalabalık bu dağılımla 100.000 ajanda 1,107 milisaniye sürdü (beş tur), tek grupta 0,867 (yedi tur). İki ölçüm ayrı zamanda yapıldı. Yerleştirme (`engine/wimble/jobs/worker_placement.cpp`) sığdığı sürece önce tek grubu doldurmalı mı, 2. aşamada bakılacak.

## Çalıştırma

```powershell
.\tools\build.ps1 -Preset release
.\bench\unreal\run.ps1
```

Unreal 5.9'u `D:\Epic Games\UE_5.9` klasöründe arar, başka yer için `-Engine`. Derleme yaklaşık 3, beş tur yaklaşık 25 dakika sürer. Bir bölümü için: `-SkipBuild -Rounds 3 -Only 'crowd-*-10000-*'`, yalnızca o satırlar yenilenir. Çıktılar `build\unreal\` altında, özet `results.json`.
