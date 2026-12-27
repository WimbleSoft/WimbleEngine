# 1. aşama sonucu

27 Aralık 2026. Sözleşme: [asama-1.md](asama-1.md). Karşılaştırmanın kuralları: [godot-karsilastirma.md](godot-karsilastirma.md). Ölçülen kod: `50e193c`.

## Özet

- **Elde edilen:** Bellek modülü, job system, ECS, bunların üstünde çalışan bir kalabalık sahnesi, 224 test, ölçüm programı ve Godot karşılaştırması. Yaklaşık 15.700 satır kod, 4.400'ü motorun kendisi. Kodun tamamını `claude -p` işleri yazdı.
- **Harcanan:** Krediden yaklaşık 24 $. Başından bu rapora 5 saat 45 dakika geçti, bunun 86 dakikası CLI'nin çalışma süresi.
- **Hedefler:** Dört hedefin üçü tuttu. ECS dolaşma hedefi az farkla tutmadı.
- **Godot'ya göre:** Aynı kalabalık, tek thread'de, Godot'nun alışılmış yolundan (ajan başına bir düğüm, GDScript) 25-32 kat hızlı. Godot içinde elle yazılmış düz C++ dizileriyle tek thread'de aynı hızda, iki taraf da en hızlı thread sayısıyla çalışınca 1,2-2 kat hızlı.

## Harcama

| İş | Ne yaptı | Süre | Tahmini $ | Sonuç |
|---|---|---:|---:|---|
| `deneme-1` | Kuyruğu denedi | 0,3 dk | 0,02 | Çalıştı |
| `a1-01-temel` | Derleme iskeleti, platform katmanı, bellek modülü | 14,4 dk | 3,17 | İlk seferde derlendi, 46 testin 45'i geçti |
| `a1-01b-duzeltme` | Kalan testi Windows'un gerçek davranışına uydurdu | 0,6 dk | 0,24 | Geçti |
| `a1-02-jobs` | Job system, TaskGraph | 15,8 dk | 4,12 | İlk seferde derlendi, bütün testler geçti |
| `a1-03-ecs` | ECS, komutlar, sistem zamanlayıcısı | 19,0 dk | 4,87 | İlk seferde derlendi, bütün testler geçti |
| `a1-04-kalabalik` | Kalabalık sahnesi ve ölçümü | 9,7 dk | 2,80 | İlk seferde derlendi, ayrı yazılmış bir referansla bayt bayt aynı |
| `a1-05-godot` | Dört Godot sürümü, karşılaştırma betiği | 10,7 dk | 2,96 | Bir satır eksikti, derlenmedi |
| `a1-05b-duzeltme` | Eksik satır | 0,1 dk | 0,05 | Bütün sürümler çalıştı |
| `a1-06-temel-testler` | Bellek ve test programı için inceleme düzeltmeleri | 5,4 dk | 1,71 | Derlendi, bütün takım tek süreçte çalışınca bir test kaldı |
| `a1-06b-duzeltme` | O testi düzeltti | 0,3 dk | 0,16 | Geçti |
| `a1-07-job-system` | Job system için inceleme düzeltmeleri | 3,9 dk | 1,57 | İlk seferde derlendi, bütün testler geçti |
| `a1-08-ecs-kalabalik` | ECS ve kalabalık için inceleme düzeltmeleri | 5,8 dk | 2,39 | İlk seferde derlendi, bütün testler geçti |
| `a1-09-job-testleri` | İki eksik test | 0,3 dk | 0,11 | Geçti |
| **Toplam** | | **86 dk** | **24,16** | |

- Dolarlar CLI'nin kendi tahmini. Token sayıları liste fiyatıyla çarpılınca aynı tutar çıkıyor: 669 bin çıktı, 1,9 milyon önbelleğe yazma, 6,8 milyon önbellekten okuma. Kesilen tutar Console'da görünür, deneme işinde tahminin biraz üstündeydi.
- **Krediden düşmeyen kısım:** Sözleşme, iş tarifleri, derleme, test, ölçüm ve inceleme etkileşimli oturumda, plan limitinden yapıldı. Yaklaşık 4,6 milyon çıktı token'ı tuttu, API fiyatıyla yaklaşık 260 $ ederdi. Bunun 200 $'ı inceleme ajanlarının. Pahalı olan kodu yazdırmak değil, planlamak ve denetlemekti.
- `a1-06` ile `a1-09` arasındaki düzeltmelerin çözümü ve testleri önce plan limitinde bulunup denendi, CLI onları tarife göre depoya yazdı. Motorun ilk hali (`a1-01` ile `a1-05`, 18 $) yalnızca sözleşmeye bakılarak yazıldı.
- Bütün işler medium eforla çalıştı, max efora gerek kalmadı.

## Hedefler

Ryzen 9 9950X3D, Windows 11, MSVC 14.52, `release`. Ölçüm sırasında makinede başka programlar da çalışıyordu.

| Hedef | İstenen | Ölçülen | Sonuç |
|---|---|---|---|
| Arena ayırma | 5 ns altında | 0,8 ns (`malloc` ve `free` 24-43 ns) | Tuttu |
| Boş iş gönderme ve çalıştırma, 1 worker | 50 ns altında | 23 ns | Tuttu |
| Ölçekleme, 16 worker | en az %80 | %99 | Tuttu |
| ECS dolaşma, 100.000 entity | düz dizinin en çok %10 gerisinde | beş turda %11-21, ortancası %18 | Tutmadı |

**ECS neden tutmadı:** 16 KB'lık bir chunk'a 680 satır sığıyor, işlemci her chunk'ta dizileri okumaya baştan başlıyor. Fark 100.000 entity'de yaklaşık 2 mikrosaniye. 32 KB'lık chunk %6-10, 64 KB'lık chunk %5-9 geride kaldı. Büyük chunk az entity'li archetype'larda bellek harcar, bu yüzden boyut değiştirilmedi.

**Çok çekirdekte fark küçülüyor.** Aynı döngü 8, 16 ve 32 worker'a dağıtılınca ECS, aynı büyüklükte parçalara bölünen düz dizinin 100.000 entity'de en çok %2 gerisinde. 1.000.000 entity'de 8 worker'da %10, 16'da %5 geride, 32'de eşit (beş turun ortancası). Bu kadar hafif bir döngüde süreyi dağıtma maliyeti ve bellek belirliyor. İlk ölçümde blok listesi önceden hazırlanmıştı ve ECS'in sorgu yolu atlanıyordu, bu sayılar düzeltilmiş ölçümün. Unreal'daki karşılığı: [unreal-karsilastirma.md](unreal-karsilastirma.md).

Kalabalık örneği 16, 32 ve 64 KB'lık chunk'larla, adım süresi milisaniye, beş turun ortancası:

| Ajan | Thread | 16 KB | 32 KB | 64 KB |
|---:|---:|---:|---:|---:|
| 10.000 | 1 | 0,575 | 0,574 | 0,568 |
| 10.000 | 8 | 0,120 | 0,120 | 0,135 |
| 10.000 | 16 | 0,081 | 0,088 | 0,114 |
| 10.000 | 32 | 0,078 | 0,091 | 0,140 |
| 100.000 | 1 | 6,240 | 6,181 | 6,107 |
| 100.000 | 8 | 1,068 | 1,082 | 1,098 |
| 100.000 | 16 | 0,667 | 0,667 | 0,677 |
| 100.000 | 32 | 0,632 | 0,637 | 0,636 |

Büyük chunk tek thread'de en çok %2 kazandırıyor, 10.000 ajanda 32 thread'de ise 32 KB %17, 64 KB %79 yavaşlatıyor. Parça büyüklüğü chunk sayısıyla verildiği için chunk'la birlikte büyüdü, ayrıca ayarlanmadı: olası neden, daha az parçanın çekirdeklere iyi bölünmemesi. 16 KB kalıyor.

Hedefi olmayan ölçümler:

- Boş iş 8 worker'da 268 ns, 32 worker'da 399 ns.
- Boş gövdeli `parallel_for`, parça başına 25-36 ns. `std::for_each(par)` aynı döngüde 16 ns, yani daha ucuz.
- 32 worker'da verim %50-55, çünkü 16 fiziksel çekirdek var.

## Godot karşılaştırması

Ajanlar hedeflerine yürüyor ve komşularından kaçıyor. Görüntü yok. Beş sürüm var:

- `wimble`: bizim ECS.
- `nodes_gd`: ajan başına bir düğüm, GDScript. Godot'nun alışılmış yolu.
- `nodes_cpp`: aynısı, C++ ile.
- `manager_gd`: tek GDScript yöneticisi ve paketli diziler.
- `servers_cpp`: C++, düz diziler ve Godot'nun thread havuzu. Godot içinde varılabilecek en iyiye yakın.

Süreler, 60 adım ısınmadan sonraki 300 adımın ortancası, milisaniye. Her birleşim en az üç turda ölçüldü, tabloda en sakin turun ortancası var. Makinede başka programlar da çalıştığı için turlar arasında 1,8 kata varan fark görüldü.

Sürümlerin 60. adımdaki durumları karşılaştırıldı: hiçbir ajan `wimble`'daki yerinden 1 mm'den fazla sapmadı, hedef sayaçları aynı. Yani hepsi aynı işi yapıyor.

**Tek thread.** Parantez içi `wimble`'dan kaç kat yavaş.

| Ajan | `wimble` | `servers_cpp` | `nodes_cpp` | `manager_gd` | `nodes_gd` |
|---:|---:|---:|---:|---:|---:|
| 1.000 | 0,060 | 0,060 (1,0x) | 0,104 (1,7x) | 1,226 (20x) | 1,491 (25x) |
| 10.000 | 0,588 | 0,580 (1,0x) | 1,197 (2,0x) | 12,0 (20x) | 15,2 (26x) |
| 50.000 | 2,918 | 3,110 (1,1x) | 6,545 (2,2x) | 60,0 (21x) | 88,3 (30x) |
| 100.000 | 6,296 | 6,270 (1,0x) | 20,4 (3,2x) | 121,6 (19x) | 202,3 (32x) |

`nodes_gd` 100.000 ajanda 60 saniyelik sınırda 360 adımı bitiremedi (239-293), oranı aynı adımlarla hesaplandı.

**Çok thread.** Godot sürümlerinden yalnızca `servers_cpp` işi çekirdeklere dağıtıyor.

| Ajan | Thread | `wimble` | `servers_cpp` | Oran |
|---:|---:|---:|---:|---:|
| 1.000 | 8 | 0,017 | 0,033 | 1,9x |
| 1.000 | 16 | 0,028 | 0,046 | 1,6x |
| 1.000 | 32 | 0,030 | 0,073 | 2,4x |
| 10.000 | 8 | 0,093 | 0,159 | 1,7x |
| 10.000 | 16 | 0,082 | 0,216 | 2,6x |
| 10.000 | 32 | 0,080 | 0,312 | 3,9x |
| 50.000 | 8 | 0,457 | 0,673 | 1,5x |
| 50.000 | 16 | 0,343 | 0,559 | 1,6x |
| 50.000 | 32 | 0,327 | 0,535 | 1,6x |
| 100.000 | 8 | 0,862 | 1,037 | 1,2x |
| 100.000 | 16 | 0,690 | 0,774 | 1,1x |
| 100.000 | 32 | 0,631 | 0,764 | 1,2x |

**Her sürüm en hızlı haliyle.** `wimble`'ın en hızlı haline göre kaç kat yavaş. Son üç sütun tek thread'de çalışan sürümler.

| Ajan | En hızlı `wimble` | En hızlı `servers_cpp` | `nodes_cpp` | `manager_gd` | `nodes_gd` |
|---:|---:|---:|---:|---:|---:|
| 1.000 | 0,017 (8 thread) | 1,9x (8 thread) | 6,0x | 71x | 87x |
| 10.000 | 0,080 (32 thread) | 2,0x (8 thread) | 15x | 150x | 190x |
| 50.000 | 0,327 (32 thread) | 1,6x (32 thread) | 20x | 184x | 270x |
| 100.000 | 0,631 (32 thread) | 1,2x (32 thread) | 32x | 193x | 335x |

**Bellek.** Boş program `wimble`'da 1,7 MB (32 worker'la 12,6 MB), Godot'da 51-53 MB. 100.000 ajanda ajan başına `wimble` 129 bayt, `nodes_gd` 1.690, `nodes_cpp` 1.490, dizi kullanan iki sürüm 91-99.

Ne anlama geliyor:

- Kazancın kaynağı veri düzeni ve job system. `servers_cpp` de aynı düz dizileri kullandığı için tek thread'de fark yok.
- `servers_cpp` ile fark ajan sayısı arttıkça kapanıyor: iş büyüdükçe dağıtma maliyetinin payı azalıyor.
- 1.000 ajanda 8 thread, 16 ve 32'den hızlı. Bu kadar küçük işi ikinci çekirdek grubuna dağıtmak kazandırmıyor.
- Thread sayısı arttıkça adım kısalıyor ama toplam CPU işi artıyor: 100.000 ajanda 1 thread'de 6,3 ms, 32 thread'de 18 ms.
- Çizim, animasyon ve fizik ölçülmedi. Unity ve Unreal ile karşılaştırma yapılmadı.

## İnceleme

Kodu yazan işlerden ayrı 26 ajan çalıştı. Her bulguyu ikinci bir ajan çürütmeye çalıştı, tamamen çürüyen olmadı. Önemli olanların hepsi giderildi, bilerek bırakılanlar aşağıda "Bilinen sınırlar" bölümünde.

| Ne incelendi | Bulgu | Sonuç |
|---|---:|---|
| Sözleşme, kod yazılmadan önce | 56 | 13'ü işi durduracak türdendi, sözleşme düzeltildi |
| Bellek modülü | 36 | Motorda hata yok. Test programında dört kusur, testlerde boşluklar |
| Job system | 26 | Bir gerçek hata, bir eksik kural, iki hız kusuru, testlerde boşluklar |
| ECS ve kalabalık | 23 | Bir önemli bellek kusuru, yedi küçük kusur, iki kat hız kazancı, testlerde boşluklar |

En önemli üçü:

- **Kayıp uyandırma (job system):** Yaklaşık 200.000 turda bir, kuyrukta iş beklerken bir worker uyuyordu. Çoğu zaman yalnızca gecikme, ama o işi bekleyen biri varsa kilitlenme. Düzeltmeden sonra 10,9 milyon turda ve modelde denenen 21,8 milyon sıralamada görülmedi.
- **Komut belleği (ECS):** Worker sayısıyla büyüyordu. Her güncellemede 150.000 entity oluşturan bir program 1 worker'da sorunsuz çalışırken 32 worker'da çoğu denemede 25. güncelleme civarında duruyordu.
- **Komşu döngüsü (kalabalık):** İşlemcinin tahmin edemediği bir dal adımı iki kata kadar yavaşlatıyordu. Aynı düzeltme Godot'nun C++ sürümlerine de girdi.

**Testler ne kadar güvenilir:** Motor bilerek bozulup testlerin fark edip etmediğine bakıldı. Bellekte 19 bozuk sürümün 19'u, job system'de 24'ün 23'ü, ECS ve kalabalıkta 118'in 102'si yakalandı. Kalan 17'nin biri pratikte gözlenemiyor, 16'sı davranışı bozmuyor ya da kapsam dışında.

## Bilinen sınırlar

- Yalnızca Windows, MSVC ve x86-64'te derlendi ve çalıştı. Clang, Linux ve ARM denenmedi.
- Paralel sorgu binlerce archetype'a dağılmış entity'lerde yavaş. 100.000 entity 4.000 archetype'tayken, tane 1 ve 1 worker'la 5,6 ms sürüyor, seri dolaşma 0,06 ms.
- Bir iş yalnızca kendi gönderdiği işleri bekleyebilir, aksi kilitlenebilir. Denetimli derleme bunun yalnızca aynı yığındaki halini yakalar.
- Tek güncellemenin komutları `commands` bütçesini (varsayılan 256 MB) aşarsa süreç durur.
- Worker sayısını ve parça boyunu işin büyüklüğüne göre seçen bir kural yok. 1.000 ajanda yönelme sistemi 6 parçaya bölünüyor, fazla worker'lar boş bekliyor.

## Çalıştırma

```powershell
.\tools\build.ps1 -Preset release -Test
.\tools\build.ps1 -Preset release -Bench
.\bench\godot\run.ps1
```

- Test takımı `debug`, `release`, `asan` ve `stress` derlemelerinin dördünde de geçiyor. 224 test `asan`'da; `release`'de 204, çünkü assert testleri orada derlenmiyor.
- `run.ps1` her şeyi kendisi derler, bütün birleşimler yaklaşık 6 dakika sürer. Bir bölümü için: `-SkipBuild -Variants wimble,servers_cpp -Agents 10000`. Rapor `build\godot\report.md` dosyasına yazılır.
- Godot, dışa aktarma şablonu ve godot-cpp `.tools\` altında, git'e girmiyor.
