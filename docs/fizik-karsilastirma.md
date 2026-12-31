# Fizik: Wimble ve Chaos karşılaştırması

31 Aralık 2026, `11ca1b8`. Ryzen 9 9950X3D, birinci çekirdek grubunun 7 fiziksel çekirdeği, Windows 11. Unreal 5.9 Shipping derlemesi. Kurallar `docs/fizik-ayrinti.md`'nin "Chaos" bölümünde.

## Sonuç

Oyundaki gibi saniyede 60 adımla, beş turun ortancası, ilk adım hariç:

| Sahne | Wimble | Chaos, en iyi ayar | Oran | Chaos, en ucuz ayar | Oran |
|---|---|---|---|---|---|
| S1, 36 kutu piramidi, 1.980 kutu | 0,340 ms, geçti | 1,944 ms, geçti (12 yineleme) | **5,7** | 1,701 ms, kaldı | 5,0 |
| S2, dönen tambur, 2.000 taş | 1,492 ms, kaldı (8 alt adım) | 9,019 ms, kaldı | 6,0 | 6,698 ms, kaldı | 4,5 |
| S3, vadide 160 ragdoll | 0,443 ms, geçti | 4,835 ms, kaldı | 10,9 | 3,619 ms, kaldı | 8,2 |
| S4, vadide 2.000 parça moloz | 0,614 ms, geçti | 6,037 ms, kaldı | 9,8 | 5,827 ms, kaldı | 9,5 |

Adımlar art arda koşunca aynı sırayla (en iyi ayar) 8,2 / 7,0 / 17,4 / 14,1 kat.

**Kesin sayı S1'inki: 5,7 kat (art arda 8,2).** "Eşit kararlılıkta" ölçülen tek sahne o. Öbür üçünde en az bir motor sınırı geçemiyor, oranlar yalnızca yön gösterir ve ortalamaya girmez. Hedef 1,5 kattı.

## Kalite

| | Sınır | S2 Wimble / Chaos | S3 Wimble / Chaos | S4 Wimble / Chaos |
|---|---|---|---|---|
| Gömülme, %99 | 10 mm | 6,1 / 21,7 | 5,9 / 20,5 | 5,0 / 17,2 |
| Gömülme, en çok | 30 mm | **44,2** / 155 | 14,4 / 248 | 20,1 / 61 |
| Eklem aralığı, en çok | 30 mm | - | 29,2 / 21,8 | - |

- **Bizim kaldığımız yer S2.** 4 alt adımda %99 9,0 mm, en çok 60 mm. Çoğu tek adımlık: cisim aynı adımda başka bir çarpışmayla sapıyor.
- S3'te eklem aralığımız sınırın hemen altında (29,2 mm), Chaos'unki daha iyi.
- Chaos'ta S3'ün ince uzuvları araziden geçiyor. CCD bütün gövdelerde açılınca %99 214 mm'den 20,5 mm'ye iniyor, en çoğu inmiyor.
- S1'de Chaos 12 yinelemede geçiyor, Unreal'in varsayılanı olan 8'de kayma 14,9 mm (sınır 10).

## Chaos'a ne verildi

- Sahne başına 23 ayar: 4-24 yineleme, üç partition, CCD, hareketi gözeten çarpışma. Hepsinden en iyisi ve en ucuzu yazıldı.
- Unreal'in kendi varsayılanları: çarpışma payı, eylemsizlik düzeltmesi, eklem projeksiyonu, çözücü ayarları. İlk denemede bunlar yoktu ve Chaos S4'te 78 mm gömülüyordu, düzelince 18 mm.
- Actor, `UWorld`, sahne sorgusu, olaylar ve sonucun oyun tarafına alınması (0,14-0,22 ms) süreye girmiyor. İlk adım iki motorda da sayılmıyor.

## Neyi göstermez

- Sahneleri ve sınırları biz seçtik, hakemi biz yazdık. Hakem iki motorun da kodunu kullanmaz, yalnızca konumlara bakar.
- Tek bilgisayar. Konsolda ve ARM'da ölçülmedi.
- PhysX ile kıyaslanmadı.
- Chaos kumaş, kırılma ve araç gibi burada olmayan pek çok işi de yapar.
- Bazı Chaos turları birbirinin aynısı bitmiyor (S2). En çok gömülme bu yüzden turdan tura değişir.

## Yeniden ölçmek

`tools\build.ps1 -Preset release`, sonra `bench\unreal\run_physics.ps1`. Yaklaşık 45 dakika sürer, bilgisayar boş olmalı. Ham sonuç `build\unreal\physics-results.json`.
