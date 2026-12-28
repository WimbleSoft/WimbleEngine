# Fizik işlemcide mi, ekran kartında mı?

28 Aralık 2026 araştırması. Fatih'in sorusu: "Üçüncü yolun en verimlisi olacağından emin misin?"

Buradaki sürelerin hiçbiri bu motorda ölçülmedi, hepsi yayımlanmış kaynaklardan. "Tahmin" yazan sayılar Claude'un hesabı.

Yollar: **1** hepsi işlemcide, **2** hepsi ekran kartında, **3** bölünmüş.

## Sonuç

- Kesin yanıt yok. Aynı sahneyi bir konsolda iki yolla ölçen yayın bulunamadı.
- Belirleyici olan, aynı anda uyanık (hareket eden) cisim sayısı. Az cisimde işlemci, çok cisimde ekran kartı hızlı.
- En iyi aday, aşağıda düzeltilmiş haliyle 3. yol. İşlemci çözücüsü her yolda gerekli, çünkü oyuncu, araç ve ışın sorguları anında sonuç ister.
- Kalabalık açık dünyada darboğaz çoğu zaman işlemci. Bu 3. yolun aleyhine, o yüzden fiziğin sert bir süre sınırı olmalı.

## Düzeltilmiş 3. yol (Fatih 28 Aralık'ta seçti)

1. Ayrım cismin türüne göre değil, sonucun oyunu etkileyip etkilemediğine göre. İten, durduran, yaralayan ya da kendi sesi duyulan her cisim işlemcide.
2. Su ikiye ayrılır. Tekneyi kaldıran, insanı sürükleyen yükseklik ve akıntı işlemcide (formül ya da kaba ızgara). Dalga ayrıntısı, köpük ve serpinti ekran kartında.
3. Ekran kartındaki toz ve küçük kırıntı işlemcideki cisimlere çarpar ama onları itmez. Bilgi işlemciden ekran kartına akar, geri dönmesi gerekmez.
4. İşlemcideki fiziğin sınırı konsolda ortalama 2 ms. Sınır aşılırsa moloz uyutulur, birleştirilir ya da görüntüye çevrilir.
5. Kapasite hedefi aynı anda 2.000 uyanık cisim: örneğin 12 parçalı 100 ragdoll, 30 araç, 700 moloz. Buna ek olarak 1.000 yakın NPC tam kapsül ve yer çekimiyle yürür, ayrı bütçeleri vardır.
6. Çözücünün verisi düz dizilerde ve renk gruplarında durur, gerekirse ekran kartına taşınabilir.

Ekran kartına rijit cisim çözücüsü ancak ölçüm gerektirirse yazılır: en ağır sahne sınıra sığmıyorsa ve ekran kartı çözücüsü, ışık da çalışırken karenin tamamını kısaltıyorsa.

## Uyanık cisim sayısına göre süre

[PhysMark](https://physmark.dimforge.com/linux/rigid/index.html), 10 Ekim 2026, adım başına ms. İşlemci: Rapier, 8 thread. Ekran kartı: PhysX, RTX 5080. Adım 1/120 saniye, uyku kapalı.

| Uyanık cisim | Karışık yığın, işlemci / kart | Kutu yığını, işlemci / kart |
|---|---|---|
| 128 | 0,09 / 0,49 | 0,07 / 0,42 |
| 1.024 | 0,48 / 0,73 | 0,26 / 0,46 |
| 10.000 | 4,74 / 1,38 | 1,44 / 0,81 |

- Ekran kartının öne geçtiği yer, iki ölçüm arasında düz çizgi varsayılırsa sahneye göre 1.100 ile 3.400 cisim arası (tahmin).
- Testi hazırlayan Dimforge, Rapier'in de yapımcısı. Sayfa, doğruluğun eşitlenmediğini söylüyor. İşlemcinin modeli yazmıyor.
- PhysX'in ekran kartı sürümü CUDA ister, AMD'li konsollarda çalışmaz. Hesaplama shader'ıyla yazılmış çözücüler var: [AVBD](https://graphics.cs.utah.edu/research/projects/avbd/Augmented_VBD-SIGGRAPH25.pdf) DirectX 11, [Nexus](https://dimforge.com/blog/2026/10/25/dimforge-Q3-technical-report) WebGPU ile de çalışıyor.
- Ekran kartında uyuyan cisim bedava değil: Apple M4 Max'te 10.000 cisimden biri uyanıkken adım 0,35 ms, hepsi uyanıkken 0,82 ms. [Ölçüm](https://raw.githubusercontent.com/sbobyn/three-avbd/main/docs/FINDINGS.md)

[Box3D'nin kendi ölçümleri](https://github.com/erincatto/box3d/tree/main/benchmark/amd7950x_avx2), Ryzen 9 7950X, 4,42 GHz, tek çekirdek grubu, AVX2, 60 Hz, 4 alt adım. Dosyalardaki toplam, adım sayısına bölündü.

| Sahne | Cisim | 1 thread | 4 thread | 8 thread |
|---|---|---|---|---|
| Kutu piramitleri (uyku kapalı) | 10.780 | 12,65 ms | 3,15 ms | 1,64 ms |
| Dönen tambur | 8.000 | 15,68 ms | 4,43 ms | 2,54 ms |
| Taş yığını | 10.584 | 22,52 ms | 6,31 ms | 3,65 ms |
| Yağan ragdoll'lar (12 parçalı, ortalama 198 tane, yaklaşık yarısı havada) | 2.376 | 4,59 ms | 1,37 ms | 0,82 ms |

PS5 tahmini: saat hızı, çekirdek nesli, zayıflatılmış vektör birimi ve iki çekirdek kümesi için toplam 0,40 çarpanı. 7 thread ile 2 ms'de yaklaşık 2.100 karışık cisim, 10.000 cisimde yaklaşık 9 ms. Hata payı en az %30, hiçbir çarpan fizikle ölçülmedi. 7 thread'de ragdoll parçası başına 0,38, taş başına 0,38 mikrosaniye düşüyor: 1.200 parça, 700 moloz ve 30 araç o makinede yaklaşık 0,75 ms, Fatih'in bilgisayarında 0,54 ms, PS5'te 1,9 ms eder (tahmin). Nexus benzeri bir ekran kartı çözücüsü PS5'te 1.024 cisimde 1,4-2,9 ms, 10.000 cisimde 2,6-6,0 ms sürebilir (tahmin).

## Yayınlanmış oyunlar

- **Horizon Forbidden West:** Fizik işlemcide. En sorunlu sahnelerinden birinde ortalama 2,1 ms, en kötü adım 10 ms. Dünyada yaklaşık 20.000 cisim yüklü, uyanık sayısı yazmıyor. Fiziğe ayrılmış çekirdek yok: önce fizik bütün çekirdeklerde, sonra oyun nesneleri bütün çekirdeklerde. [Notlar](https://jrouwe.nl/architectingjolt/ArchitectingJoltPhysics_Rouwe_Jorrit_Notes.pdf)
- **Just Cause 4:** 30 fps'de fiziğe 4 thread'de 8,5 ms bütçe. Yüzlerce uyanık cisme göre yapılmış. [Yazı](https://www.gamedeveloper.com/programming/aerodynamics-of-just-cause-4)
- **Claybook:** Fizik ekran kartında (kil ve sıvı parçacıkları), Xbox One'da ekran kartı süresinin %25'i. Bu maliyet çözünürlük düşünce azalmıyor. [Geliştirici](https://threadreaderapp.com/thread/1076765876148490240.html)
- **GTA 6:** Rockstar, PS5 Pro'nun işlemcisinin simülasyonu 30 fps'nin üstünde yürütmeye yetmediğini söylüyor (Kotaku'dan aktarım). [Haber](https://frvr.com/blog/news/40fps-gta-6-on-ps5-pro-isnt-possible-because-the-game-simply-batters-cpus-says-rockstar/)
- **Dragon's Dogma 2:** Darboğaz işlemciydi: karakterlerin düşünmesi ve fiziği. Çözünürlüğü düşürmek az işe yaradı. [Haber](https://automaton-media.com/en/news/dragons-dogma-2-frame-rate-issues-were-largely-caused-by-the-npcs-thinking-developers-say/)
- **Assassin's Creed Unity:** Uzaklığa göre üç ayrıntı düzeyi. Yakındaki karakter 0,5-5 ms (en çok 40 tane), 12-40 m arası 0,15 ms'den az, 40 m'den uzak 0,025 ms'den az. Yapay zekâ ve animasyon dahil, yalnız fizik değil. [Haber, Japonca](https://game.watch.impress.co.jp/docs/news/20150307_691715.html)

Rijit cisimleri ekran kartında çözüp oyuncuyu ya da araçları iten bir konsol oyunu bulunamadı. Arama sınırlıydı, "yok" demek değil.

## Ekran kartından geri okuma

- Bedeli kopyalama değil, gecikme. Beklemeden okumak 1-3 kare geç gelir. Aynı karede beklemek bir PC ölçümünde 5-15 ms tuttu. [Tez](https://odr.chalmers.se/bitstreams/72eeb17c-9864-4265-8b9f-81ab66f05545/download)
- Geç gelen ses ortalama 125 ms'den sonra fark ediliyor (televizyon konuşması, oyuncunun çıkardığı sesler daha hassas olabilir). [ITU](https://www.itu.int/dms_pubrec/itu-r/rec/bt/R-REC-BT.1359-1-199811-I!!PDF-E.pdf)
- PhysX'in tümüyle ekran kartında çalışan modunda ışın sorguları, araçlar, karakter denetleyicisi ve işlemciye çarpışma bildirimi çalışmıyor. [Belge](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/docs/DirectGPUAPI.html)

## Su

- War Thunder fizik için işlemcide 128x128, görüntü için ekran kartında 512x512'ye kadar dalga hesaplıyor (sunum metninin kopyasından). [Sunum](https://api.sambuz.com/doc/bringing-waveworks-online-ppt-presentation-97773)
- Uncharted 4 suya bağlı oyun sorgularını ekran kartında yapıyor, 0,1-0,3 ms. [Sunum](https://advances.realtimerendering.com/s2016/Rendering%20rapids%20in%20Uncharted%204.pptx)
- İşlemcide akan su ızgarası için kullanılabilir bir süre bulunamadı, kendimiz ölçmeliyiz.

## Tasarımda açık kalanlar

- **Çekirdek düzeni:** Konsolda oyuna yaklaşık 7 çekirdek düşüyor, fizik 7-8 çekirdeği kendine ayıramaz. İki düzen ölçülmeli: fizik tek bir 4'lü kümede ayrı çalışır, ya da önce bütün çekirdekleri kullanıp sonra bırakır (Horizon'un düzeni).
- **En kötü adım:** Ortalama değil, birden uyanan cisimler kareyi bozuyor. Sınır en kötü %1 için de konmalı.
- **Uzaklık düzeyleri:** Uzaktaki araç ve insan için basit fizik. Kazancı bizim sahnede ölçülmedi.
- **Grafik katmanı:** Hesaplama shader'ı desteği henüz yok, 3. yolun ekran kartı kısmından önce eklenmeli.
