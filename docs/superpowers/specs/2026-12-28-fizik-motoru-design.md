# Fizik motorunun çekirdeği: tasarım

28 Aralık 2026. **Durum: Fatih 28 Aralık 2026'da onayladı (1. bölüm). 2. bölüm ayrı onay ister.**

Bu motorda henüz hiçbir fizik süresi ölçülmedi. "Hedef" istenen sayı, "tahmin" yayımlanmış ölçümlerden yapılan hesap. Kaynaklar `docs/fizik-arastirma.md` dosyasında, kodu yazana gereken sabitler ve biçimler `docs/fizik-ayrinti.md` dosyasında.

## Ne yapıyoruz, neden

Motorun amacı, gerçek olayların yaşandığı ve bir bilginin bütün nesnelere ulaşabildiği bir açık dünya. Bunun altında iki işi birden yapan bir fizik motoru gerekiyor: çok sayıda cismi doğru hareket ettirmek ve her çarpışmayı yapay zekâya, sese ve görüntüye bildirmek. Fatih bunun Chaos ve PhysX'ten verimli olmasını istiyor.

İş bitince görüntüleyicide şu sahne çalışır: tepelik bir arazide 1.000 kişi yürür, 30 araba sürülür, bir patlama 770 moloz parçasını ve çevredeki insanları savurur, sonra her şey durulur. Ekranda fiziğin kaç milisaniye sürdüğü yazar. Yanında, aynı sahnelerde Chaos'la karşılaştırma tablosu olur.

## Hedefler

| Yük | Konsolda, 7 çekirdek | Fatih'in bilgisayarında, 7 çekirdek |
|---|---|---|
| 2.000 hareketli cisim, patlama sırasındaki ortalama adım | 2 ms | 0,58 ms |
| Aynı sahnenin tamamı, en yavaş %1 | 4 ms | 1,15 ms |
| Aynı sahnede tek en kötü adım | 8 ms | 2,3 ms |
| 1.000 yakın NPC'nin yürüyüşü (ayrı bütçe) | 1 ms | 0,29 ms |
| 20.000 uyuyan cisim, 10 hareketli | 0,2 ms | 0,06 ms |

Elimizde konsol olmadığı için ölçüm sağdaki sütuna göre yapılır. Sağdaki sütun soldakinin tahmini çevirisidir, hata payı en az %30. İlk üç satır, NPC yürüyüşü dışında adımın tamamını kapsar: cisim bulma, temas, çözücü, araçlar, kayıtlar ve sonucun yazılması.

- **Chaos'a göre:** dört ortak sahnede, eşit kararlılıkta ve 8 çekirdekte ortalama en az 1,5 kat hızlı, hiçbirinde yavaş değil.
- **Doğruluk:** serbest düşüş, sürtünme, sarkaç ve momentum hesapla uyuşur. Yığınlar ayakta kalır, cisimler titremez, duvardan geçmez, yere temas ederken arada görünür boşluk kalmaz.
- **Tekrarlanabilirlik:** aynı başlangıç, kaç çekirdek çalışırsa çalışsın bit bit aynı sonucu verir.
- **Büyük dünya:** adımın süresi yüklü dünyanın büyüklüğüne bağlı değildir. Merkezden 100 km uzakta da doğru çalışır.
- **Haberleşme:** bir çarpışmanın yeri ve gücü bir kez yazılır, bütün sistemler aynı kaydı okur.

**Hedef ne kadar zor:** Box3D, bilinen en hızlı açık kaynak motorlardan biri. Yayımlanmış süreleri bizim sahneye ölçeklenince Fatih'in bilgisayarında yaklaşık 0,56 ms çıkıyor (tahmin). O ölçümde ragdoll'ların yaklaşık yarısı havada; hepsi yerdeyken 0,7 ms'yi geçebilir. Onaydan sonra Box3D bu bilgisayarda ölçüldü: ragdoll sahnesinde 7 çekirdekte parça başına 0,30 mikrosaniye, yani aynı hesap yaklaşık 0,62 ms veriyor (tahmin). Yani hedef o motorun seviyesinde ve yedek payı yok. Yapım sırası bunu erken görecek şekilde kuruldu.

## Kapsam dışı

Bunlar ayrı projeler. Önerilen sıra: su, gerçekçi araç, kaslı insan ve hayvan, yıkım ve toz, fizikten ses.

- Su yüksekliği, akıntı ve kaldırma kuvveti.
- Motor, vites ve lastik ayrıntısı. Burada yalnızca test aracı var.
- Kendi kaslarıyla dengede duran insan ve hayvan. Burada yalnızca kendini bırakmış gövde (ragdoll) var.
- Duvarın parçalanması, toz ve kırıntı. Burada moloz hazır parçalardan oluşur.
- Kumaş, yumuşak cisim, ekran kartında çözücü, ağ eşitlemesi, editör.
- İşlemci türleri arasında bit bit aynı sonuç.

## Teknik olarak çalışsa da başarısızlık sayılacaklar

- Test sahnesinde hızlı, dolu bir açık dünyada yavaş olması.
- Ortalaması iyi olup patlama anında kareyi takması.
- Cisimlerin havada asılı durması, titremesi ya da durduk yere fırlaması.
- Diğer sistemlerin fiziği beklemek ya da sonucunu kopyalamak zorunda kalması.
- Oyuna gerekmeyen özelliklerle şişmesi.

## Sınırlar

- C++20, `docs/asama-1.md` kuralları: istisna, STL kapsayıcısı ve oyun sırasında heap yok, uyarı hata sayılır.
- Konsolda oyuna yaklaşık 7 çekirdek düşüyor, taşınabilir cihazda 4. ARM64 derlemesi bozulmaz.
- Unreal'in kaynak kodu okunabilir, kopyalanmaz.
- Kodu ve testleri CLI işleri yazar. Kabuk ve internet erişimleri yok, bu yüzden sayılar belgede durur.

## Değerlendirilen yollar

1. **Hepsi işlemcide.** Basit, her donanımda aynı, sonuç aynı adımda hazır. Çok sayıda toz ve serpintide işlemciyi boğar.
2. **Hepsi ekran kartında.** On binlerce cisimde hızlı. Sonuç işlemciye 1-3 kare geç gelir, araç ve ışın sorguları zorlaşır, ışıkla aynı kartı paylaşır.
3. **Bölünmüş.** Oyunu etkileyen her şey işlemcide, yalnızca görüntü olanlar ekran kartında.

**Fatih 3. yolu seçti.** 2.000 cisimde işlemci ile güçlü bir ekran kartı yayımlanmış ölçümlerde başa baş, ama ekran kartı ışıkla meşgul ve sonuç aynı adımda gerekiyor. Bu belge 3. yolun işlemci kısmını anlatır. Hazır motor (Jolt, Box3D) en ucuz yoldu, Fatih kendi motorumuzu istedi.

## Fatih'in kararları

- Kendi fizik motorumuz yazılır, ilk iş budur, ölçütü verimdir.
- 3. yol: iten, durduran, yaralayan ya da sesi duyulan her cisim işlemcide.
- Hedef aynı anda 2.000 hareketli cisim ve 1.000 yakın NPC. Yakın NPC tam kapsül ve yer çekimiyle hareket eder, uzaktaki yalnızca zemin yüksekliğini izler.
- Sistemler birbiriyle haberleşir. Birkaç çekirdek büyük sistemlere ayrılır, kalanlar omurgayı taşır.
- En az 60 fps, gelecek konsollar ve ARM.

Bundan sonraki bölümlerin tamamı Claude'un seçimi.

## Bir adımda ne olur

Fizik saniyede 60 adım atar:

1. Yeni ve silinen cisimler işlenir, diğer sistemlerin istekleri (kuvvet uygula, taşı) sabit bir sırayla uygulanır.
2. Yakın NPC'ler yürür, araçların tekerlek kuvvetleri hesaplanır.
3. Birbirine yaklaşan cisimler bulunur, temas noktaları hesaplanır.
4. Çözücü adımı dört alt adıma böler, her birinde hızları ve konumları düzeltir.
5. Çok hızlı cisimlerin yolu denetlenir ki duvardan geçmesinler.
6. Konumlar, çarpışma kayıtları ve arama ağacı yazılır. Duranlar uyutulur.
7. Yapay zekâ, ses ve görüntü bu sonucu okur.

Çizim kendi hızında çalışır, iki adımın arasını tamamlar ve en çok bir adım (16,7 ms) geriden gelir. Fizik yetişemezse bir karede en çok iki adım atılır, kalan süre atılır: oyun kısa süre yavaşlar, kilitlenmez.

## Parçalar

**Cisim türleri.** Sabit (duvar, zemin), kinematik (asansör, dönen köprü: yolu dışarıdan verilir, itilmez) ve hareketli. Bir cisim birden çok şekilden oluşabilir.

**Dünya.** Cismin yeri 64 bit sayıyla tutulur, hesaplar cisme göre 32 bit yapılır. Sabit dünya 256 metrelik karolarda durur: yükseklik haritası, yerleştirilmiş gövdeler ve üçgen modeller. Karo önceden hazırlanır, oyunda değişmez. Karo eklemek tabloya bir satır yazmaktır, hiçbir şey yeniden kurulmaz. Hareketliler, uyuyanlar ve sabit dünya ayrı arama ağaçlarındadır.

**Temas.** Şekiller: küre, kapsül, dışbükey gövde (kutu dahil, en çok 32 köşe), yükseklik haritası, üçgen model. Neredeyse hiç kıpırdamayan temas yeniden hesaplanmaz. Düz zeminde üçgen kenarlarına takılma önlenir. Hızlı cisim sabit dünyaya karşı denetlenir. İki hızlı cismin birbirinin içinden geçmesi bu sürümde önlenmez, mermiler ışınla hesaplanır.

**Çözücü.** Yöntem, alt adımlı yumuşak kısıt (soft step). Ağır cisim hafifin üstündeyken ve uzun eklem zincirlerinde kararlı, süresi öngörülebilir, Box3D'de denenmiş. Temaslar ve eklemler, aynı renkteki hiçbir ikisi aynı cisme dokunmayacak şekilde renklere ayrılır, böylece çekirdekler kilitsiz çalışır. Her renk 8'li gruplar halinde tek komutla işlenir. Box3D eklemleri tek tek çözüyor, bizde onlar da 8'li: 2.000 cismin 1.200'ü ragdoll parçası olduğu için kazancı en çok burada bekliyoruz.

**Çekirdeklere dağıtım.** Bir adımda yaklaşık 170 kez bütün çekirdeklerin birbirini beklemesi gerekiyor (tahmin). Bugünkü `parallel_for` ile bu 0,07-0,63 ms tutardı (tahmin), hedefin tamamı kadar. Bu yüzden her çekirdek adım boyunca tek bir işin içinde kalır ve sıradaki parçayı kendisi alır.

**Uyku.** Yarım saniye duran, birbirine değen cisimler birlikte uyur ve hareketli listelerden çıkar. Biri dokunursa, altındaki destek kalkarsa ya da kuvvet uygulanırsa birlikte uyanır. Hareketli sayısı 2.000'i geçince molozun uyku eşiği gevşer. Bu karar süreye değil sayıya bakar, yoksa sonuç her çalıştırmada değişirdi.

**Yakın NPC.** 1,8 metre, 75 kg kapsül. Yer çekimiyle düşer, 45 dereceye kadar yokuşu ve 30 santimlik basamağı çıkar, dik yamaçtan kayar, duvarda durur, hareketli zeminle taşınır. Kapsülü çözücü değil, 1.000 NPC'yi toplu işleyen bir yürüyüş kodu taşır; Unreal'de de yürüyen karakteri çözücü taşımıyor. Her NPC çevresini adımda bir kez tarar ve bütün hesabı o listeyle yapar. Yanında hareketli bir cisim varsa çözücüye 75 kg'lık gövde olarak girer: araba ona çarpınca yavaşlar, o da savrulur. Eşyayı en çok 300 N ile iter.

**Uzak NPC.** Bugünkü kalabalık gibi yürür, yüksekliği araziden alır. Yakınlık sınırı en çok 1.000 kişi kalacak şekilde kendini ayarlar, 70 metreyi geçmez; iki metrekareye bir kişi düşen çok sıkışık bir kalabalıkta yaklaşık 25 metreye iner. Araçların ve patlamaların çevresindeki NPC'ler de yakın sayılır, yoksa uzaktaki bir araba insanların içinden geçerdi.

**Ragdoll.** Bir vuruş NPC'nin hızını 3 m/s'den çok değiştirirse 12 parçalı gövdeye döner. NPC'lerden aynı anda en çok 100 ragdoll olur, adım başına en çok 25 yeni. Yer yoksa en uzaktaki duran ragdoll'un yeri kullanılır, o da yoksa NPC tek kapsül olarak yuvarlanır. Bir süre durduktan sonra ayağa kalkar, kalkış animasyonu bu projede yok.

**Test aracı.** 1.500 kg tek gövde, dört tekerlek yeri ışınla arar, yay ve sürtünme sınırı var. İnsanların ve molozun arasına sürmeye yeter.

## Diğer sistemlerle haberleşme

- Fiziğin yönettiği cismin yeri tek yerde durur. ECS'teki konum bileşeni onun birebir kopyasıdır ve yalnızca fizik köprüsü yazar.
- Sonuç üç bellekte dönüşümlü tutulur: yazılmakta olan, son biten ve ondan önceki adım. Kimse kilit almaz, yarım yazılmış veri görmez.
- **Çarpışma kaydı:** kim, kime, nerede, hangi yönde, ne kadar güçle, hangi hızla, hangi malzemeler. **Sürtünme kaydı:** süren kayma ve yuvarlanma için kuvvet, hız ve süre. Adım başına en çok 1.024 ve 512 kayıt. Taşarsa en zayıflar düşer ve sayısı yazılır.
- Işın, şekil süpürme ve örtüşme sorguları toplu çağrılır, adım bitince her çekirdekten serbesttir.
- İstekler her çekirdekte ayrı listeye yazılır, sonraki adımın başında sabit sırayla uygulanır.
- İleride bütün nesneler arasındaki mesaj sistemi bu kayıtları okur.

## Çekirdekler

Fatih büyük sistemlerin kendi çekirdeklerinde çalışmasını istiyor. Fizik iki düzende de çalışacak şekilde yazılır:

- **Önce hepsi:** Fizik bütün çekirdeklerde çalışır, bitince diğer sistemler başlar. 1. bölüm bununla yapılır, çünkü şu an fizikle aynı anda çalışacak bir yapay zekâ ya da ses yok, boş kalan çekirdek israf olurdu.
- **Ayrılmış:** Fizik kendi dört çekirdeğinde çalışır, kalanlar aynı anda omurgayı taşır. 2. bölümün sonunda 100.000 kişilik kalabalık ve çizim birlikte çalışırken ölçülür.

Hangisi karenin tamamını kısaltırsa o kalır. Ölçülmeden söylenebilen tek şey, dört çekirdekte fiziğin kendisinin yaklaşık 1,55 kat uzun süreceği (Box3D ölçümünden). Ayrılmış düzen ancak diğer çekirdekler o sırada iş bulursa kazandırır.

## Bellek ve üst sınırlar

32.768 cisim, 4.096 hareketli cisim (NPC gövdeleri dahil), 65.536 temas çifti, 98.304 temas yüzeyi, 8.192 eklem, 1.024 yakın NPC. Hepsi açılışta ayrılır: cisimler için 64 MB, sabit dünya için 128 MB. Sınır aşılınca motor çökmez, sabit bir sırayla düşürür, sayar ve bildirir. Tek istisna istek listesi: adım başına 16.384 istek ancak bir hatayla dolar, ECS'te olduğu gibi program durur. 2.000 hareketli cisim süre hedefidir, 4.096 bellek sınırı.

## Doğru ve hızlı olduğunu nasıl anlayacağız

- **Hesapla karşılaştırma:** serbest düşüş, eğimde sürtünme, sarkaç, çarpışma, dönen cisim.
- **Davranış:** yığın, ragdoll eklemi, duvardan geçmeme, düz zeminde takılmama, uyku ve uyanma, 1.500 kg'ın 10 kg üstünde durması.
- **Aynılık:** 1, 2, 7 ve 32 worker ile aynı sonuç. 8'li kod, aynı kodun sade sürümüyle bit bit aynı.
- **Testlerin kendisi:** bilerek bozulan yaklaşık on sürümün her birini en az bir test yakalar.
- **Hız:** altı sabit sahne, 1, 4, 7, 8 ve 16 çekirdek. Ortalama, en yavaş %1 ve en kötü adım ayrı yazılır.
- **Chaos:** iki motor aynı sahne dosyasını okur. Gömülmeyi, kaymayı ve eklem hatasını ayrı bir program ölçer. İki motorun da bu sınırlardan geçen en hızlı ayarı karşılaştırılır.
- **Box3D (Fatih izin verdi):** aynı sahnelerde ölçü olarak çalışır, motora girmez. Tahminlerin yerine Fatih'in bilgisayarında ölçülmüş sayı koyar.

## Yapım sırası

**1. bölüm: çekirdek**

| Adım | Bitince görülen | Sınır |
|---|---|---|
| 1. Matematik ve 8'li işlem katmanı | AVX2 ve sade sürüm bit bit aynı, ARM64 derleniyor | |
| 2. Kutular, temas, çözücü, çekirdeklere dağıtım | 1.980 kutuluk piramitlerin süresi | 7 çekirdekte 0,40 ms'yi geçerse durulur ve düzeltilir |
| 3. Görüntüleyicide fizik sahnesi | Piramitler yıkılıyor | |
| 4. Kapsül, küre, eklem, ragdoll | 160 ragdoll düz zemine düşüyor | Eklem açıklığı en çok 3 cm |
| 5. Uyku ve uyanma | 20.000 uyuyan cisim, düz zeminde | 0,06 ms |
| 6. Arazi, moloz gövdeleri, üçgen modeller, hızlı cisim, sorgular | Moloz yığını ve ragdoll'lar arazide, 100.000 sabit şekil | Duvardan geçen yok, uyuyan dünya hâlâ 0,06 ms |
| 7. Kayıtlar, istekler, ECS köprüsü | Çarpışmalar ekranda parlıyor | |
| 8. Chaos karşılaştırması | Hız ve kararlılık tablosu | 1,5 kat hedefi |

Burada durulur, sonuç Fatih'e gösterilir, 2. bölüm için onayı alınır.

**2. bölüm: yaşayan sahne**

| Adım | Bitince görülen | Sınır |
|---|---|---|
| 9. NPC yürüyüşü | Test kasabasında 1.000 kişi | 0,29 ms, 10. adımda yeniden |
| 10. Yakın ve uzak NPC, itme, ragdoll'a geçiş | 100.000 kişilik kalabalık tepelerde | |
| 11. Test aracı | Araba molozun üstünden geçiyor, insana çarpıyor | |
| 12. Hedef sahne ve patlama, hızlandırma | 2.000 cisim ve 1.000 NPC birlikte | 0,58, 1,15 ve 2,3 ms |
| 13. Ayrılmış çekirdek denemesi | İki düzenin karşılaştırması | |

**Hedef tutmazsa sıra:** (1) en yavaş parça hızlandırılır, en çok beş tur; (2) uzaktaki ragdoll'lar az parçaya iner; (3) konsol sınırı 1.500 hareketli cisme çekilir; (4) ancak bundan sonra ekran kartında çözücü konuşulur. Taşınabilir cihazın sınırları 4 çekirdek ölçümünden sonra seçilir.

## Maliyet (tahmin)

| | Kredi | Süre |
|---|---|---|
| 1. bölüm | 40-60 $ | 4-9 saat |
| 2. bölüm | 25-45 $ | 3-7 saat |

Önceki iki aşamanın iş başına maliyetinden ve hızından hesaplandı. 31 günlük 180 $ sınırından yaklaşık 130 $ kaldı.

## Riskler

- **En kötü adım.** Patlamada yüzlerce cisim birden uyanıyor. Yeni temasların kaydı ve renk ataması tek çekirdekte yapılan işler, konsolda 4 ms'yi aşabilir. Bu adım baştan ayrı ölçülür. Önlemler: ragdoll'ların adım başına 25'er başlaması, hızlı cisim denetiminde ragdoll'un yalnızca gövde ve başına bakılması, tek çekirdekli işlerin süre sınırı.
- **NPC bütçesi.** Hiç ölçülmedi, kalabalık bir kasabada iki katına çıkabilir. Önlem: çevre taramasının sonucu birkaç adım kullanılır, en yakın 300 kişinin dışındakiler saniyede 30 kez hesaplanır.
- **Önbellek.** Bir adımda dokunulan veri yaklaşık 4,3 MB (tahmin), konsolun bir çekirdek kümesinde 4 MB var. Veri boyutu her sahnede ölçülür.
- **Çeviri çarpanı.** Bilgisayardan konsola geçişteki hata payı yüzünden konsol için söz verilmez, aralık verilir.

## Kodu yazana bırakılanlar

Dosya ve isim düzeni, ağacın yenilenme yöntemi (7 çekirdekte en çok 0,05 ms), renk ve parça sayısı, dışbükey gövdeyi üreten algoritma, sahnelerin tam yerleşimi, görüntüleyicinin renkleri. `docs/fizik-ayrinti.md` içindeki sabitler başlangıç değeridir: ölçümle ve gerekçesi yazılarak değiştirilebilir. Test eşikleri yalnızca yazılı gerekçeyle değişir.
