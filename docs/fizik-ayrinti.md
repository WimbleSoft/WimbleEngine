# Fizik çekirdeği: sabitler ve biçimler

`docs/superpowers/specs/2026-12-28-fizik-motoru-design.md` tasarımının kodu yazana gereken eki. Aşama sözleşmesi bundan çıkar. Sayılar başlangıç değeridir: ölçümle, gerekçesi yazılarak değişir. Çözücü sabitlerinin ve birçok fikrin kaynağı [Box3D](https://github.com/erincatto/box3d) (MIT), kod kopyalanmaz.

Birimler metre, kilogram, saniye. Y yukarı. Yer çekimi 9,81. Adım `dt = 1/60`, alt adım `h = 1/240`.

## Yerleşim ve bağımlılık

- `core/simd.h`: 8'li `f32x8`. AVX2'de bir, NEON'da iki yazmaç, testlerde düz `float[8]`. `<immintrin.h>` ve `<arm_neon.h>` yalnızca burada; `docs/asama-1.md` izin listesi buna göre değişir. Açılışta AVX2 ve FMA denetlenir. `CMakeLists.txt` bugün `/arch:AVX2`'yi yalnızca `release`'e veriyor; ilk iş onu bütün x64 preset'lerine ekler.
- Yalnızca toplama, çarpma, bölme, karekök ve açık yazılmış FMA kullanılır. `rcp`, `rsqrt` ve C kitaplığının `sin`/`cos`'u yok, kendi sürümümüz var. AVX2 ile `float[8]` bit bit aynı olmalı. NEON için aynı bitler şart değil, elimizde ARM işlemci yok.
- `math/`: vektör, quaternion, matris. `physics/`: core, memory, jobs ve math'i bilir, ECS'i bilmez. `physics/cook/`: dışbükey gövde, üçgen ağacı, kenar bayrakları, karo üretimi; yüklemede çalışır, çağıranın belleğini kullanır. `physics_ecs/`: ikisini birden bilen ince köprü.
- Yeni bellek etiketleri: `physics` 64 MB, `physics_geometry` 128 MB.

## Veri

- **Gövde türü:** sabit, kinematik, hareketli. Kinematik gövdenin hızını dışarısı verir; temas impulsu ona yazılmaz ama konum farkı her alt adımda ilerler. Sabit cisim yumuşaklığıyla çözülür, renk maskesinde sabit sayılır, hareket ederken değdiğini uyutmaz. Gövde başına en çok 32 şekil, gövdeler için 65.536 şekil. Temasın anahtarı iki şeklin numarasıdır, sabit tarafta karo, parça ve alt şekil.
- **Konum kaydı, tam 64 bayt:** konum `f64[3]`, dönüş `f32[4]`, hız `f32[3]`, açısal hız `f32[3]`. Değişmeyen gövde numarasıyla dizinlenir. Entity, şekil ve bayraklar ayrı dizidedir.
- **Üç kopya:** `k` adımı `k-1` kopyasını okur, `k` kopyasına yazar. Çizim biten son iki adımın arasını tamamladığı için, fizik diğer sistemlerle aynı anda çalışırken üçüncü kopya gerekir. Duran cisim iki adım daha yazılır ki kopyalar aynı olsun. `k+1` adımı, `k-2` kopyasını okuyanlar bitmeden başlamaz. Hareketli ağaç iki kopyalıdır. Karo tablosu, uyuyan ağaçları ve şekil dizileri tek kopyadır, yalnızca adım sınırında, hiçbir sorgu çalışmazken değişir.
- `f64` yalnızca konumda, sorgu başlangıcında ve sorgu sonucunda var. Bir çiftin göreli konumu `f32(konumB - konumA)` ile bir kez kurulur.
- **Çözücü gövdesi, 64 bayt:** hız, açısal hız, konum farkı, bayrak, dönüş farkı. 0 numara sabit dünyadır, hiç yazılmaz.
- **Bağlantı:** ECS'te `BodyRef{u32 index, u32 generation}`, gövdede entity numarası. Bileşen entity doğarken eklenir, sonradan yalnızca doldurulur. ECS'teki konum bileşeni `Pose{f64 position[3]; f32 rotation[4];}`, `math/` içinde tanımlıdır ve gövdesi olan entity'de yalnızca köprü yazar. Çizim, kameraya göre farkı `f64` konumdan alıp 32 bitlik matrisi kendisi kurar. `samples/crowd` ve onun `Transform`'u olduğu gibi kalır, hedef sahne yeni bir örnektir.
- Temas çifti yaklaşık 128, temas yüzeyi yaklaşık 192 bayt. Uyuyan temas yerinde kalır, hareketli olanlar ayrı bir dizinde tutulur.

## Bir adımın sırası

İstekler, doğan ve silinen cisimler, karo değişimi (en çok 2) · NPC'lerin ve araçların isteklerini toplama · NPC yürüyüşü · araç kuvvetleri · itme ve uyandırmaları birleştirme · çift arama · temas · çözücü · hızlı cisim denetimi ve konumların yazılması · NPC'ye geri okuma, ragdoll'a geçiş · ağaç · kayıtlar · uyku · köprünün ECS'e yazması · `Schedule::update`.

Adım, kendisine verilen `JobSystem` üzerinde çalışır ve bütün worker'ları mı yoksa bir grubu mu aldığını bilmez. Ayrılmış çekirdek denemesinde bu, kendi thread'inden kurulan ikinci bir `JobSystem` örneğidir; bunun için 13. adımda `JobSystemDesc` bir çekirdek maskesi alır, çünkü bugünkü yerleştirme iki küçük sistemi aynı gruba koyar. O düzende köprünün okuması ve yazması, `Schedule::update` çalışmazken ana sistemde yapılır. Boşta kalanların omurgaya yardımı ancak deneme gerektirirse eklenir.

## Çözücü

- Alt adım: hızları ilerlet, warm start, sapmalı çöz (temasta yalnızca normal), konumları ilerlet, sapmasız çöz (normal, burulma, sürtünme). Sonda bir kez sekme.
- Yumuşaklık: iki hareketli arasında alt adım hızının altıda biri (4 alt adımda 40 Hz, 6 ve üstünde 60) ve sönüm 10; 5 mm'den derinde 60 Hz'in dikliğiyle sertleşir. Sabit cisimle 60 Hz ve sönüm 5, eklemde alt adım hızının dörtte biri (30-60 Hz) ve sönüm 2. Sabitler `tuning.h`'de. Neden 40: 50 ve 60 Hz'te 4 alt adımda yüksek yığın kayıyor, 30'da ağır yükün altındaki uzuv 4 cm gömülüyor (31 Aralık ölçümü). İtme hızı temasta en çok 3 m/s, eklem noktasında en çok 10 m/s (3 m/s çarpmada eklemi açık bırakırdı). Koni, burulma ve menteşe sınırı en çok 10 rad/s ile düzelir. `w = 2*pi*hz`, `a1 = 2*sönüm + h*w`, `a2 = h*w*a1`, `sapma = w/a1`, `kütle = a2/(1+a2)`, `impuls = 1/(1+a2)`.
- Sınırlar: 400 m/s, alt adım başına 45 derece. Sekme 1 m/s'nin üstünde. Sürtünme `sqrt(a*b)`, sekme büyük olanı. Yüzey başına ortada tek 2B sürtünme ve bir burulma satırı.
- Dönen uzun cisim için jiroskop terimi, asal eylemsizlikler %20'den farklıysa alt adımda bir örtük tur.
- Eklem: küresel (koni, burulma sınırı, sürtünme torku) ve menteşe (sınır, sürtünme torku). Eklemler de renk ve tür başına 8'li.
- **Renk:** gövde başına `u32` maske. İki hareketli en küçük boş rengi, sabit cisimli temas en büyük boş rengi alır. Yer yoksa taşma kümesi, o tek çekirdekte ve ilk çözülür. Renk çifte değil yüzeye verilir, yoksa aynı çiftin iki yüzeyi aynı sekizliye düşerdi. Renkler adımlar arasında kalır; yüzey doğunca, kaybolunca ya da gövdelerden biri uyuyup uyanınca numara sırasıyla yenilenir.
- **Dağıtım:** adım başına çekirdek başı tek iş. Aşamalar önceden düz diziye yazılır (tür, renk, ilk parça, parça sayısı, kalan sayaç). Çözücünün aşamalarını, renkleri birleştiren tek parçalı aşama yazar ve açar, çünkü sayılar ancak temastan sonra bellidir. Worker önce kendi parçalarını, sonra kalanları alır. Parçanın işareti aşama numarasını tutar ve önceki değerden CAS ile alınır, böylece geç kalan worker eski aşamanın işini yapamaz. Aşamayı bitiren son worker sıradakini açar, parçası olmayanları atlar, sabit bir yönetici yoktur. Aşama içinden `submit`, `wait` ya da `parallel_for` çağrılmaz, çağrılırsa kilitlenir. Parça en az 4 sekizli ya da 32 gövde. Uzun beklemede işletim sistemine yol verilir ve sayılır.
- **Aynılık:** yapıyı değiştiren her şey (temas başı ve sonu, renk, uyku, uyanma, kayıt) worker başına bit kümesinde toplanır, birleştirilir, numara sırasıyla uygulanır. Henüz numarası olmayan yeni çiftler worker listelerinde toplanır, anahtara göre sıralanıp numara alır. Worker'lar arasında kayan noktalı toplama yapılmaz.

## Temas ve hızlı cisim

- Küre ve kapsül çiftleri kapalı formülle. Gövde ile küre ve kapsül GJK, iç içeyken SAT. Gövde ile gövde ve üçgen SAT: önce önceki adımın ayıran ekseni, sonra yüzler, sonra Gauss haritasıyla kenarlar. Kenar, yüzü 2,5 mm geçerse seçilir. Yüzey başına en çok 4 nokta, arazide çift başına en çok 4 yüzey.
- Temas 20 mm kala kurulur, dinlenme mesafesi her çiftte 0'dır. Adım içinde değecek hızlı çiftin teması değeceği anda aranır ve önceden kurulur; adım sonunda 10 mm'den az girecek (sıyıran) çift önceden kurulmaz. Araziye ve üçgen modele bu tahmin yapılmaz.
- Yeniden kullanma: göreli hareket `min(20 mm, 0,25 * küçük iç yarıçap)` altındaysa yüzey yeniden hesaplanmaz, yalnızca uzaklığı güncellenir. Temas noktası olmayan çift, göreli hareketi `kayıtlı uzaklık - 20 mm` değerini aşınca yeniden hesaplanır.
- İç kenar: hazırlama her üçgen kenarı için düz, içbükey, dışbükey ya da açık bilgisini yazar (5 derecenin altı düz). Düz ve içbükey kenarda üçgenin kendi normali kullanılır.
- Hızlı cisim: adımdaki hareketi, dönüşle en uzak şeklinin aldığı yol dahil, `min(0,5 * iç yarıçap, 0,10 m)` değerini aşan, sabit dünyaya karşı süpürülür. Ragdoll'da yalnızca kalça, göğüs ve baş. Hızlı cisim araziden geçemediği için yukarı alma yalnızca son çaredir: o adımda merkezi araziyi yukarıdan aşağı geçen ve merkezi bir şeklinin içinde olan cisim yüzeye geri konur. Delikten giren ya da arazinin altında doğan cisme dokunulmaz.
- Araçların birbirine kapanma hızı yaklaşık 50 m/s'yi aşarsa geçiş olabilir, bilinen sınırdır.

## Dünya

- Karo 256 m, yükseklik aralığı 1 m, `u16` yükseklik ve 1/128 m basamak, komşu kenarıyla 259 x 259 örnek. Köşegen hep (x,z) ile (x+1,z+1) arasında. Temas, NPC ve çizim aynı çözme fonksiyonunu kullanır. Malzeme `u8`, 255 delik.
- Karo içinde 32 bit ve karo köşesine göre. Döner 16 x 16 karo tablosu. Zemini olmayan karodaki cisim askıya alınır, silinmez.
- Sabit parça, karoya yerleştirilmiş bir gövde ya da üçgen model örneğidir (konum, dönüş, şekil, malzeme), gövde numarası harcamaz. Ağaçtaki payıyla en çok 100 bayt.
- Uyuyanlar karo başına küçük ağaçta. Hareketli ağaç yalnızca uyanık cisimleri ve yakın NPC'leri tutar.
- Çift arama yalnızca büyütülmüş kutusundan çıkan cisim için: pay `0,25 * yarıçap`, 2-10 cm arası, artı iki adımlık hız.

## Malzeme

Unreal'deki PhysicsMat'ın karşılığı, Fatih istedi (28 Aralık).

- Dünya başına 255 satırlık tablo: `world.set_material(id, {.friction, .restitution, .friction_combine, .restitution_combine})`. Her satırın varsayılanı sürtünme 0,6 ve sekme 0. 255 deliktir.
- Numara verilen yerler: şekil (`ShapeDesc::material`), gövde (`world.set_body_material`), üçgen modelde her üçgen (`cook_mesh`'e verilen dizi), arazide her 1 m'lik kare.
- İki yüzey farklı kural isterse öncelik: geometrik ortalama < ortalama < en küçük < çarpım < en büyük. Sürtünmede varsayılan geometrik ortalama, sekmede en büyük. Sekmesi 0 olan bir yüzey, sekmeyi kısmak istiyorsa çarpım seçmeli: varsayılan en büyük, en küçüğü geçer.
- Tablo değişince uyanık temas sonraki adımda yeni değeri alır, uyuyanlar uyandırılmaz. Gövdenin numarası değişince üstündekiler uyanır.

## Uyku

- En hızlı noktası 0,5 saniye 0,05 m/s'nin altında kalan cisim durgundur. Her 8 adımda bir, birbirine değen gruplar bulunur; grubun tamamı durgunsa birlikte uyur.
- Moloz bayraklı cisim, hareketli sayısı (NPC gövdeleri hariç) 2.000'i aşınca 0,1 saniye ve 0,3 m/s ile durgun sayılır.
- Uyanan grup saklanan impulslarla geri gelir. 4.096 sınırı doluysa grup uyanmaz, yer açılana kadar sabit davranır. Çift sınırı 98.304, yüzey sınırı 65.536, yuva çift değince alınır. Yüzey sınırı dolunca sabit dünyayla olan yüzeyler korunur, en büyük numaralı hareketli çiftler düşer.

## NPC ve ragdoll

- Kapsül 1,8 m, yarıçap 0,30 m; çarpışma gövdesi ayaktan 0,35 m yukarıda başlar, böylece basamak ayrı bir işlem istemez. Zemin 5 dikey ışınla, `normal.y >= 0,70`. Ayak zemine adımda en çok 5 cm yaklaşır.
- Çevre adımda bir kez taranır: en çok 64 üçgen, 16 cisim. En çok 8 düzlem, en çok 8 tur. Yerdeyken düzlem normalleri yataya yatırılır, yatay payı 0,2'nin altındakiler atlanır. Düşüş hızı en çok 50 m/s.
- NPC'ler birbirini en çok 4 komşuyla, adımda 2 cm'ye kadar iter. Yönlendirme kalabalık sisteminde kalır.
- Taramada uyanık bir cisim bulunan NPC o adım çözücüye girer: kütle 75 kg, dönmez, yer çekimsiz, yalnızca uyanık cisimlerle temas eder, uyumayı engellemez, kimseyi uyandırmaz. Çözücünün verdiği hız farkı NPC'ye eklenir.
- İtme: bütün cisimlere toplam `300 N * dt`. NPC çözücüye, yürüyüşünün cisme doğru olan hız payı çıkarılarak girer, yoksa hem temas hem itme aynı işi iki kez yapardı. Uyuyanı ancak sürtünmeyi yenecekse uyandırır.
- Yakın olma sınırı oyuncuya uzaklığın 1 m'lik sayımından: içeri 850 kişi ve en çok 60 m, dışarı 1.000 kişi ve en çok 70 m, en az 1 saniye yakın kalır. Hareketli araç ya da patlamaya 6 m'den yakın kalabalık hücreleri işaretlenir, içindekiler de yakın olur; bunlara en çok 300 yer ayrılır ve oyuncunun payı o kadar azalır.
- Ragdoll, kg: kalça 8,4, karın 12,2, göğüs 12,0, baş 5,2, üst kol 2,0, ön kol 1,7, uyluk 10,6, baldır 4,3 (kol ve bacak çift). Küresel eklem: bel ve sırt 25/15 derece, boyun 40/40, kalça 60/20, omuz 80/45. Menteşe: diz 0-130, dirsek 0-140.
- Tetik: `darbe = 0,75 * darbe + hız farkı`, 3 m/s ve üstü. Adım başına en çok 25 NPC, kalanı sonraki adımlarda; sınır yalnızca NPC'den dönüşenler için. 7 m/s'den hızlı iniş ve sıkışma da tetikler. Son 1 saniye duran ve en az 2 saniyelik ragdoll kalkar.

## Test aracı

Gövde 4,4 x 1,8 x 0,9 m, 1.500 kg, ağırlık merkezi 0,5 m. Tekerlek yarıçapı 0,35 m, tekerlek başına 3 ışın. Yay 1,5 Hz, sönüm 0,4 ve 0,7, yol 0,25 m. Sürüş 6 kN, fren 12 kN, toplam sınır `1,0 * N`. Kuvvet adım başında bir kez hesaplanır. Altındaki cisme verilen tepki, o cismin ağırlığının en çok iki katıdır.

## Kayıtlar

- **Çarpışma, 64 bayt:** iki entity, yer (kare başlığındaki `f64` başlangıca göre `f32`), normal, normal impuls, yaklaşma hızı, kayma hızı ve yönü, iki malzeme, iki parça numarası, bayrak. Eşik: 0,5 m/s ve 0,05 J.
- **Sürtünme, 64 bayt:** temas anahtarı, iki entity, yer, normal kuvvet, sürtünme kuvveti, kayma hızı, ilerleme hızı, yön, malzemeler, süre. Eşik: 1 N ve 0,1 m/s kayma ya da 0,3 m/s ilerleme.
- Yönler 4 bayta sıkıştırılır, 64 bayt böyle tutar. Kayıtlar temas numarası sırasıyla yazılır. Taşınca enerjisi en düşük olanlar düşer. NPC durum değişimi (sendeledi, düştü, indi, kalktı) ayrı küçük dizidir.
- İstekler: kuvvet, noktaya impuls, hız verme, uyandırma 48 bayt (gövde, tür, sekiz `f32`). Taşıma 64 bayt ve ayrı listede, konumu `f64`. Sıra anahtarı kayıtta değil, ECS komutlarındaki gibi parça başındadır. Toplam en çok 16.384, aşılması `WIMBLE_CHECK`. Cisim eklemek istek değildir: entity'ye `BodyDesc` bileşeni verilir, köprü adım başında satır sırasıyla gövdeyi kurar. Yer yoksa entity gövdesiz kalır, sonraki adımda yeniden denenir. Entity'si ölen gövdeyi köprü adım başında gövde numarası sırasıyla siler.

## Test eşikleri

| Test | Eşik |
|---|---|
| Serbest düşüş, 2 saniye | Alt adımlı formülden en çok 1 mm |
| Sürtünme 0,5 | 25,5 derecede 10 saniyede 1 cm'den az, 35 derecede 2 saniyede 3,22 m ±%2 |
| Sarkaç, 1 m, 10 derece | Periyot 2,01 s ±%1, eklem açıklığı en çok 2 mm |
| Momentum, 200 cisim, 10 saniye | Toplamın 10 binde birinden az kayma |
| Dönen ince çubuk | Enerji 10 saniyede en çok %1 artar |
| 10 kutu ve 55'lik piramit, 30 saniye | Tepe yatayda en çok 1 cm kayar |
| 1.500 kg, dört adet 10 kg molozun üstünde | 2 cm'den az gömülme (hesapla yaklaşık 1 cm), 2 saniyede durulma |
| Durma aralığı, sabit zeminde tek cisim | Yüzeyler arası -2 mm ile +0,5 mm |
| Ragdoll | Çarpma anında eklem açıklığı en çok çarpma hızı x alt adım (10 m/s'de 4,2 cm, ölçülen 3,8), dururken 5 mm. Gövdenin altında kalan kol yükü dirsekten geçirir, ölçülen 3,6 mm; boşta duranlarda 0,4 mm |
| Duvardan geçme | 10-200 m/s, 10.000 atış, sıfır geçiş |
| Düz üçgenlerde sürtünmesiz kayma, 10 m/s | Dikey hız en çok 0,05 m/s, hız kaybı en çok %1 |
| Yeniden kullanma | Durulmuş kutu yığınında yüzeylerin %95'i |
| Uyku | Yığın 5 saniyede uyur, 600 adım sonra bitler aynı |
| Uyuyanın bedeli | 0 ve 20.000 uyuyan arasında çözücü farkı %5'ten az |
| Dünya boyu | 1.000 ve 1.000.000 sabit parça arasında (yükseklik haritasız) adım farkı %5'ten az |
| Uzaklık | 100 km'de aynı yığın, en çok 2 mm fark |
| NPC | 40 derece ve 30 cm çıkar, 50 derece ve 40 cm çıkmaz, duvara en çok 2 cm girer |
| Araba 10 m/s ile NPC'ye çarpınca | Araba %3-7 yavaşlar, NPC 4 adımda ragdoll olur |
| Eşitleme, 170 boş aşama, 7 worker | 0,05 ms'den az |
| Aynılık | 1, 2, 7, 32 worker, 600 adım, aynı özet |
| Bellek | Isınmadan sonra 300 adımda 0 heap, 0 commit |

Uymayan bir eşik önce yavaş ama basit bir yöntemle doğrulanır, sonra gerekçesiyle değişir. Testin kendisi de sınanır: sürtünme işareti ters, atlanan renk, eksik warm start, kaçan uyandırma gibi yaklaşık on bozuk sürüm yakalanmalı.

## Sahneler ve ölçüm

| Sahne | İçerik |
|---|---|
| S1 | 55 kutuluk 36 piramit (1.980), uyku kapalı |
| S2 | Dönen tamburda 2.000 karışık dışbükey gövde. Tambur, levhalardan kurulu tek kinematik cisim |
| S3 | Eğimli araziye düşen 160 ragdoll (1.920 parça). 4. adımda düz zeminle, 6. adımdan sonra araziyle |
| S4 | Arazide tek yığın 2.000 moloz, 8-20 köşe |
| S5 | 100.000 sabit şekil, 20.000 uyuyan, 10 hareketli. 5. adımda sabit şekiller olmadan; karo tablosu o adımda gelir |
| S6 | Hedef sahne, 960 adım: 1 km² arazi, 10.000 uyuyan, 1.000 NPC, 30 araç, 50 ragdoll. 300. adımda patlama 770 molozu uyandırır, 50 NPC'yi iki adımda ragdoll'a çevirir: 2.000 hareketli cisim |

- Her sahne 5 tur. Çalışmalar bit bit aynı olduğu için her adımın 5 turdaki ortancası alınır, sonra ortalama, en yavaş %1 ve en kötü adım yazılır. S6'da ilk 60 adım atılır, 61-299 sakin, 300-419 patlama, 420-960 durulma. Ortalama hedefi patlama evresine, en yavaş %1 (dokuzuncu en yavaş adım) ve en kötü adım 61-960 arasına uygulanır.
- NPC süresi: tarama, yürüyüş, yakın ve uzak seçimi (seçim 10. adımda gelir). Geri kalan her şey, NPC'lerin çözücüdeki gövdeleri ve köprünün yazması dahil, cisim süresidir.
- Her adımda aşama süreleri, hareketli cisim, temas, eklem, renk, düşen kayıt, tek çekirdekli işlerin süresi ve dokunulan bayt yazılır.
- Kapı ölçümü 9950X3D'nin 32 MB'lık grubunda, fiziksel çekirdek başına bir thread: 7 için `0x15550000`, 8 için `0x55550000`. Ek: 96 MB'lık grup ve iki gruba bölünmüş 4+3 (`0x00150055`). Hem ardışık hem saniyede 60 adımla.
- Konsol çevirisi: `2 ms * 0,68 * 0,641 * 3,5 / f`. `f` yük altında ölçülen GHz, 5,3 varsayımıyla 0,58 ms. `f` her sonuçla yazılır.
- Tek çekirdekte yapılan işlerin sınırı: sakin adımda 0,06 ms, patlamada 0,20 ms.
- Görüntüleyici bugün karede en çok 4 adım atıyor ve ara değer bilmiyor. Fizik sahnesi en çok 2 adım ister, `Scene` arayüzü ara değer oranını da alır.

**Chaos:** `bench/unreal` genişler, aynı ikili sahne dosyasını okur, S1-S4. Varsayılan ayar ve `p.Chaos.Solver.PartitionManager.Partitioning` açıkken, 4-24 konum yinelemesi. Bizde 2, 4, 6, 8 alt adım. Konumları okuyan ayrı bir hakem programı gömülmeyi, kaymayı, eklem hatasını ve titremeyi ölçer. Sınırlar: durulduktan sonra temasların %99'unda gömülme en çok 10 mm, hiçbirinde 30 mm'den çok değil; S1'de tepe kutusu 10 saniyede yatayda en çok 1 cm kayar; S3'te eklem açıklığının %99'u 5 mm, en büyüğü 30 mm (çarpma adımından sonraki iki adım sayılmaz, iki motorda da); son 2 saniyede hızların ortancası en çok 0,02 m/s. S2 hiç durulmadığı için yalnızca gömülmeye bakılır. Her motorun bu sınırlardan geçen en hızlı ayarı karşılaştırılır. Karar: dört sahnedeki hız oranlarının geometrik ortalaması en az 1,5, hiçbir sahnede 1'in altı yok. Chaos bir sahnede hiçbir ayarla geçemezse en kararlı ayarı alınır ve bu yazılır. Bütün ayarların süresi ve hatası yayımlanır.

## Bu sürümde olmayanlar

2. bölümde önerilecek: yuvarlanma direnci. Araçlar için gerekli.

Yuvarlanma direnci (yerine açısal sönüm), tetik bölgeleri (yerine örtüşme sorgusu), kaynak ve motorlu eklem, hareketli üçgen model, NPC'ler arası çözücü teması, gövde başına alt adım sayısı, uzun kayıt halkası (ses thread'iyle gelir), karo yükleyen thread. Uzak NPC'ye ışın çarpmaz, gerekirse kalabalık ızgarasına ayrıca sorulur.
