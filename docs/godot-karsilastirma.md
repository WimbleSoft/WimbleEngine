# Godot karşılaştırması

[asama-1.md](asama-1.md) dosyasındaki kalabalık sahnesinin aynısı Godot 4.8'de, görüntüsüz çalışır. Godot bilgileri 4.8 kaynak kodundan ve belgelerinden, bu makinede henüz denenmedi.

## Sürümler

| Sürüm | Ne gösterir |
|---|---|
| `nodes_gd` | Ajan başına bir Node3D, GDScript. Alışılmış yol. |
| `nodes_cpp` | Ajan başına bir Node3D, C++ (GDExtension). Dil farkını ayırır. |
| `manager_gd` | Tek GDScript yöneticisi ve paketli diziler. |
| `servers_cpp` | C++, düz diziler ve Godot'nun WorkerThreadPool'u. Godot içinde varılabilecek en iyiye yakın. |
| `wimble` | ECS. |

- `nodes_*`: Bir yönetici düğüm, ajanlardan düşük `process_physics_priority` ile adımın başında bütün konumları paketli bir diziye kopyalar ve ızgarayı kurar. Her ajan 2-7. adımları kendi `_physics_process`'inde yapar, komşuları yalnızca bu kopyadan okur. Komşunun güncel konumunu okumak yanlış simülasyondur.
- 7. adım `nodes_*` sürümlerinde düğümün `transform`'una, diğerlerinde ajan başına 12 float'lık düz diziye yazılır.
- GDScript tamamen statik tipli. Yoğun döngüler paketli dizileri tipli yerel değişkenlerle kullanır. Ara hesaplar 64 bit olabilir, saklanan değerler float32. Rastgele sayı üretecinde her toplama ve çarpmadan sonra `& 0xFFFFFFFF`.
- `servers_cpp`: `add_native_group_task`, `high_priority = true`, bir öğe 256 ajanlık blok. Varsayılan düşük öncelik havuzun yalnızca %30'unu kullanır. 1 thread'de havuzsuz düz döngü. Seri kısmın süresi ayrıca yazılır. RenderingServer çağrısı yok.
- `servers_cpp` ve `wimble` 1, 8, 16 ve 32 thread'de ölçülür.

## Ölçüm

- Ajan sayıları: 1.000, 10.000, 50.000, 100.000.
- 60 adım ısınma, 61-360 arası ölçülür. Sınır, 1. adımdan başlayarak 60 saniye. 360'a ulaşılmazsa sonuç "kısmi, 61-N" diye yazılır ve yanına `wimble`'ın aynı adımlardaki ortancası konur. 30 ölçülen adımdan azsa birleşim atlanır ve raporda yazılır.
- Godot `--headless --fixed-fps 60`, `physics_ticks_per_second = 60`. `--fixed-fps` olmadan adımlar gerçek zamana yayılır ve soğuk önbellekle ölçülür.
- Adım süresi: en düşük `process_physics_priority`'li başlangıç düğümü ile en yüksek öncelikli bitiş düğümü arasındaki QPC farkı. `process_priority` fizik çağrılarını sıralamaz. Proje kendi adımlarını sayar, sonuncudan sonra çıkar.
- QPC, `QueryProcessCycleTime` ve private bellek, `wimble_bench` ile GDExtension'a derlenen aynı küçük C++ dosyasından gelir. GDScript sürümleri de onu kullanır.
- CPU süresi: ölçülen adımlar boyunca `QueryProcessCycleTime` farkı, çevrim hızına ve adım sayısına bölünür. Çevrim hızı her çalıştırmada bir kez, meşgul bir thread'de 20 ms'lik 10 pencerenin en yükseğiyle bulunur.
- Private bellek ajanlar oluşturulmadan hemen önce ve son ölçülen adımdan sonra okunur. Raporda taban ve ajan başına fark ayrı sütundur.
- İki program aynı çekirdek maskesi ve aynı thread sayısıyla başlatılır (Godot'da `threading/worker_pool/max_threads`). Her çalıştırmadan önce 1 saniyelik toplam CPU yükü ölçülüp sonuçla birlikte yazılır.

## Geçerlilik

60. adımdan sonra, ölçülen bölgenin dışında, her sürüm ajanların x, z, hedef x, hedef z ve hedef sayacını ikili dosyaya yazar (little-endian, ajan sırasıyla). `wimble` ile karşılaştırma yalnızca şu iki koşulda geçerlidir:

- Ajanların en çok %1'i x ya da z'de 1 mm'den fazla sapar.
- Her ajanın hedef sayacı aynı, hedef noktası 1 mm içinde aynı.

Doğru sürümlerde sapan ajan en çok %0,1, denenen en hafif hatada en az %5 çıktı. Ortalama hız, ortalama en yakın komşu uzaklığı ve toplam hedef sayısı yalnızca bilgi olarak yazılır.

## Godot tarafı

- Yayın şablonu `--path`, `--script`, `--scene` ve `--main-pack` kabul etmez. Proje dışa aktarılır: `<editör> --headless --path <proje> --export-release <preset> <exe>`, sonra `<exe> --headless --fixed-fps 60 -- --variant=.. --agents=.. --threads=.. --out=<mutlak yol>`. Çıktı klasörü önceden oluşturulur.
- `export_presets.cfg` betikle yazılır, `custom_template/release` şablonun yolunu gösterir. Şablon AppData'ya kurulmaz.
- Betik `-GodotEditor`, `-GodotTemplate` ve `-GodotCppDir` alır, hiçbir şey indirmez. Her Godot süreci için `APPDATA` ve `LOCALAPPDATA` `build/` altında bir klasöre ayarlanır.
- Godot'nun Windows sürümü GUI programıdır, PowerShell 5.1 `&` ile çağırınca beklemez. `Start-Process -PassThru` ile başlatılır, zaman aşımıyla beklenir, çıkış kodu denetlenir. Eksik `--out` dosyası hatadır.
- `project.godot`: `debug/file_logging/enable_file_logging.pc=false`.
- `.gdextension` dosyasında yapı etiketi olmayan tek girdi: `windows.x86_64 = <template_release dll>`. Yalnızca `windows.release.x86_64` yazılırsa editör eklentiyi bulamaz.
- `bench/godot/extension` ayrı bir CMake projesidir, kökteki `CMakeLists.txt` onu bilmez. `GODOT_CPP_DIR` zorunlu, `GODOTCPP_API_VERSION=4.8`, `GODOTCPP_TARGET=template_release`, `/O2 /arch:AVX2 /fp:precise`. godot-cpp hazır kütüphane yasağından ve `/WX`'ten muaf, başlıkları SYSTEM olarak eklenir.
