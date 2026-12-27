# Godot karşılaştırması

[asama-1.md](asama-1.md) dosyasındaki kalabalık sahnesinin aynısı Godot 4.8'de, görüntüsüz çalışır. Derleme, dışa aktarma ve çalıştırma akışı 27 Aralık 2026'da bu makinede küçük bir projeyle baştan sona denendi. Aşağıda "denendi" yazmayan Godot bilgileri kaynak kodundan ve belgelerinden.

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
- CPU süresi: ölçülen adımlar boyunca `QueryProcessCycleTime` farkı, çevrim hızına ve adım sayısına bölünür. Çevrim hızı her çalıştırmada bir kez, meşgul bir thread'de 1 ms'lik 200 pencerenin en yükseğiyle bulunur.
- Private bellek ajanlar oluşturulmadan hemen önce ve son ölçülen adımdan sonra okunur. Raporda taban ve ajan başına fark ayrı sütundur.
- İki program aynı çekirdek maskesi ve aynı thread sayısıyla başlatılır (Godot'da `threading/worker_pool/max_threads`). Her çalıştırmadan önce 1 saniyelik toplam CPU yükü ölçülüp sonuçla birlikte yazılır.

## Çıktı biçimi

Bütün sürümler aynı iki dosyayı yazar, özetleri tek bir betik çıkarır.

**Sonuç, JSON:**

| Alan | Anlamı |
|---|---|
| `variant` | `wimble`, `nodes_gd`, `nodes_cpp`, `manager_gd`, `servers_cpp` |
| `agents`, `threads` | İstenen ajan ve thread sayısı |
| `warmup_steps` | 60 |
| `steps_done` | Tamamlanan adım sayısı. 360'tan azsa süre sınırına takılmıştır. |
| `step_ns` | 61. adımdan başlayarak her adımın süresi, sırayla, nanosaniye |
| `serial_ns` | Yalnızca `servers_cpp`: aynı adımların tek thread'de çalışan kısmı |
| `cpu_cycles` | Ölçülen adımlar boyunca `QueryProcessCycleTime` farkı |
| `cycles_per_second` | Meşgul bir thread'de ölçülen çevrim hızı |
| `private_base_bytes`, `private_end_bytes` | Ajanlardan hemen önce ve son ölçülen adımdan sonra private bellek |
| `process_mask` | Sürecin çekirdek maskesi, `"0xFFFF"` biçiminde metin |
| `release_build` | Yayın derlemesi mi |

Ortanca, p99 ve en düşük değer programlarda hesaplanmaz, ham `step_ns` yazılır.

**Durum, ikili:** 60. adımdan sonra, ölçülen bölgenin dışında. Ajan sırasıyla 20 baytlık kayıtlar, little-endian: `f32 x, f32 z, f32 hedef_x, f32 hedef_z, u32 hedef_sayacı`.

**Çekirdek maskesi:** 1 ve 8 thread'de `0xFFFF` (birinci L3 grubu), 16 ve 32 thread'de `0xFFFFFFFF`. Tek thread'li sürümler `wimble`'ın 1 thread'iyle ve en hızlı haliyle karşılaştırılır.

## Geçerlilik

Her sürümün durum dosyası `wimble`'ınkiyle karşılaştırılır. Süre karşılaştırması yalnızca şu iki koşulda geçerlidir:

- Ajanların en çok %1'i x ya da z'de 1 mm'den fazla sapar.
- Her ajanın hedef sayacı aynı, hedef noktası 1 mm içinde aynı.

Doğru sürümlerde sapan ajan en çok %0,1, denenen en hafif hatada en az %5 çıktı. Ortalama hız, ortalama en yakın komşu uzaklığı ve toplam hedef sayısı yalnızca bilgi olarak yazılır.

## Godot tarafı

Araçlar `.tools/` altında (git'e girmez): `godot-4.8/Godot_v4.8-stable_win64_console.exe`, `godot-4.8-templates/windows_release_x86_64.exe`, `godot-cpp/` (10.0.1-stable). Editör `._sc_` dosyası sayesinde ayarlarını kendi klasörüne yazıyor.

- Yayın şablonu `--path`, `--script`, `--scene` ve `--main-pack` kabul etmez. Proje dışa aktarılır: `<editör> --headless --path <proje> --export-release <preset> <exe>`, sonra `<exe> --headless --fixed-fps 60 -- --variant=.. --agents=.. --threads=.. --out=<mutlak yol>`. Çıktı klasörü önceden oluşturulur.
- **İlk içe aktarma çöküyor (denendi):** `.godot` klasörü yokken `--import` ya da `--export-release` işini bitirir, sonra kapanırken 0xC0000005 ile düşer. İkinci `--import` 0 ile çıkar. Betik `--import`'u bir kez çıkış koduna bakmadan, bir kez de 0 bekleyerek çalıştırır, sonra dışa aktarır ve ondan da 0 bekler. Her adım 4-8 saniye.
- `export_presets.cfg` betikle yazılır, `custom_template/release` şablonun yolunu gösterir. Şablon AppData'ya kurulmaz. Denenen içerik:
  ```ini
  [preset.0]

  name="bench"
  platform="Windows Desktop"
  runnable=true
  export_filter="all_resources"
  include_filter=""
  exclude_filter=""
  export_path=""

  [preset.0.options]

  custom_template/release="C:/.../windows_release_x86_64.exe"
  debug/export_console_wrapper=0
  binary_format/embed_pck=false
  binary_format/architecture="x86_64"
  codesign/enable=false
  application/modify_resources=false
  ```
  Çıktı üç dosya: `.exe`, `.pck` ve eklentinin DLL'i.
- Betik `-GodotEditor`, `-GodotTemplate` ve `-GodotCppDir` alır, hiçbir şey indirmez. Her Godot süreci için `APPDATA` ve `LOCALAPPDATA` `build/` altında bir klasöre ayarlanır.
- Godot'nun Windows sürümü GUI programıdır, PowerShell 5.1 `&` ile çağırınca beklemez. `Start-Process -PassThru` ile başlatılır, zaman aşımıyla beklenir, çıkış kodu denetlenir. Eksik `--out` dosyası hatadır.
- `project.godot`: `debug/file_logging/enable_file_logging.pc=false`.
- Dışa aktarılan programda `get_tree().quit(7)` çıkış kodu 7 olarak geliyor, `OS.has_feature("template_release")` doğru, `OS.is_debug_build()` yanlış (denendi). Raporda bu ikisi denetlenir.
- C++ sınıfındaki `_physics_process` ezmesi, `set_physics_process` çağrılmadan her adımda çağrılıyor. Önceliği -1000 ve 1000 olan iki düğüm bütün ajanlardan önce ve sonra çalışıyor (10.000 ajanla denendi).
- `add_native_group_task`, 256 parça: `high_priority` ile 1,2 ms, düşük öncelikle 3,3 ms (denendi).
- **Thread sayısı (denendi):** Dışa aktarılan `.exe`'nin yanına konan `override.cfg` havuzun boyutunu değiştiriyor, yeniden dışa aktarmak gerekmiyor. İçeriği `[threading]` ve `worker_pool/max_threads=8` satırları. Aynı iş 1 thread'de 11,6 ms, 2'de 5,8, 4'te 3,0, 8'de 1,6, 32'de 0,6 ms sürdü. Bekleyen ana thread iş çalıştırmıyor: `N` thread'lik havuz, `wimble`'ın `N` worker'ıyla aynı sayıda çalışan demek.
- `.gdextension` dosyasında yapı etiketi olmayan tek girdi: `windows.x86_64 = <template_release dll>` (denendi). Yalnızca `windows.release.x86_64` yazılırsa editör eklentiyi bulamaz.
- `bench/godot/extension` ayrı bir CMake projesidir, kökteki `CMakeLists.txt` onu bilmez. `GODOT_CPP_DIR` zorunlu, `GODOTCPP_API_VERSION=4.8`, `GODOTCPP_TARGET=template_release`, `/O2 /arch:AVX2 /fp:precise`. godot-cpp hazır kütüphane yasağından ve `/WX`'ten muaf, başlıkları SYSTEM olarak eklenir.
- Denenen kurulum: `set(GODOTCPP_API_VERSION "4.8" CACHE STRING "" FORCE)`, aynı biçimde `GODOTCPP_TARGET`, `GODOTCPP_SYSTEM_HEADERS ON` ve `GODOTCPP_BUILD_PROFILE` (dosya yolu), sonra `add_subdirectory("${GODOT_CPP_DIR}" godot-cpp EXCLUDE_FROM_ALL)` ve `target_link_libraries(<hedef> PRIVATE godot::cpp)`. Kendi dosyamız bu biçimde `/W4 /WX` ile uyarısız derleniyor. godot-cpp'nin CMake dosyaları Python ister, bu makinede var.
- Yapı profili (`{"enabled_classes": ["Node3D", "RefCounted", "WorkerThreadPool", ...]}`) yalnızca gereken sınıfları derler: 70 dosya, 20 paralel işle 10 saniye. `OS` her zaman listede olmalı, godot-cpp'nin kendisi istiyor. Kullanılan her sınıfın başlığı açıkça include edilir (`godot_cpp/classes/ref_counted.hpp` gibi).
