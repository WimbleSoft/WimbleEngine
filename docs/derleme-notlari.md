# Derleme notları

Bu makinede 27 Aralık 2026'da küçük bir deneme projesiyle dört preset'te de denenmiş ayarlar. Derleyici çalıştıramayan işler buradan ilerler.

Araçlar: cl 19.52.37032 (MSVC 14.52.37025), CMake 4.3.1, Ninja 1.13.2, Windows SDK 10.0.26100, Windows PowerShell 5.1. CMake ve Ninja yalnızca Visual Studio ortamı yüklenince PATH'e girer.

## CMake

- `cmake_minimum_required(VERSION 3.28)`, tam bu sürüm. 4.0 yazılırsa `/RTC1` değişkenden çıkar ve aşağıdaki silme işe yaramaz.
- `CMAKE_CXX_STANDARD 20`, `CMAKE_CXX_STANDARD_REQUIRED ON`, `CMAKE_CXX_EXTENSIONS OFF`, `CMAKE_CXX_SCAN_FOR_MODULES OFF`.
- `project()` sonrasında varsayılan bayraklar temizlenir, yoksa D9025 uyarısı çıkar:
  - `string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")`
  - `string(REPLACE "/RTC1" "" CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG}")`
  - `CMAKE_EXE_LINKER_FLAGS_DEBUG` içinde `/INCREMENTAL` yerine `/INCREMENTAL:NO`. Yoksa asan bağlaması LNK4075 ve bağlayıcı `/WX` ile kırılır.
- Bütün hedeflere tek bir INTERFACE kütüphanesiyle: `/W4 /WX /permissive- /utf-8 /Zc:__cplusplus /Zc:preprocessor /EHs-c- /GR- /fp:precise /wd4324`, tanımlar `_HAS_EXCEPTIONS=0 _CRT_SECURE_NO_WARNINGS`.
- `CMAKE_MSVC_DEBUG_INFORMATION_FORMAT=ProgramDatabase` bütün preset'lerde. asan'da hata ayıklama bilgisi yoksa C5072 çıkar.
- `release` ve `stress`: `CMAKE_BUILD_TYPE=Release`. `RelWithDebInfo` kullanılmaz: CMake onda `/Ob1` verir, `inline` yazılmamış fonksiyonlar ve şablonlar satır içine alınmaz, ölçüm 10 kattan fazla yavaşlar.
- `release`: ek olarak `/GL /arch:AVX2`, bağlayıcıda `/LTCG`, statik kütüphanede `STATIC_LIBRARY_OPTIONS /LTCG`.
- Bağlayıcı: her preset'te `/DEBUG`; Debug dışında `/OPT:REF /OPT:ICF /INCREMENTAL:NO`.
- `asan`: `CMAKE_BUILD_TYPE=Debug` ve `/fsanitize=address`.
- Kaynaklar: `engine/`, `samples/` ve `tests/` için `GLOB_RECURSE ... CONFIGURE_DEPENDS`, `bench/*.cpp` için düz `GLOB ... CONFIGURE_DEPENDS` (`bench/godot` girmesin). Kaynağı henüz olmayan hedef atlanır, yoksa "No SOURCES given to target" hatası çıkar.
- Statik nesneyle kendini kaydeden testler, .cpp doğrudan programa derlenirse LTCG altında da çalışır. Statik kütüphaneye konursa bağlayıcı atar.
- Kökte `enable_testing()`. `testPresets` içinde `"execution": {"noTestsAction": "error"}`.
- Preset dosyası sürüm 6; `configurePresets`, `buildPresets`, `testPresets` aynı adlarla. Temel preset: generator `Ninja`, `binaryDir` `${sourceDir}/build/${presetName}`, `architecture` `{"value": "x64", "strategy": "external"}`, `CMAKE_CXX_COMPILER=cl`.

## build.ps1

- Visual Studio: `& "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`. `-requires` olmadan SQL Server Management Studio da listeleniyor.
- Ortam:
  ```powershell
  cmd /s /c "`"$bat`" -arch=x64 -host_arch=x64 -no_logo >nul 2>nul && set" |
      ForEach-Object { if ($_ -match '^([^=]+)=(.*)$') { Set-Item -LiteralPath "Env:$($Matches[1])" -Value $Matches[2] } }
  ```
- `VsDevCmd.bat` "vswhere.exe is not recognized" yazabilir, ortam yine de yüklenir.
- Yerel programlar `$ErrorActionPreference = 'Continue'` ile çağrılır, başarıya yalnızca `$LASTEXITCODE` ile karar verilir. PowerShell 5.1, `2>&1` altında stderr'e yazılan ilk satırı hataya çevirir; bir CMake uyarısı bile betiği durdurur.
- `cmake --build --preset` ve `ctest --preset` depo kökünden çalıştırılır (`Push-Location`).
- asan programları derleyici klasöründeki `clang_rt.asan_dynamic-x86_64.dll` dosyasını ister. Betik dışında başlatılırsa 0xC0000135 ile mesajsız kapanır.

## Kod

- Kapalı `WIMBLE_ASSERT(c, ...)`: `((void)sizeof((WIMBLE_CHECK(c, __VA_ARGS__), 0)))`. Hiçbir şey çalışmaz ama koşuldaki ve mesajdaki değişkenler kullanılmış sayılır. `((void)0)` ya da yalnızca koşulu alan bir biçim, kullanılmayan değişken uyarısıyla release derlemesini kırar.
- `/W4`'te sık düşülen uyarılar: daraltan dönüşüm (C4244, C4267), işaretli ve işaretsiz karşılaştırma (C4018), gölgelenen yerel ad (C4456), adsız struct (C4201), kullanılmayan parametre (C4100) ve static fonksiyon (C4505), koşulda atama (C4706).
- `platform_windows.cpp` kendi kütüphanelerini `#pragma comment(lib, "Synchronization.lib")` ile bağlar.
- 16 baytlık `std::atomic` MSVC'de kilitsiz değil. Kilitsiz olması gereken her atomik `static_assert(std::atomic<T>::is_always_lock_free)` ile denetlenir.
- `__SANITIZE_ADDRESS__`, `/fsanitize=address` ile kendiliğinden tanımlı. Zehirleme: `<sanitizer/asan_interface.h>`, `VirtualAlloc` belleğinde çalışıyor.
- `_CrtSetAllocHook` asan altında hiç çağrılmıyor.
- `cmd /c start /b /wait` çıkış kodunu yalnızca errorlevel'a yazar, cmd'nin kendisi 0 döner. Kod `& call exit %^errorlevel%` ile alınır.
- `abort()` debug CRT'de süreci kapatmayıp bekletir. Test ve benchmark `main()`'i ilk iş olarak `_set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT)` çağırır, `_DEBUG` altında `_CRT_WARN`, `_CRT_ERROR` ve `_CRT_ASSERT` raporlarını stderr'e yönlendirir.
- `_HAS_EXCEPTIONS=0` ile `<thread>`, `<execution>` (`std::for_each(par)` dahil), `<vector>`, `<map>`, `<mutex>`, `<random>`, `<fstream>`, `<format>` uyarısız derlenir.
- `/fp:precise` bu sürümde `a*b+c`'yi FMA'ya çevirmez.
- `__FUNCSIG__` içinde `struct` ve `__cdecl` geçer, derleyiciye özgüdür.
- `noexcept`, `/EHs-c-` ile uyarısız derlenir. Her yere yazmak gerekmez, `std::is_nothrow_*` ile denetlenen yerde yazılır.
- `GetProcessMemoryInfo` ek kütüphane istemez.

## Grafik (2. aşama)

- Vulkan SDK 1.4.370.0, `C:\VulkanSDK\1.4.370.0`. Yalnızca dosyalar kopyalandı: `VULKAN_SDK` değişkeni ve kayıt defteri girdisi yok. CMake önce `$ENV{VULKAN_SDK}`'ye, yoksa `C:/VulkanSDK/*` içindeki en yeni sürüme bakar.
- Doğrulama katmanı `<sdk>\Bin` içinde ve sistemde kayıtlı değil. Program, `vkCreateInstance`'tan önce kendi ortamında `VK_ADD_LAYER_PATH`'i bu klasöre ayarlar. DX12 debug layer (`d3d12SDKLayers.dll`) kurulu ve çalışıyor.
- Başka programların Vulkan katmanları da yükleniyor (Steam, Rockstar, NVIDIA, AMD). Doğrulama mesajı onlardan gelirse mesajda katman adı görünür.
- İki kart da (RTX 4080 SUPER, işlemcideki AMD Radeon) şunları destekliyor: feature level 12_0, shader model 6.8, kaynak bağlama tier 3, Enhanced Barriers, GPU upload heap, Vulkan 1.3 ve üstü.
- **dxc:** DXIL için Windows SDK'daki `$ENV{WindowsSdkVerBinPath}x64/dxc.exe` (`VsDevCmd` ayarlar, sonunda `\` var), çünkü imza için gereken `dxil.dll` onun yanında. SPIR-V için `<sdk>/Bin/dxc.exe`, denetim `<sdk>/Bin/spirv-val.exe --target-env vulkan1.3`.
  - DXIL: `-nologo -T vs_6_6 -E main -HV 2021 -WX -Wno-ignored-attributes -Fh <dosya> -Vn <ad>`. Son `-Wno` olmadan `[[vk::...]]` nitelikleri hata sayılıyor.
  - SPIR-V: `-nologo -spirv -fspv-target-env=vulkan1.3 -T vs_6_6 -E main -HV 2021 -WX -Fh <dosya> -Vn <ad>`. `spirv-val` ikili dosya ister, onun için ayrıca `-Fo`.
  - İkisi de `const unsigned char <ad>[] = {...};` yazar. Hizalama garantisi yok, Vulkan `pCode` için 4 bayt hizalı kopya gerekir. DXIL başlığının başında açıklama satırları var.
- Denenen ve iki derleyicide de geçen bağlama bildirimi:
  ```hlsl
  [[vk::push_constant]] ConstantBuffer<Push> push : register(b0);
  [[vk::binding(0, 0)]] ByteAddressBuffer g_buffers[] : register(t0, space1);
  [[vk::binding(1, 0)]] Texture2D<float4> g_textures[] : register(t0, space2);
  [[vk::binding(2, 0)]] SamplerState g_samplers[] : register(s0, space0);
  ```
- **ARM64:** `tools/build.ps1 -Preset arm64`, yalnızca derler. Çekirdek sayısını sınırlamak için önce `$env:CMAKE_BUILD_PARALLEL_LEVEL = 4`, 4 çekirdekle 27 saniye sürdü. Derleyici Build Tools'a `setup.exe modify --add Microsoft.VisualStudio.Component.VC.Tools.ARM64 --quiet --norestart --noUpdateInstaller` ile kuruldu.
- **Yeni derlenen program dosyası 2,5-3 dakika okunamıyor.** Çalıştırmak beklemiyor, ama dosyayı okumak isteyen herkes bekliyor. DX12 debug layer yüklenirken programın kendi dosyasını okuduğu için denetimli derlemeler ilk açılışta takılıyor, süreç o sırada kapatılamıyor ve sonraki link LNK1104 veriyor. Hemen çalıştırılan üç denemenin üçü takıldı, önce dosyanın okunduğu iki denemenin ikisi de takılmadı. Olası neden virüs taraması, kanıtlanmadı. `build.ps1 -Test` bu yüzden testlerden önce dosyaları bir kez okur. Elle derleyip hemen çalıştırıyorsan bekle.
- `.tools/ref/` (git'e girmez): `d3d12.h`, `d3d12sdklayers.h`, `dxgi*.h`, `vulkan_core.h`, `vulkan_win32.h` kopyaları. Yalnızca okumak için, derlemeye girmez. Glob göstermez, yolu doğrudan ver. İmza ve alan adından emin değilsen buradan bak.

## Makine

- L3 grubu 0: 96 MB, mantıksal çekirdek 0-15 (maske `0x0000FFFF`). L3 grubu 1: 32 MB, 16-31 (`0xFFFF0000`). SMT kardeşleri yan yana bitler: çekirdek k, bit 2k ve 2k+1.
- `SetThreadAffinityMask`, süreç maskesinin dışında kalan ve gerçekten var olan tek bir işlemci istense bile 0 döner (hata 87). Makinede hiç olmayan işlemcilerin bitlerini ise sessizce atar.
- `atomic_thread_fence(seq_cst)` yaklaşık 3,7 ns, `_mm_pause` yaklaşık 12 ns. `WakeByAddressSingle`, kimse uyumuyorsa 4 ns, uyuyan varsa çağırana 1-7 us.
- `GetProcessTimes` 15,6 ms adımlarla ilerliyor, kısa ölçümde kullanılmaz.
- Yeni derlenen bir program ilk çalıştırmada dakikalarca başlamayabilir (bir kez 7 dakika görüldü), büyük olasılıkla Kaspersky taramasından. Süreç hiç işlemci kullanmaz ve kapatılamaz, sonra kendiliğinden başlar. Aynı dosyanın sonraki çalıştırmaları gecikmez.
- Kaspersky yeni derlenen bir programı yanlışlıkla zararlı sayıp silebilir. Bir kez görüldü: incelemedeki bir deneme programı `VHO:Trojan.Win32.Agentb.gen` adıyla silindi, aynı kaynağın diğer üç derlemesine dokunulmadı. Belirtisi: derleme başarılı, ilk çalıştırma "Permission denied" veriyor, sonra dosya yok. Kaspersky ayarlarını Claude değiştirmez, bir klasörü hariç tutmaya Fatih karar verir.
- Masaüstünde boştaki arka plan yükü %5 ile %45 arasında değişiyor. Süreler yük yokken ve birkaç kez ölçülmeli.
- **`memcmp` ve AVX2 (MSVC 14.52, 28 Aralık):** Tamamı sıfır olan 16 baytlık bir sabitle karşılaştırma, `/O2 /arch:AVX2` altında hizalı okumaya (`vmovaps`) dönüşüyor ve hizasız adreste program çöküyor. Böyle karşılaştırmalar bayt döngüsüyle yazılır. `stress`'te görüldü; `release` o testte çökmedi.
