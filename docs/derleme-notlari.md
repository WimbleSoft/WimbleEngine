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

## Makine

- L3 grubu 0: 96 MB, mantıksal çekirdek 0-15 (maske `0x0000FFFF`). L3 grubu 1: 32 MB, 16-31 (`0xFFFF0000`). SMT kardeşleri yan yana bitler: çekirdek k, bit 2k ve 2k+1.
- `SetThreadAffinityMask`, süreç maskesinin dışında kalan ve gerçekten var olan tek bir işlemci istense bile 0 döner (hata 87). Makinede hiç olmayan işlemcilerin bitlerini ise sessizce atar.
- `atomic_thread_fence(seq_cst)` yaklaşık 3,7 ns, `_mm_pause` yaklaşık 12 ns. `WakeByAddressSingle`, kimse uyumuyorsa 4 ns, uyuyan varsa çağırana 1-7 us.
- `GetProcessTimes` 15,6 ms adımlarla ilerliyor, kısa ölçümde kullanılmaz.
- Yeni derlenen bir program ilk çalıştırmada dakikalarca başlamayabilir (bir kez 7 dakika görüldü), büyük olasılıkla Kaspersky taramasından. Süreç hiç işlemci kullanmaz ve kapatılamaz, sonra kendiliğinden başlar. Aynı dosyanın sonraki çalıştırmaları gecikmez.
- Kaspersky yeni derlenen bir programı yanlışlıkla zararlı sayıp silebilir. Bir kez görüldü: incelemedeki bir deneme programı `VHO:Trojan.Win32.Agentb.gen` adıyla silindi, aynı kaynağın diğer üç derlemesine dokunulmadı. Belirtisi: derleme başarılı, ilk çalıştırma "Permission denied" veriyor, sonra dosya yok. Kaspersky ayarlarını Claude değiştirmez, bir klasörü hariç tutmaya Fatih karar verir.
- Masaüstünde boştaki arka plan yükü %5 ile %45 arasında değişiyor. Süreler yük yokken ve birkaç kez ölçülmeli.
