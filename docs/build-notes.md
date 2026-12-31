# Build notes

Settings tried on this machine on 27 December 2026 with a small trial project in all four presets. Jobs that cannot run the compiler work from here.

Tools: cl 19.52.37032 (MSVC 14.52.37025), CMake 4.3.1, Ninja 1.13.2, Windows SDK 10.0.26100, Windows PowerShell 5.1. CMake and Ninja enter the PATH only when the Visual Studio environment is loaded.

## CMake

- `cmake_minimum_required(VERSION 3.28)`, exactly this version. If 4.0 is written, `/RTC1` leaves the variable and the removal below has no effect.
- `CMAKE_CXX_STANDARD 20`, `CMAKE_CXX_STANDARD_REQUIRED ON`, `CMAKE_CXX_EXTENSIONS OFF`, `CMAKE_CXX_SCAN_FOR_MODULES OFF`.
- After `project()` the default flags are cleaned, otherwise warning D9025 appears:
  - `string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")`
  - `string(REPLACE "/RTC1" "" CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG}")`
  - In `CMAKE_EXE_LINKER_FLAGS_DEBUG`, `/INCREMENTAL:NO` instead of `/INCREMENTAL`. Otherwise the asan link breaks with LNK4075 and the linker's `/WX`.
- To all targets through a single INTERFACE library: `/W4 /WX /permissive- /utf-8 /Zc:__cplusplus /Zc:preprocessor /EHs-c- /GR- /fp:precise /wd4324`, definitions `_HAS_EXCEPTIONS=0 _CRT_SECURE_NO_WARNINGS`.
- `CMAKE_MSVC_DEBUG_INFORMATION_FORMAT=ProgramDatabase` in all presets. In asan, C5072 appears if there is no debug information.
- `release` and `stress`: `CMAKE_BUILD_TYPE=Release`. `RelWithDebInfo` is not used: CMake gives it `/Ob1`, functions not marked `inline` and templates are not inlined, and the measurement gets more than 10 times slower.
- `release`: additionally `/GL /arch:AVX2`, `/LTCG` in the linker, `STATIC_LIBRARY_OPTIONS /LTCG` in the static library.
- Linker: `/DEBUG` in every preset; except in Debug, `/OPT:REF /OPT:ICF /INCREMENTAL:NO`.
- `asan`: `CMAKE_BUILD_TYPE=Debug` and `/fsanitize=address`.
- Sources: `GLOB_RECURSE ... CONFIGURE_DEPENDS` for `engine/`, `samples/` and `tests/`, plain `GLOB ... CONFIGURE_DEPENDS` for `bench/*.cpp` (so that `bench/godot` does not get in). A target with no sources yet is skipped, otherwise the "No SOURCES given to target" error appears.
- Tests that register themselves with a static object also work under LTCG if the .cpp is compiled directly into the program. If they are put in a static library the linker drops them.
- `enable_testing()` in the root. `"execution": {"noTestsAction": "error"}` inside `testPresets`.
- Preset file version 6; `configurePresets`, `buildPresets`, `testPresets` with the same names. Base preset: generator `Ninja`, `binaryDir` `${sourceDir}/build/${presetName}`, `architecture` `{"value": "x64", "strategy": "external"}`, `CMAKE_CXX_COMPILER=cl`.

## build.ps1

- Visual Studio: `& "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`. Without `-requires`, SQL Server Management Studio is listed too.
- Environment:
  ```powershell
  cmd /s /c "`"$bat`" -arch=x64 -host_arch=x64 -no_logo >nul 2>nul && set" |
      ForEach-Object { if ($_ -match '^([^=]+)=(.*)$') { Set-Item -LiteralPath "Env:$($Matches[1])" -Value $Matches[2] } }
  ```
- `VsDevCmd.bat` may print "vswhere.exe is not recognized", the environment is loaded anyway.
- Native programs are called with `$ErrorActionPreference = 'Continue'`, and success is decided only by `$LASTEXITCODE`. PowerShell 5.1 turns the first line written to stderr under `2>&1` into an error; even a CMake warning stops the script.
- `cmake --build --preset` and `ctest --preset` are run from the repository root (`Push-Location`).
- asan programs need the file `clang_rt.asan_dynamic-x86_64.dll` in the compiler folder. If started outside the script they close with 0xC0000135 and no message.

## Code

- Disabled `WIMBLE_ASSERT(c, ...)`: `((void)sizeof((WIMBLE_CHECK(c, __VA_ARGS__), 0)))`. Nothing runs, but the variables in the condition and the message count as used. `((void)0)` or a form that takes only the condition breaks the release build with an unused variable warning.
- Warnings often hit at `/W4`: narrowing conversion (C4244, C4267), signed and unsigned comparison (C4018), shadowed local name (C4456), unnamed struct (C4201), unused parameter (C4100) and static function (C4505), assignment in a condition (C4706).
- `platform_windows.cpp` links its own libraries with `#pragma comment(lib, "Synchronization.lib")`.
- A 16-byte `std::atomic` is not lock-free in MSVC. Every atomic that must be lock-free is checked with `static_assert(std::atomic<T>::is_always_lock_free)`.
- `__SANITIZE_ADDRESS__` is defined automatically with `/fsanitize=address`. Poisoning: `<sanitizer/asan_interface.h>`, works on `VirtualAlloc` memory.
- `_CrtSetAllocHook` is never called under asan.
- `cmd /c start /b /wait` writes the exit code only to errorlevel, cmd itself returns 0. The code is obtained with `& call exit %^errorlevel%`.
- In the debug CRT `abort()` does not close the process but keeps it waiting. The first thing the test and benchmark `main()` does is call `_set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT)`; under `_DEBUG` it redirects the `_CRT_WARN`, `_CRT_ERROR` and `_CRT_ASSERT` reports to stderr.
- With `_HAS_EXCEPTIONS=0`, `<thread>`, `<execution>` (including `std::for_each(par)`), `<vector>`, `<map>`, `<mutex>`, `<random>`, `<fstream>`, `<format>` compile without warnings.
- `/fp:precise` does not turn `a*b+c` into FMA in this version.
- `__FUNCSIG__` contains `struct` and `__cdecl`, it is compiler-specific.
- `noexcept` compiles without warnings with `/EHs-c-`. It does not need to be written everywhere, it is written where it is checked with `std::is_nothrow_*`.
- `GetProcessMemoryInfo` needs no extra library.

## Graphics (stage 2)

- Vulkan SDK 1.4.370.0, `C:\VulkanSDK\1.4.370.0`. Only the files were copied: there is no `VULKAN_SDK` variable and no registry entry. CMake looks first at `$ENV{VULKAN_SDK}`, and otherwise at the newest version in `C:/VulkanSDK/*`.
- The validation layer is in `<sdk>\Bin` and is not registered in the system. The program sets `VK_ADD_LAYER_PATH` to this folder in its own environment before `vkCreateInstance`. The DX12 debug layer (`d3d12SDKLayers.dll`) is installed and works.
- Vulkan layers of other programs are loaded too (Steam, Rockstar, NVIDIA, AMD). If a validation message comes from them, the layer name is visible in the message.
- Both cards (RTX 4080 SUPER, the AMD Radeon in the processor) support: feature level 12_0, shader model 6.8, resource binding tier 3, Enhanced Barriers, GPU upload heap, Vulkan 1.3 and above.
- **dxc:** For DXIL, `$ENV{WindowsSdkVerBinPath}x64/dxc.exe` in the Windows SDK (set by `VsDevCmd`, it has a `\` at the end), because the `dxil.dll` needed for signing is next to it. For SPIR-V `<sdk>/Bin/dxc.exe`, check with `<sdk>/Bin/spirv-val.exe --target-env vulkan1.3`.
  - DXIL: `-nologo -T vs_6_6 -E main -HV 2021 -WX -Wno-ignored-attributes -Fh <file> -Vn <name>`. Without the final `-Wno`, `[[vk::...]]` attributes count as errors.
  - SPIR-V: `-nologo -spirv -fspv-target-env=vulkan1.3 -T vs_6_6 -E main -HV 2021 -WX -Fh <file> -Vn <name>`. `spirv-val` wants a binary file, so for it also `-Fo`.
  - Both write `const unsigned char <name>[] = {...};`. There is no alignment guarantee, a 4-byte aligned copy is needed for Vulkan `pCode`. There are comment lines at the start of the DXIL header.
- The binding declaration that was tried and passes in both compilers:
  ```hlsl
  [[vk::push_constant]] ConstantBuffer<Push> push : register(b0);
  [[vk::binding(0, 0)]] ByteAddressBuffer g_buffers[] : register(t0, space1);
  [[vk::binding(1, 0)]] Texture2D<float4> g_textures[] : register(t0, space2);
  [[vk::binding(2, 0)]] SamplerState g_samplers[] : register(s0, space0);
  ```
- **ARM64:** `tools/build.ps1 -Preset arm64`, build only. To limit the number of cores, first `$env:CMAKE_BUILD_PARALLEL_LEVEL = 4`; it took 27 seconds with 4 cores. The compiler was installed into Build Tools with `setup.exe modify --add Microsoft.VisualStudio.Component.VC.Tools.ARM64 --quiet --norestart --noUpdateInstaller`.
- **A newly built program file cannot be read for 2.5-3 minutes.** Running it does not wait, but anyone who wants to read the file does. Because the DX12 debug layer reads the program's own file while loading, checked builds hang on first start, the process cannot be closed during that time, and the next link gives LNK1104. All three of three attempts that were run immediately hung; both of two attempts where the file was read first did not. The likely reason is a virus scan, not proven. `build.ps1 -Test` therefore reads the files once before the tests. If you build by hand and run immediately, wait.
- `.tools/ref/` (does not go into git): copies of `d3d12.h`, `d3d12sdklayers.h`, `dxgi*.h`, `vulkan_core.h`, `vulkan_win32.h`. Only for reading, not part of the build. Glob does not show them, give the path directly. If you are not sure of a signature or field name, look here.

## Machine

- L3 group 0: 96 MB, logical cores 0-15 (mask `0x0000FFFF`). L3 group 1: 32 MB, 16-31 (`0xFFFF0000`). SMT siblings are adjacent bits: core k, bits 2k and 2k+1.
- `SetThreadAffinityMask` returns 0 (error 87) even if only a single processor that is outside the process mask and really exists is requested. Bits of processors that do not exist on the machine at all are silently dropped.
- `atomic_thread_fence(seq_cst)` about 3.7 ns, `_mm_pause` about 12 ns. `WakeByAddressSingle` 4 ns if nobody is sleeping, 1-7 us for the caller if somebody is.
- `GetProcessTimes` advances in steps of 15.6 ms, it is not used in short measurements.
- A newly built program may not start for minutes on its first run (7 minutes seen once), most likely because of a Kaspersky scan. The process uses no processor time and cannot be closed, then starts by itself. Later runs of the same file are not delayed.
- Kaspersky may wrongly treat a newly built program as malicious and delete it. Seen once: a trial program in the review was deleted under the name `VHO:Trojan.Win32.Agentb.gen`, while the other three builds of the same source were not touched. The symptom: the build succeeds, the first run gives "Permission denied", then the file is gone. Claude does not change Kaspersky settings, Fatih decides on excluding a folder.
- The idle background load on the desktop varies between 5% and 45%. Times should be measured when there is no load, and several times.
- **`memcmp` and AVX2 (MSVC 14.52, 28 December):** Comparing with an all-zero 16-byte constant turns into an aligned read (`vmovaps`) under `/O2 /arch:AVX2`, and the program crashes at an unaligned address. Such comparisons are written with a byte loop. Seen in `stress`; `release` did not crash in that test.
