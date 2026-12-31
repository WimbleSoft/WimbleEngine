# 4.0 yazilmaz: /RTC1 degiskenden cikar ve asagidaki silme ise yaramaz.
cmake_minimum_required(VERSION 3.28)
project(WimbleEngine LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

# Varsayilanlar bizim bayraklarla catisiyor (D9025, LNK4075).
string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
string(REPLACE "/RTC1" "" CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG}")
string(REPLACE "/INCREMENTAL" "/INCREMENTAL:NO" CMAKE_EXE_LINKER_FLAGS_DEBUG "${CMAKE_EXE_LINKER_FLAGS_DEBUG}")

set(WIMBLE_PRESET "" CACHE STRING "debug, release, asan, stress, arm64")
if(NOT WIMBLE_PRESET MATCHES "^(debug|release|asan|stress|arm64)$")
    message(FATAL_ERROR "Use a preset: cmake --preset debug|release|asan|stress|arm64")
endif()
# arm64, release'in /arch:AVX2'siz esidir.
if(WIMBLE_PRESET MATCHES "^(release|arm64)$")
    set(WIMBLE_CHECKED OFF)
else()
    set(WIMBLE_CHECKED ON)
endif()

add_library(wimble_options INTERFACE)
# /fp:precise: ilk Clang preset'i -ffp-contract=off ister (clang-cl'de /clang:-ffp-contract=off), yoksa a * b + c
# birlestirilir ve kalabaligin durum ozeti MSVC'ninkinden ayrilir.
target_compile_options(wimble_options INTERFACE
    /W4 /WX /permissive- /utf-8 /Zc:__cplusplus /Zc:preprocessor /EHs-c- /GR- /fp:precise /wd4324)
target_compile_definitions(wimble_options INTERFACE _HAS_EXCEPTIONS=0 _CRT_SECURE_NO_WARNINGS)
target_link_options(wimble_options INTERFACE /WX /DEBUG)

if(NOT CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_link_options(wimble_options INTERFACE /OPT:REF /OPT:ICF /INCREMENTAL:NO)
endif()
if(WIMBLE_CHECKED)
    target_compile_definitions(wimble_options INTERFACE WIMBLE_ASSERTS)
else()
    target_compile_options(wimble_options INTERFACE /GL)
    target_link_options(wimble_options INTERFACE /LTCG)
endif()

if(NOT WIMBLE_PRESET STREQUAL "arm64")
    target_compile_options(wimble_options INTERFACE /arch:AVX2)
endif()
if(WIMBLE_PRESET STREQUAL "asan")
    target_compile_options(wimble_options INTERFACE /fsanitize=address)
elseif(WIMBLE_PRESET STREQUAL "stress")
    target_compile_definitions(wimble_options INTERFACE WIMBLE_STRESS)
endif()

# --- Vulkan SDK ve shader'lar ---

if(DEFINED ENV{VULKAN_SDK})
    file(TO_CMAKE_PATH "$ENV{VULKAN_SDK}" WIMBLE_VULKAN_SDK)
else()
    file(GLOB WIMBLE_VULKAN_CANDIDATES LIST_DIRECTORIES true "C:/VulkanSDK/*")
    list(SORT WIMBLE_VULKAN_CANDIDATES COMPARE NATURAL ORDER DESCENDING)
    set(WIMBLE_VULKAN_SDK "")
    foreach(candidate IN LISTS WIMBLE_VULKAN_CANDIDATES)
        if(EXISTS "${candidate}/Include/vulkan/vulkan_core.h")
            set(WIMBLE_VULKAN_SDK "${candidate}")
            break()
        endif()
    endforeach()
endif()
if(NOT EXISTS "${WIMBLE_VULKAN_SDK}/Include/vulkan/vulkan_core.h")
    message(FATAL_ERROR "Vulkan SDK not found (looked in '${WIMBLE_VULKAN_SDK}'). "
        "Set VULKAN_SDK or install it under C:/VulkanSDK.")
endif()

# DXIL imzasi icin gereken dxil.dll Windows SDK'daki dxc'nin yaninda, SPIR-V destegi ise Vulkan SDK'dakinde.
file(TO_CMAKE_PATH "$ENV{WindowsSdkVerBinPath}/x64/dxc.exe" WIMBLE_DXC_DXIL)
set(WIMBLE_DXC_SPIRV "${WIMBLE_VULKAN_SDK}/Bin/dxc.exe")
set(WIMBLE_SPIRV_VAL "${WIMBLE_VULKAN_SDK}/Bin/spirv-val.exe")
if(NOT EXISTS "${WIMBLE_DXC_DXIL}")
    message(FATAL_ERROR "Windows SDK dxc.exe not found at '${WIMBLE_DXC_DXIL}'. "
        "Build with tools/build.ps1 or from a Visual Studio developer prompt.")
endif()
foreach(tool IN ITEMS "${WIMBLE_DXC_SPIRV}" "${WIMBLE_SPIRV_VAL}")
    if(NOT EXISTS "${tool}")
        message(FATAL_ERROR "Vulkan SDK tool not found: ${tool}")
    endif()
endforeach()

file(GLOB WIMBLE_SHADERS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/shaders/*.hlsl")
file(GLOB WIMBLE_SHADER_INCLUDES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/shaders/*.hlsli")
set(WIMBLE_GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(MAKE_DIRECTORY "${WIMBLE_GENERATED_DIR}/shaders")
set(WIMBLE_SHADER_HEADERS "")
foreach(shader IN LISTS WIMBLE_SHADERS)
    get_filename_component(name "${shader}" NAME_WLE)
    if(NOT name MATCHES "^[a-z][a-z0-9_]*\\.(vs|ps)$")
        message(FATAL_ERROR "Shader file must be named <name>.vs.hlsl or <name>.ps.hlsl: ${shader}")
    endif()
    set(profile "${CMAKE_MATCH_1}_6_6")
    string(REPLACE "." "_" variable "${name}")
    set(output "${WIMBLE_GENERATED_DIR}/shaders/${name}")

    # -Wno-ignored-attributes: DXIL derlemesi [[vk::...]] niteliklerini tanimaz.
    add_custom_command(OUTPUT "${output}.dxil.h"
        COMMAND "${WIMBLE_DXC_DXIL}" -nologo -T ${profile} -E main -HV 2021 -WX -Wno-ignored-attributes
            -Fh "${output}.dxil.h" -Vn ${variable}_dxil "${shader}"
        DEPENDS "${shader}" ${WIMBLE_SHADER_INCLUDES} "${WIMBLE_DXC_DXIL}"
        COMMENT "DXIL ${name}"
        VERBATIM)
    add_custom_command(OUTPUT "${output}.spv.h" "${output}.spv"
        COMMAND "${WIMBLE_DXC_SPIRV}" -nologo -spirv -fspv-target-env=vulkan1.3 -T ${profile} -E main -HV 2021 -WX
            -Fo "${output}.spv" -Fh "${output}.spv.h" -Vn ${variable}_spv "${shader}"
        COMMAND "${WIMBLE_SPIRV_VAL}" --target-env vulkan1.3 "${output}.spv"
        DEPENDS "${shader}" ${WIMBLE_SHADER_INCLUDES} "${WIMBLE_DXC_SPIRV}" "${WIMBLE_SPIRV_VAL}"
        COMMENT "SPIR-V ${name}"
        VERBATIM)
    list(APPEND WIMBLE_SHADER_HEADERS "${output}.dxil.h" "${output}.spv.h")
endforeach()
add_custom_target(wimble_shaders DEPENDS ${WIMBLE_SHADER_HEADERS})

# --- Hedefler ---

file(GLOB_RECURSE WIMBLE_ENGINE_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/engine/*.cpp")
file(GLOB_RECURSE WIMBLE_SAMPLE_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/samples/*.cpp")
file(GLOB_RECURSE WIMBLE_TEST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tests/*.cpp")
file(GLOB WIMBLE_BENCH_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/bench/*.cpp")
file(GLOB WIMBLE_VIEWER_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/apps/viewer/*.cpp")

add_library(wimble STATIC ${WIMBLE_ENGINE_SOURCES})
target_include_directories(wimble PUBLIC engine "${WIMBLE_GENERATED_DIR}")
target_include_directories(wimble SYSTEM PRIVATE "${WIMBLE_VULKAN_SDK}/Include")
if(WIMBLE_CHECKED)
    target_compile_definitions(wimble PRIVATE "WIMBLE_VULKAN_LAYER_PATH=\"${WIMBLE_VULKAN_SDK}/Bin\"")
endif()
target_link_libraries(wimble PUBLIC wimble_options)
set(WIMBLE_LIBRARIES wimble)

if(WIMBLE_SAMPLE_SOURCES)
    add_library(wimble_samples STATIC ${WIMBLE_SAMPLE_SOURCES})
    target_include_directories(wimble_samples PUBLIC samples)
    target_link_libraries(wimble_samples PUBLIC wimble)
    list(APPEND WIMBLE_LIBRARIES wimble_samples)
endif()

if(NOT WIMBLE_CHECKED)
    set_target_properties(${WIMBLE_LIBRARIES} PROPERTIES STATIC_LIBRARY_OPTIONS /LTCG)
endif()

# Hakemin hesabi hem kendi programina hem testlere derlenir.
set(WIMBLE_JUDGE_SOURCES bench/physics_judge/convex.cpp bench/physics_judge/judge.cpp)

add_executable(wimble_tests ${WIMBLE_TEST_SOURCES} ${WIMBLE_JUDGE_SOURCES} tests/support/utf8.manifest)
target_include_directories(wimble_tests PRIVATE tests bench)
target_link_libraries(wimble_tests PRIVATE ${WIMBLE_LIBRARIES})

add_executable(wimble_bench ${WIMBLE_BENCH_SOURCES} tests/support/heap_counter.cpp tests/support/utf8.manifest)
target_include_directories(wimble_bench PRIVATE bench tests)
target_compile_definitions(wimble_bench PRIVATE "WIMBLE_PRESET_NAME=\"${WIMBLE_PRESET}\"")
target_link_libraries(wimble_bench PRIVATE ${WIMBLE_LIBRARIES})

add_executable(wimble_physics_judge bench/physics_judge/main.cpp ${WIMBLE_JUDGE_SOURCES} tests/support/utf8.manifest)
target_include_directories(wimble_physics_judge PRIVATE bench)
target_link_libraries(wimble_physics_judge PRIVATE ${WIMBLE_LIBRARIES})

set(WIMBLE_TARGETS ${WIMBLE_LIBRARIES} wimble_tests wimble_bench wimble_physics_judge)

if(WIMBLE_VIEWER_SOURCES)
    add_executable(wimble_viewer ${WIMBLE_VIEWER_SOURCES} tests/support/utf8.manifest)
    target_compile_definitions(wimble_viewer PRIVATE "WIMBLE_PRESET_NAME=\"${WIMBLE_PRESET}\"")
    target_link_libraries(wimble_viewer PRIVATE ${WIMBLE_LIBRARIES})
    list(APPEND WIMBLE_TARGETS wimble_viewer)
endif()

# Uretilen basliklar hicbir kaynak derlenmeden once hazir olmali.
foreach(target IN LISTS WIMBLE_TARGETS)
    add_dependencies(${target} wimble_shaders)
endforeach()

enable_testing()
add_test(NAME wimble_tests COMMAND wimble_tests)
# "gpu validation:" device_base.cpp'deki onek: aygit kapanirken gelen mesaji programin kendisi denetleyemez.
set_tests_properties(wimble_tests PROPERTIES TIMEOUT 900 FAIL_REGULAR_EXPRESSION "\\[FAIL\\];gpu validation:")
# Chaos karsilastirmasinin ayar secimi ve ozeti, Unreal gerekmez.
add_test(NAME wimble_unreal_report COMMAND powershell -NoProfile -ExecutionPolicy Bypass
    -File "${CMAKE_CURRENT_SOURCE_DIR}/bench/unreal/Test-PhysicsReport.ps1")

if(WIMBLE_VIEWER_SOURCES)
    set(WIMBLE_VIEWER_TEST "${CMAKE_COMMAND}" "-DVIEWER=$<TARGET_FILE:wimble_viewer>")
    set(WIMBLE_VIEWER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/tests/viewer/viewer_test.cmake")
    set(WIMBLE_VIEWER_OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/viewer_tests")
    foreach(api IN ITEMS dx12 vulkan)
        add_test(NAME wimble_viewer_${api} COMMAND ${WIMBLE_VIEWER_TEST} -DCASE=draw -DAPI=${api}
            "-DOUTPUT=${WIMBLE_VIEWER_OUTPUT}/${api}" -P "${WIMBLE_VIEWER_SCRIPT}")
    endforeach()
    add_test(NAME wimble_viewer_bad_arguments COMMAND ${WIMBLE_VIEWER_TEST} -DCASE=bad_arguments
        "-DOUTPUT=${WIMBLE_VIEWER_OUTPUT}/bad_arguments" -P "${WIMBLE_VIEWER_SCRIPT}")
    set_tests_properties(wimble_viewer_dx12 wimble_viewer_vulkan wimble_viewer_bad_arguments PROPERTIES
        TIMEOUT 300 FAIL_REGULAR_EXPRESSION "gpu validation:")
endif()
