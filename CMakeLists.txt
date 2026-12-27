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

set(WIMBLE_PRESET "" CACHE STRING "debug, release, asan, stress")
if(NOT WIMBLE_PRESET MATCHES "^(debug|release|asan|stress)$")
    message(FATAL_ERROR "Use a preset: cmake --preset debug|release|asan|stress")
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
if(NOT WIMBLE_PRESET STREQUAL "release")
    target_compile_definitions(wimble_options INTERFACE WIMBLE_ASSERTS)
endif()

if(WIMBLE_PRESET STREQUAL "release")
    target_compile_options(wimble_options INTERFACE /GL /arch:AVX2)
    target_link_options(wimble_options INTERFACE /LTCG)
elseif(WIMBLE_PRESET STREQUAL "asan")
    target_compile_options(wimble_options INTERFACE /fsanitize=address)
elseif(WIMBLE_PRESET STREQUAL "stress")
    target_compile_definitions(wimble_options INTERFACE WIMBLE_STRESS)
endif()

file(GLOB_RECURSE WIMBLE_ENGINE_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/engine/*.cpp")
file(GLOB_RECURSE WIMBLE_SAMPLE_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/samples/*.cpp")
file(GLOB_RECURSE WIMBLE_TEST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tests/*.cpp")
file(GLOB WIMBLE_BENCH_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/bench/*.cpp")

add_library(wimble STATIC ${WIMBLE_ENGINE_SOURCES})
target_include_directories(wimble PUBLIC engine)
target_link_libraries(wimble PUBLIC wimble_options)
set(WIMBLE_LIBRARIES wimble)

if(WIMBLE_SAMPLE_SOURCES)
    add_library(wimble_samples STATIC ${WIMBLE_SAMPLE_SOURCES})
    target_include_directories(wimble_samples PUBLIC samples)
    target_link_libraries(wimble_samples PUBLIC wimble)
    list(APPEND WIMBLE_LIBRARIES wimble_samples)
endif()

if(WIMBLE_PRESET STREQUAL "release")
    set_target_properties(${WIMBLE_LIBRARIES} PROPERTIES STATIC_LIBRARY_OPTIONS /LTCG)
endif()

add_executable(wimble_tests ${WIMBLE_TEST_SOURCES} tests/support/utf8.manifest)
target_include_directories(wimble_tests PRIVATE tests)
target_link_libraries(wimble_tests PRIVATE ${WIMBLE_LIBRARIES})

add_executable(wimble_bench ${WIMBLE_BENCH_SOURCES} tests/support/heap_counter.cpp tests/support/utf8.manifest)
target_include_directories(wimble_bench PRIVATE bench tests)
target_compile_definitions(wimble_bench PRIVATE "WIMBLE_PRESET_NAME=\"${WIMBLE_PRESET}\"")
target_link_libraries(wimble_bench PRIVATE ${WIMBLE_LIBRARIES})

enable_testing()
add_test(NAME wimble_tests COMMAND wimble_tests)
set_tests_properties(wimble_tests PROPERTIES TIMEOUT 900 FAIL_REGULAR_EXPRESSION "\\[FAIL\\]")
