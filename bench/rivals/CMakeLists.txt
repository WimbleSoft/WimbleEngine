# The other engines' side of the physics comparison. Separate from the engine's build: none of them goes into the engine.
#   cmake -G Ninja -S bench/rivals -B build/rivals -DCMAKE_BUILD_TYPE=Release -DBOX3D_DIR=<Box3D repository>
#       -DPHYSX_DIR=<PhysX repository> -DPHYSX_LIB_DIR=<folder of its static .lib files>
# Leave out the one that is not wanted.
cmake_minimum_required(VERSION 3.25)
project(wimble_rivals C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY MultiThreaded)

get_filename_component(WIMBLE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
add_library(rounds STATIC rounds.cpp ${WIMBLE_ROOT}/bench/process_meter.cpp
    ${WIMBLE_ROOT}/samples/physics/scene_file.cpp ${WIMBLE_ROOT}/engine/wimble/core/file.cpp
    ${WIMBLE_ROOT}/engine/wimble/core/log.cpp ${WIMBLE_ROOT}/engine/wimble/core/assert.cpp
    ${WIMBLE_ROOT}/engine/wimble/core/platform_windows.cpp)
target_include_directories(rounds PUBLIC ${WIMBLE_ROOT}/engine ${WIMBLE_ROOT}/samples ${WIMBLE_ROOT}/bench)
target_compile_definitions(rounds PUBLIC NDEBUG _CRT_SECURE_NO_WARNINGS)
target_compile_options(rounds PUBLIC $<$<COMPILE_LANGUAGE:CXX>:/O2 /utf-8 /W4 /EHsc>)

if(PHYSX_DIR)
    add_executable(physx_bench physx_bench.cpp)
    target_include_directories(physx_bench SYSTEM PRIVATE ${PHYSX_DIR}/physx/include)
    target_compile_definitions(physx_bench PRIVATE PX_PHYSX_STATIC_LIB)
    target_link_libraries(physx_bench PRIVATE rounds)
    foreach(library PhysXExtensions PhysX PhysXPvdSDK PhysXCommon PhysXFoundation)
        target_link_libraries(physx_bench PRIVATE "${PHYSX_LIB_DIR}/${library}_static_64.lib")
    endforeach()
endif()

if(BOX3D_DIR)
    # Its own settings, without the checks it turns on for its developers. It picks AVX2 itself.
    foreach(extra VALIDATE SAMPLES UNIT_TESTS BENCHMARKS)
        set(BOX3D_${extra} OFF CACHE BOOL "" FORCE)
    endforeach()
    add_subdirectory(${BOX3D_DIR} box3d EXCLUDE_FROM_ALL)
    add_executable(box3d_bench box3d_bench.cpp)
    target_link_libraries(box3d_bench PRIVATE rounds box3d)
endif()
