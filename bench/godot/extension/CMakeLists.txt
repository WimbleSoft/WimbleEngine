cmake_minimum_required(VERSION 3.28)
project(crowd_bench LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

if(NOT GODOT_CPP_DIR)
    message(FATAL_ERROR "Pass -DGODOT_CPP_DIR=<path to godot-cpp>")
endif()

set(GODOTCPP_API_VERSION "4.8" CACHE STRING "" FORCE)
set(GODOTCPP_TARGET "template_release" CACHE STRING "" FORCE)
set(GODOTCPP_SYSTEM_HEADERS ON CACHE BOOL "" FORCE)
set(GODOTCPP_BUILD_PROFILE "${CMAKE_CURRENT_SOURCE_DIR}/build_profile.json" CACHE PATH "" FORCE)
add_subdirectory("${GODOT_CPP_DIR}" godot-cpp EXCLUDE_FROM_ALL)

set(WIMBLE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")

add_library(crowd_bench SHARED
    crowd_meter.cpp
    crowd_model.cpp
    crowd_nodes.cpp
    crowd_servers.cpp
    process_mask.cpp
    register_types.cpp
    state_file.cpp
    "${WIMBLE_ROOT}/bench/process_meter.cpp")
target_include_directories(crowd_bench PRIVATE
    "${WIMBLE_ROOT}/bench"
    "${WIMBLE_ROOT}/engine"
    "${WIMBLE_ROOT}/samples")
target_compile_options(crowd_bench PRIVATE /O2 /arch:AVX2 /fp:precise /W4 /WX)
target_link_libraries(crowd_bench PRIVATE godot::cpp)
