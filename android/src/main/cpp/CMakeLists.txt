cmake_minimum_required(VERSION 3.18.1)
project(sphere_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(SPHERE_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../../ios/sphere_360/Sources/sphere_core")

add_library(
    sphere_core
    SHARED
    "${SPHERE_CORE_DIR}/sphere_core.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/sphere_jni.cpp"
)

target_include_directories(
    sphere_core
    PRIVATE
    "${SPHERE_CORE_DIR}/include"
)

target_compile_options(
    sphere_core
    PRIVATE
    -O3
    -fvisibility=hidden
    -ffunction-sections
    -fdata-sections
    -Wall
    -Wextra
)

target_link_options(
    sphere_core
    PRIVATE
    -Wl,--gc-sections
)

find_library(log-lib log)
target_link_libraries(sphere_core ${log-lib})
