cmake_minimum_required(VERSION 3.18.1)
project(sphere_core LANGUAGES CXX)

# Built by hook/build.dart for every platform. There is no Gradle, SwiftPM or
# CocoaPods build of these sources.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(sphere_core SHARED
    sphere_core.cpp
    sphere_image.cpp
    sphere_stitch.cpp
)
target_include_directories(sphere_core PUBLIC include)
target_include_directories(sphere_core SYSTEM PRIVATE third_party)
# Only functions marked SPHERE_API are visible to dart:ffi.
target_compile_options(sphere_core PRIVATE
    -O3 -fvisibility=hidden -ffunction-sections -fdata-sections -Wall -Wextra)

if(ANDROID)
    # Google Play requires 16 KB pages; NDKs before r28 default to 4 KB.
    # --exclude-libs keeps the static libc++ from being exported.
    target_link_options(sphere_core PRIVATE
        -Wl,--gc-sections -Wl,--exclude-libs,ALL -Wl,-z,max-page-size=16384)
elseif(APPLE)
    target_link_options(sphere_core PRIVATE -Wl,-dead_strip)
endif()

install(TARGETS sphere_core
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib)

option(SPHERE_CORE_TESTS "Build the C++ tests" OFF)
if(SPHERE_CORE_TESTS)
    enable_testing()
    foreach(name sphere_core_test sphere_stitch_test)
        # The sources are compiled in so that tests can reach hidden symbols.
        add_executable(${name} test/${name}.cpp
            sphere_core.cpp sphere_image.cpp sphere_stitch.cpp)
        target_include_directories(${name} PRIVATE include .)
        target_include_directories(${name} SYSTEM PRIVATE third_party)
        target_compile_options(${name} PRIVATE -O2 -UNDEBUG -Wall -Wextra)
        add_test(NAME ${name} COMMAND ${name})
    endforeach()
endif()
