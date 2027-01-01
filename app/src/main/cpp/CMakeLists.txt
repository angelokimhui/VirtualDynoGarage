cmake_minimum_required(VERSION 3.22.1)
project(xrm110_native LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# -----------------------------------------------------------------------------
# Oboe — fetched and pinned so the repo builds with no manual submodule step.
# -----------------------------------------------------------------------------
include(FetchContent)
set(OBOE_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(OBOE_BUILD_SAMPLES OFF CACHE BOOL "" FORCE)
set(OBOE_BUILD_DOCS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    oboe
    GIT_REPOSITORY https://github.com/google/oboe.git
    GIT_TAG 1.9.0
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(oboe)

add_library(xrm110 SHARED
    engine_sim.cpp
    audio_synth.cpp
    audio_engine.cpp
    jni_bridge.cpp
)

target_include_directories(xrm110 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(xrm110 PRIVATE
    -O3
    -Wall
    -Wextra
    -Wno-unused-function
    -fno-math-errno
    -fno-trapping-math
)
target_link_libraries(xrm110 PRIVATE oboe::oboe android log)
