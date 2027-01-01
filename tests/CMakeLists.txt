cmake_minimum_required(VERSION 3.22.1)
project(xrm110_native_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

enable_testing()  # without this CTest finds no tests and still exits 0
include(FetchContent)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.15.2
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(googletest)

set(XRM_CPP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../app/src/main/cpp)

add_executable(xrm110_physics_tests
    engine_sim_test.cpp
    ${XRM_CPP_DIR}/engine_sim.cpp
    ${XRM_CPP_DIR}/audio_synth.cpp
)
target_include_directories(xrm110_physics_tests PRIVATE ${XRM_CPP_DIR})
target_compile_options(xrm110_physics_tests PRIVATE -O2 -Wall -Wextra -Wno-unused-function)
target_link_libraries(xrm110_physics_tests PRIVATE GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(xrm110_physics_tests DISCOVERY_TIMEOUT 60)
