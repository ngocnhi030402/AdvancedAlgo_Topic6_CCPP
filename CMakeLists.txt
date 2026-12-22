cmake_minimum_required(VERSION 3.16)
project(AdvancedAlgo_Topic6_CCPP LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/W4 /permissive-)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Core shared library (grid + metrics + every algorithm). Add new source files here.
add_library(ccpp_core
    src/grid.cpp
    src/metrics.cpp
    src/stc.cpp
    src/stc_opt.cpp
    src/planners.cpp
)
target_include_directories(ccpp_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

# Unit tests
enable_testing()

add_executable(test_grid_metrics tests/test_grid_metrics.cpp)
target_link_libraries(test_grid_metrics PRIVATE ccpp_core)
add_test(NAME test_grid_metrics COMMAND test_grid_metrics)

add_executable(test_stc tests/test_stc.cpp)
target_link_libraries(test_stc PRIVATE ccpp_core)
add_test(NAME test_stc COMMAND test_stc)

# Unit tests of the benchmark. GoogleTest is downloaded the first time.
include(FetchContent)
FetchContent_Declare(googletest URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.zip
                     DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)
add_executable(test_benchmark tests/test_benchmark.cpp)
target_link_libraries(test_benchmark PRIVATE ccpp_core GTest::gtest_main)
add_test(NAME test_benchmark COMMAND test_benchmark)

# Standalone STC & STC-Opt benchmark runner (generates results/stc_benchmark.csv & ablation CSV)
add_executable(bench_stc experiments/bench_stc.cpp)
target_link_libraries(bench_stc PRIVATE ccpp_core)
