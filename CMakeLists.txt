cmake_minimum_required(VERSION 3.16)
project(AdvancedAlgo_Topic6_CCPP LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT MSVC)
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ---- Library: grid, metrics and every algorithm. Add new source files here.
add_library(ccpp_core
    src/grid.cpp
    src/metrics.cpp
    src/stc.cpp
    src/stc_opt.cpp
    src/wavefront.cpp
    src/ba_star.cpp
    src/planners.cpp
    src/mapgen.cpp
    src/exact.cpp
)
target_include_directories(ccpp_core PUBLIC include)

# ---- Programs
add_executable(demo experiments/make_demo.cpp)                  # one algorithm on one map
add_executable(run_experiments experiments/run_experiments.cpp) # the benchmark of all algorithms
add_executable(bench_stc experiments/bench_stc.cpp)             # the experiments of STC
add_executable(bench_wavefront experiments/bench_wavefront.cpp) # the experiments of Wavefront
add_executable(bench_ba_star experiments/bench_ba_star.cpp)     # the experiments of BA*
add_executable(ba_star_demo_paths experiments/ba_star_demo_paths.cpp) # the paths animated by scripts/animate_ba_star.py
target_link_libraries(demo PRIVATE ccpp_core)
target_link_libraries(run_experiments PRIVATE ccpp_core)
target_link_libraries(bench_stc PRIVATE ccpp_core)
find_package(Threads REQUIRED)
target_link_libraries(bench_wavefront PRIVATE ccpp_core Threads::Threads)
target_link_libraries(bench_ba_star PRIVATE ccpp_core)
target_link_libraries(ba_star_demo_paths PRIVATE ccpp_core)

# ---- Tests: tests/NAME.cpp for every NAME. GoogleTest is downloaded the first time.
include(FetchContent)
FetchContent_Declare(googletest URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.zip
                     DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE) # needed by Visual Studio only
FetchContent_MakeAvailable(googletest)

enable_testing()
foreach(name test_grid_metrics test_stc test_wavefront test_ba_star test_contract test_benchmark)
    add_executable(${name} tests/${name}.cpp)
    target_link_libraries(${name} PRIVATE ccpp_core GTest::gtest_main)
    add_test(NAME ${name} COMMAND ${name})
endforeach()
target_compile_definitions(test_contract PRIVATE CCPP_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/maps")

# ---- The computer and the compiler, written next to the benchmark results
cmake_host_system_information(RESULT CPU QUERY PROCESSOR_DESCRIPTION)
if(WIN32 AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.24) # there the description has no model name
    cmake_host_system_information(RESULT CPU QUERY WINDOWS_REGISTRY
        "HKLM/HARDWARE/DESCRIPTION/System/CentralProcessor/0" VALUE ProcessorNameString)
endif()
string(STRIP "${CPU}" CPU)
cmake_host_system_information(RESULT RAM_MB QUERY TOTAL_PHYSICAL_MEMORY)
target_compile_definitions(run_experiments PRIVATE CCPP_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
foreach(name run_experiments bench_ba_star)
    target_compile_definitions(${name} PRIVATE
        CCPP_MACHINE="${CPU}, ${RAM_MB} MB RAM, ${CMAKE_SYSTEM}, ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}, ${CMAKE_BUILD_TYPE} build")
endforeach()
