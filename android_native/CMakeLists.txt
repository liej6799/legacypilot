cmake_minimum_required(VERSION 3.22)
project(legacypilot_native_host LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(lp_core STATIC
    cpp/core/cl_loader.cpp
    cpp/core/cl_preprocess.cpp
    cpp/core/thneed_runner.cpp
)

target_include_directories(lp_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/cpp/core
)

target_compile_options(lp_core PRIVATE
    -O3
    -Wall
    -Wextra
    -Wno-unused-parameter
)

target_link_libraries(lp_core PUBLIC dl)

add_executable(test_core_parity
    tests/test_core_parity.cpp
)

target_link_libraries(test_core_parity PRIVATE lp_core)
