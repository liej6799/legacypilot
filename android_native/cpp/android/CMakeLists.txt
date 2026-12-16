cmake_minimum_required(VERSION 3.22.1)
project(legacypilot_native LANGUAGES CXX)

# Latest finalized C++ standard fully supported by Android NDK 28 (Clang 19)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(legacypilot_native SHARED
    ../core/cl_loader.cpp
    ../core/cl_preprocess.cpp
    ../core/thneed_runner.cpp
    camera_ndk.cpp
    sensor_ndk.cpp
    gl_renderer.cpp
    ui_canvas.cpp
    stock_ui.cpp
    pipeline.cpp
    jni_bridge.cpp
)

target_include_directories(legacypilot_native PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../core
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(legacypilot_native PRIVATE
    -O3
    -ffast-math
    -fno-math-errno
    -fvisibility=hidden
    -Wall
    -Wextra
    -Wno-unused-parameter
)

target_link_options(legacypilot_native PRIVATE
    -Wl,--gc-sections
)

find_library(LOG_LIB log)
find_library(ANDROID_LIB android)
find_library(EGL_LIB EGL)
find_library(GLES3_LIB GLESv3)
find_library(CAMERA2NDK_LIB camera2ndk)
find_library(MEDIANDK_LIB mediandk)
find_library(JNIGRAPHICS_LIB jnigraphics)
find_library(DL_LIB dl)

target_link_libraries(legacypilot_native PRIVATE
    ${LOG_LIB}
    ${ANDROID_LIB}
    ${EGL_LIB}
    ${GLES3_LIB}
    ${CAMERA2NDK_LIB}
    ${MEDIANDK_LIB}
    ${JNIGRAPHICS_LIB}
    ${DL_LIB}
)
