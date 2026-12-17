cmake_minimum_required(VERSION 3.22.1)
project(legacypilot_native LANGUAGES C CXX)

# Latest finalized C++ standard fully supported by Android NDK 28 (Clang 19)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
set(GEN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../generated")
set(ACADOS_INC "${REPO_ROOT}/third_party/acados/include")
set(ACADOS_ARM64_LIB "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/acados_arm64/lib")
add_subdirectory(../cereal cereal)

# Create isolated Eigen3 include directory (never expose host /usr/include to NDK!)
set(EIGEN_INC_DIR "${CMAKE_CURRENT_BINARY_DIR}/eigen_inc")
file(MAKE_DIRECTORY "${EIGEN_INC_DIR}")
if(NOT EXISTS "${EIGEN_INC_DIR}/eigen3")
    file(CREATE_LINK "/usr/include/eigen3" "${EIGEN_INC_DIR}/eigen3" SYMBOLIC)
endif()

# Exact stock ACADOS generated C solvers (LateralMpc N=32 + LongitudinalMpc N=12)
set(ACADOS_SOLVER_SRCS
    ${GEN_DIR}/lat_mpc/acados_solver_lat.c
    ${GEN_DIR}/lat_mpc/lat_model/lat_expl_ode_fun.c
    ${GEN_DIR}/lat_mpc/lat_model/lat_expl_vde_forw.c
    ${GEN_DIR}/lat_mpc/lat_cost/lat_cost_y_fun.c
    ${GEN_DIR}/lat_mpc/lat_cost/lat_cost_y_fun_jac_ut_xt.c
    ${GEN_DIR}/lat_mpc/lat_cost/lat_cost_y_hess.c
    ${GEN_DIR}/lat_mpc/lat_cost/lat_cost_y_0_fun.c
    ${GEN_DIR}/lat_mpc/lat_cost/lat_cost_y_0_fun_jac_ut_xt.c
    ${GEN_DIR}/lat_mpc/lat_cost/lat_cost_y_0_hess.c
    ${GEN_DIR}/lat_mpc/lat_cost/lat_cost_y_e_fun.c
    ${GEN_DIR}/lat_mpc/lat_cost/lat_cost_y_e_fun_jac_ut_xt.c
    ${GEN_DIR}/lat_mpc/lat_cost/lat_cost_y_e_hess.c
    ${GEN_DIR}/long_mpc/acados_solver_long.c
    ${GEN_DIR}/long_mpc/long_model/long_expl_ode_fun.c
    ${GEN_DIR}/long_mpc/long_model/long_expl_vde_forw.c
    ${GEN_DIR}/long_mpc/long_cost/long_cost_y_fun.c
    ${GEN_DIR}/long_mpc/long_cost/long_cost_y_fun_jac_ut_xt.c
    ${GEN_DIR}/long_mpc/long_cost/long_cost_y_hess.c
    ${GEN_DIR}/long_mpc/long_cost/long_cost_y_0_fun.c
    ${GEN_DIR}/long_mpc/long_cost/long_cost_y_0_fun_jac_ut_xt.c
    ${GEN_DIR}/long_mpc/long_cost/long_cost_y_0_hess.c
    ${GEN_DIR}/long_mpc/long_cost/long_cost_y_e_fun.c
    ${GEN_DIR}/long_mpc/long_cost/long_cost_y_e_fun_jac_ut_xt.c
    ${GEN_DIR}/long_mpc/long_cost/long_cost_y_e_hess.c
    ${GEN_DIR}/long_mpc/long_constraints/long_constr_h_fun.c
    ${GEN_DIR}/long_mpc/long_constraints/long_constr_h_fun_jac_uxt_zt.c
)

# Exact stock Rednose C++/Eigen EKFs (LiveKalman 22-state + CarKalman 9-state)
set(REDNOSE_EKF_SRCS
    ${REPO_ROOT}/rednose_repo/rednose/helpers/ekf_sym.cc
    ${REPO_ROOT}/rednose_repo/rednose/helpers/common_ekf.cc
    ${REPO_ROOT}/common/transformations/coordinates.cc
    ${REPO_ROOT}/common/transformations/orientation.cc
    ${GEN_DIR}/rednose/car.cpp
    ${GEN_DIR}/rednose/live.cpp
)

# Compile numerical solver libraries with strict IEEE-754 (-fno-fast-math) for NaN/Inf safety
add_library(lp_solvers STATIC
    ${ACADOS_SOLVER_SRCS}
    ${REDNOSE_EKF_SRCS}
)
target_include_directories(lp_solvers PUBLIC
    ${ACADOS_INC}
    ${ACADOS_INC}/acados
    ${ACADOS_INC}/blasfeo/include
    ${ACADOS_INC}/hpipm/include
    ${GEN_DIR}/lat_mpc
    ${GEN_DIR}/long_mpc
    ${GEN_DIR}/rednose
    ${REPO_ROOT}
    ${REPO_ROOT}/rednose_repo
    ${REPO_ROOT}/rednose_repo/rednose
    ${EIGEN_INC_DIR}
)
target_compile_options(lp_solvers PRIVATE -O3 -fPIC -Wno-unused -Wno-sign-compare)

include(FetchContent)
FetchContent_Declare(lp_onnxruntime
    URL https://repo.maven.apache.org/maven2/com/microsoft/onnxruntime/onnxruntime-android/1.23.2/onnxruntime-android-1.23.2.aar
    URL_HASH SHA256=82048d1f462218adae4ba76477089ab0ba76093d84f733540066db1a8ba6b827
)
FetchContent_MakeAvailable(lp_onnxruntime)
add_library(lp_onnxruntime SHARED IMPORTED)
set_target_properties(lp_onnxruntime PROPERTIES
    IMPORTED_LOCATION "${lp_onnxruntime_SOURCE_DIR}/jni/${ANDROID_ABI}/libonnxruntime.so"
    INTERFACE_INCLUDE_DIRECTORIES "${lp_onnxruntime_SOURCE_DIR}/headers"
)

add_library(legacypilot_native SHARED
    ../core/cl_loader.cpp
    ../core/cl_preprocess.cpp
    ../core/thneed_runner.cpp
    ../core/logger_service.cpp
    ../core/logmessage_service.cpp
    ${REPO_ROOT}/third_party/json11/json11.cpp
    camera_ndk.cpp
    driver_monitoring_model.cpp
    sensor_ndk.cpp
    logcat_service.cpp
    native_log_capture.cpp
    road_encoder.cpp
    sound_ndk.cpp
    gl_renderer.cpp
    ui_canvas.cpp
    stock_ui.cpp
    pipeline.cpp
    jni_bridge.cpp
)

target_compile_definitions(legacypilot_native PRIVATE LP_USE_ACADOS_MPC=1)

target_include_directories(legacypilot_native PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../core
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${REPO_ROOT}/third_party/json11
    ${EIGEN_INC_DIR}
)

target_compile_options(legacypilot_native PRIVATE
    -O3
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
find_library(AAUDIO_LIB aaudio)
find_library(DL_LIB dl)

target_link_libraries(legacypilot_native PRIVATE
    -Wl,--whole-archive
    lp_solvers
    -Wl,--no-whole-archive
    ${ACADOS_ARM64_LIB}/libacados.a
    ${ACADOS_ARM64_LIB}/libhpipm.a
    ${ACADOS_ARM64_LIB}/libblasfeo.a
    lp_cereal
    lp_onnxruntime
    ${LOG_LIB}
    ${ANDROID_LIB}
    ${EGL_LIB}
    ${GLES3_LIB}
    ${CAMERA2NDK_LIB}
    ${MEDIANDK_LIB}
    ${JNIGRAPHICS_LIB}
    ${AAUDIO_LIB}
    ${DL_LIB}
    m
)
