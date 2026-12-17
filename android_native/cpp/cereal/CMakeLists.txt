include(FetchContent)

FetchContent_Declare(lp_capnp
    URL https://capnproto.org/capnproto-c++-1.1.0.tar.gz
    URL_HASH SHA256=07167580e563f5e821e3b2af1c238c16ec7181612650c5901330fa9a0da50939
)
FetchContent_GetProperties(lp_capnp)
if(NOT lp_capnp_POPULATED)
    FetchContent_Populate(lp_capnp)
endif()

set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)
set(BUILD_TESTING OFF)
set(BUILD_SHARED_LIBS OFF)
set(WITH_OPENSSL OFF)
set(WITH_ZLIB OFF)
set(WITH_FIBERS OFF)
if(CMAKE_CROSSCOMPILING)
    set(CAPNP_LITE ON)
    include(ExternalProject)
    set(HOST_TOOLS_DIR "${CMAKE_CURRENT_BINARY_DIR}/host-tools")
    set(CAPNP_COMPILER "${HOST_TOOLS_DIR}/src/capnp/capnp")
    set(CAPNPC_CPP "${HOST_TOOLS_DIR}/src/capnp/capnpc-c++")
    ExternalProject_Add(lp_capnp_host
        SOURCE_DIR "${lp_capnp_SOURCE_DIR}"
        BINARY_DIR "${HOST_TOOLS_DIR}"
        CMAKE_ARGS -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
            -DWITH_OPENSSL=OFF -DWITH_ZLIB=OFF -DWITH_FIBERS=OFF
        BUILD_COMMAND "${CMAKE_COMMAND}" --build <BINARY_DIR> --target capnp_tool capnpc_cpp --parallel 2
        BUILD_BYPRODUCTS "${CAPNP_COMPILER}" "${CAPNPC_CPP}"
        INSTALL_COMMAND ""
    )
    set(CAPNP_HOST_DEPENDENCY lp_capnp_host "${CAPNP_COMPILER}" "${CAPNPC_CPP}")
else()
    set(CAPNP_COMPILER "$<TARGET_FILE:capnp_tool>")
    set(CAPNPC_CPP "$<TARGET_FILE:capnpc_cpp>")
    set(CAPNP_HOST_DEPENDENCY capnp_tool capnpc_cpp)
endif()

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_CXX_EXTENSIONS ON)
add_subdirectory("${lp_capnp_SOURCE_DIR}" "${lp_capnp_BINARY_DIR}" EXCLUDE_FROM_ALL)

set(SCHEMA_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../cereal")
set(SCHEMA_OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/generated")
foreach(schema car custom legacy log)
    list(APPEND SCHEMAS "${SCHEMA_DIR}/${schema}.capnp")
    list(APPEND SCHEMA_SOURCES "${SCHEMA_OUTPUT}/${schema}.capnp.c++")
    list(APPEND SCHEMA_HEADERS "${SCHEMA_OUTPUT}/${schema}.capnp.h")
endforeach()

add_custom_command(
    OUTPUT ${SCHEMA_SOURCES} ${SCHEMA_HEADERS}
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${SCHEMA_OUTPUT}"
    COMMAND "${CAPNP_COMPILER}" compile --src-prefix "${SCHEMA_DIR}"
            "-o${CAPNPC_CPP}:${SCHEMA_OUTPUT}" ${SCHEMAS}
    DEPENDS ${CAPNP_HOST_DEPENDENCY} ${SCHEMAS} "${SCHEMA_DIR}/include/c++.capnp"
    VERBATIM
)

add_library(lp_cereal STATIC ${SCHEMA_SOURCES} ${SCHEMA_HEADERS})
target_include_directories(lp_cereal PUBLIC "${SCHEMA_OUTPUT}")
target_link_libraries(lp_cereal PUBLIC CapnProto::capnp)
if(ANDROID)
    # The stock schema contains enum values named ANDROID.
    target_compile_options(lp_cereal PRIVATE -UANDROID)
endif()
