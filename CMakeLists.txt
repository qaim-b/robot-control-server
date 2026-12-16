cmake_minimum_required(VERSION 3.25)

project(robot_control_server
  VERSION 0.1.0
  DESCRIPTION "Real-time robot controller server"
  LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
option(RCS_BUILD_TESTS "Build the unit and stress tests" ON)
option(RCS_BUILD_BENCH "Build the benchmarks in bench/" ON)
option(RCS_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)
set(RCS_SANITIZE "" CACHE STRING "Sanitizers to enable: '', 'address,undefined' or 'thread'")

# The allocation guard (src/rt/alloc_guard.cpp) aborts on any heap allocation from a thread
# flagged as real-time. It is on for Debug/test builds and off for Release.
if(CMAKE_BUILD_TYPE STREQUAL "Release")
  set(_rcs_alloc_guard_default OFF)
else()
  set(_rcs_alloc_guard_default ON)
endif()
option(RCS_ALLOC_GUARD "Abort on heap allocation from real-time threads" ${_rcs_alloc_guard_default})

# arm-motion-control (controller, planner, MuJoCo sim) becomes a dependency in a later
# milestone (M3 plant, M5 job pipeline). Placeholder only: when wired it will be
#   - locally: add_subdirectory() of the sibling checkout mounted at /ws/arm-motion-control
#   - in CI:   FetchContent_Declare(amc GIT_REPOSITORY <url> GIT_TAG <pinned sha>)
option(RCS_WITH_AMC "Build against arm-motion-control (not wired yet; later milestone)" OFF)
if(RCS_WITH_AMC)
  message(FATAL_ERROR
    "RCS_WITH_AMC=ON is not wired yet: arm-motion-control is added in a later milestone (M3/M5).")
endif()

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")
include(RcsWarnings)
include(RcsSanitizers)

find_package(Threads REQUIRED)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(PkgConfig REQUIRED)
pkg_check_modules(HTTPLIB REQUIRED IMPORTED_TARGET cpp-httplib)

# Generated header with version and build configuration.
if(RCS_ALLOC_GUARD)
  set(RCS_ALLOC_GUARD_CXX true)
else()
  set(RCS_ALLOC_GUARD_CXX false)
endif()
configure_file(cmake/build_info.hpp.in "${PROJECT_BINARY_DIR}/generated/rcs/build_info.hpp" @ONLY)

add_subdirectory(src)
add_subdirectory(apps)

if(RCS_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_subdirectory(tests)
endif()

# M4 API layer (ZeroMQ ROUTER/PUB + msgpack): the rcs::api library, the apps rcs_api_demo,
# rcs_cli and rcs_loadgen, the tests in tests/api (when RCS_BUILD_TESTS) and, with
# RCS_API_FUZZ=ON (preset "fuzz"), the libFuzzer target rcs_api_fuzz_decode. It reads
# RCS_BUILD_TESTS, RCS_SANITIZE and rcs::warnings from above, so it comes after the test setup.
add_subdirectory(src/api)

# The live-viewer bridge (ZeroMQ API client -> WebSocket server for the browser viewer): the
# rcs::bridge libraries, the app rcs_bridge, its tests and, with RCS_API_FUZZ=ON, the libFuzzer
# target rcs_bridge_fuzz_ws. It links rcs::api and rcs::obs, so it comes after both.
add_subdirectory(src/bridge)

if(RCS_BUILD_BENCH)
  add_subdirectory(bench)
endif()

message(STATUS "rcs: build type=${CMAKE_BUILD_TYPE} compiler=${CMAKE_CXX_COMPILER_ID} "
               "${CMAKE_CXX_COMPILER_VERSION} sanitize='${RCS_SANITIZE}' "
               "alloc_guard=${RCS_ALLOC_GUARD} with_amc=${RCS_WITH_AMC} api_fuzz=${RCS_API_FUZZ}")
