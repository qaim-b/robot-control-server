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

# arm-motion-control (amc): the MuJoCo plant (M3), later the planner and controller (M5).
# Fetched with FetchContent from a git repository pinned to a commit (cmake/RcsAmc.cmake).
# RCS_WITH_AMC defaults to ON when the repository is a local path that exists (the sibling
# checkout mounted at /ws/arm-motion-control in the dev container), OFF otherwise (CI, until it
# sets RCS_AMC_GIT_REPOSITORY to the GitHub URL and RCS_WITH_AMC=ON).
set(RCS_AMC_GIT_REPOSITORY "/ws/arm-motion-control" CACHE STRING
    "arm-motion-control git repository: local path or URL")
set(RCS_AMC_GIT_TAG "329c6eef9f5b426f7a6ad29f9e998020380b0fdb" CACHE STRING
    "arm-motion-control commit to build against (M0+M1: RobotModel, FK/IK, Simulation)")
if(EXISTS "${RCS_AMC_GIT_REPOSITORY}")
  set(_rcs_amc_default ON)
else()
  set(_rcs_amc_default OFF)
endif()
option(RCS_WITH_AMC "Build against arm-motion-control (rcs_plant needs it)" ${_rcs_amc_default})

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")
include(RcsWarnings)
include(RcsSanitizers)
if(RCS_WITH_AMC)
  include(RcsAmc)  # after RcsSanitizers: amc inherits the sanitizer flags
endif()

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

if(RCS_BUILD_BENCH)
  add_subdirectory(bench)
endif()

message(STATUS "rcs: build type=${CMAKE_BUILD_TYPE} compiler=${CMAKE_CXX_COMPILER_ID} "
               "${CMAKE_CXX_COMPILER_VERSION} sanitize='${RCS_SANITIZE}' "
               "alloc_guard=${RCS_ALLOC_GUARD} with_amc=${RCS_WITH_AMC}")
