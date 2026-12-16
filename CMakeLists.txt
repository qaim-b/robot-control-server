# TEMPORARY (api branch): replaced by main's root CMake at merge
#
# This file only exists so the api branch can build its own parts (src/api, tests/api, apps,
# fuzz target) before it is merged. The options, sanitizer flags and the rcs::warnings target
# below copy main's root CMakeLists.txt + cmake/RcsSanitizers.cmake + cmake/RcsWarnings.cmake so
# that src/api/CMakeLists.txt sees exactly the same environment it will see after the merge.
# At merge: keep main's root file and add `add_subdirectory(src/api)` (see docs/notes/M4-api.md).
cmake_minimum_required(VERSION 3.25)

project(robot_control_server
  VERSION 0.1.0
  DESCRIPTION "Real-time robot controller server (api branch, temporary root)"
  LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

option(RCS_BUILD_TESTS "Build the unit and integration tests" ON)
option(RCS_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)
set(RCS_SANITIZE "" CACHE STRING "Sanitizers to enable: '', 'address,undefined' or 'thread'")

# --- sanitizers (TEMPORARY copy of main's cmake/RcsSanitizers.cmake) -------------------------
if(RCS_SANITIZE STREQUAL "")
  add_compile_definitions($<$<CONFIG:Debug>:_GLIBCXX_ASSERTIONS>)
else()
  if(RCS_SANITIZE MATCHES "thread" AND RCS_SANITIZE MATCHES "address")
    message(FATAL_ERROR "TSan and ASan cannot be combined (RCS_SANITIZE='${RCS_SANITIZE}')")
  endif()
  add_compile_options(-fsanitize=${RCS_SANITIZE} -fno-omit-frame-pointer
                      -fno-sanitize-recover=all -O1 -g)
  add_link_options(-fsanitize=${RCS_SANITIZE})
  add_compile_definitions(_GLIBCXX_ASSERTIONS)
endif()

# --- warnings (TEMPORARY copy of main's cmake/RcsWarnings.cmake) -----------------------------
add_library(rcs_warnings INTERFACE)
add_library(rcs::warnings ALIAS rcs_warnings)
target_compile_options(rcs_warnings INTERFACE
  -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Wold-style-cast
  -Wnon-virtual-dtor -Woverloaded-virtual -Wnull-dereference -Wdouble-promotion -Wformat=2
  -Wimplicit-fallthrough -Wcast-qual -Wundef)
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(rcs_warnings INTERFACE
    -Wduplicated-cond -Wduplicated-branches -Wlogical-op -Wuseless-cast)
endif()
if(RCS_WARNINGS_AS_ERRORS)
  target_compile_options(rcs_warnings INTERFACE -Werror)
endif()

find_package(Threads REQUIRED)

if(RCS_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)
endif()

# The only real content of this branch's build:
add_subdirectory(src/api)
