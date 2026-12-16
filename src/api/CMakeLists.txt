# Milestone M4: the API layer (ZeroMQ ROUTER + PUB, msgpack protocol).
#
# Self-contained: include it from the root with `add_subdirectory(src/api)`. It defines
#   rcs_api (rcs::api)        library: protocol, codec, validation, idempotency cache, server,
#                             C++ client, stub backend
#   rcs_api_demo, rcs_cli, rcs_loadgen   apps (sources in apps/)
#   rcs_api_*_test + api_python_client   tests (sources in tests/api, clients/python/tests)
#   rcs_api_fuzz_decode       libFuzzer target, only with RCS_API_FUZZ=ON (clang)
#
# It expects from the root: C++20, the `rcs::warnings` interface target, RCS_SANITIZE and
# RCS_BUILD_TESTS (all defined by main's root CMakeLists.txt).

option(RCS_API_FUZZ "Build the libFuzzer target for the msgpack decoder (clang only)" OFF)
option(RCS_API_BUILD_APPS "Build rcs_api_demo, rcs_cli and rcs_loadgen" ON)

# Repository root (this file lives in <root>/src/api).
cmake_path(SET RCS_API_REPO NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/../..")

find_package(Threads REQUIRED)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(cppzmq REQUIRED)
find_package(msgpack-cxx REQUIRED)

if(NOT TARGET rcs::warnings)
  # Fallback so this directory also configures on its own; the root normally provides it.
  add_library(rcs_api_warnings INTERFACE)
  target_compile_options(rcs_api_warnings INTERFACE -Wall -Wextra -Wpedantic -Werror)
  add_library(rcs::warnings ALIAS rcs_api_warnings)
endif()

# ---------------------------------------------------------------------------------------------
# Library
# ---------------------------------------------------------------------------------------------
add_library(rcs_api STATIC
  protocol.cpp
  codec.cpp
  validation.cpp
  idempotency_cache.cpp
  request_handler.cpp
  server.cpp
  client.cpp
  stub_robot.cpp)
add_library(rcs::api ALIAS rcs_api)
target_include_directories(rcs_api PUBLIC "${RCS_API_REPO}/include")
target_link_libraries(rcs_api
  PUBLIC Eigen3::Eigen cppzmq Threads::Threads
  PRIVATE msgpack-cxx rcs::warnings)
# msgpack-cxx is used header-only, without its optional Boost adaptors.
target_compile_definitions(rcs_api PRIVATE MSGPACK_NO_BOOST)
target_compile_features(rcs_api PUBLIC cxx_std_20)

if(RCS_API_FUZZ)
  if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    message(FATAL_ERROR "RCS_API_FUZZ needs clang (libFuzzer); use the 'fuzz' preset")
  endif()
  # Coverage instrumentation for the code under test; the fuzz binary links libFuzzer itself.
  target_compile_options(rcs_api PRIVATE -fsanitize=fuzzer-no-link)
  add_executable(rcs_api_fuzz_decode "${RCS_API_REPO}/tests/api/fuzz/fuzz_decode.cpp")
  target_link_libraries(rcs_api_fuzz_decode PRIVATE rcs::api rcs::warnings)
  target_compile_options(rcs_api_fuzz_decode PRIVATE -fsanitize=fuzzer)
  target_link_options(rcs_api_fuzz_decode PRIVATE -fsanitize=fuzzer)
endif()

# ---------------------------------------------------------------------------------------------
# Apps
# ---------------------------------------------------------------------------------------------
if(RCS_API_BUILD_APPS AND NOT RCS_API_FUZZ)
  foreach(app rcs_api_demo rcs_cli rcs_loadgen)
    add_executable(${app} "${RCS_API_REPO}/apps/${app}/main.cpp")
    target_link_libraries(${app} PRIVATE rcs::api rcs::warnings)
  endforeach()
endif()

# ---------------------------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------------------------
if(RCS_BUILD_TESTS AND NOT RCS_API_FUZZ)
  enable_testing()  # harmless if the root already did; needed if the root does it after us
  find_package(GTest REQUIRED)
  include(GoogleTest)

  # TSan cannot see the synchronisation inside libzmq (not instrumented), so it would report
  # every message buffer handed between threads by libzmq. Ignore accesses made by interceptors
  # called from libzmq; races in our own code are still reported.
  set(_rcs_api_test_env "")
  if(RCS_SANITIZE MATCHES "thread")
    set(_rcs_api_test_env
      "TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1:suppressions=${RCS_API_REPO}/tests/api/tsan.supp")
  endif()

  include("${RCS_API_REPO}/cmake/RcsTesting.cmake")  # rcs_discover_gtests()

  set(_t "${RCS_API_REPO}/tests/api")
  # rcs_api_add_test(<name> [SERIAL] SOURCES <files...> [TIMING <gtest patterns...>])
  # TIMING: the tests whose result depends on wall-clock time (label `timing`, docs/testing.md).
  function(rcs_api_add_test name)
    cmake_parse_arguments(ARG "SERIAL" "" "SOURCES;TIMING" ${ARGN})
    add_executable(${name} ${ARG_SOURCES})
    target_link_libraries(${name} PRIVATE rcs::api rcs::warnings GTest::gtest GTest::gtest_main)
    target_include_directories(${name} PRIVATE "${RCS_API_REPO}/tests/api")
    target_compile_definitions(${name} PRIVATE
      RCS_API_TEST_DATA_DIR="${RCS_API_REPO}/tests/api")
    set(_props)
    if(ARG_SERIAL)
      list(APPEND _props RUN_SERIAL TRUE)
    endif()
    if(_rcs_api_test_env)
      list(APPEND _props ENVIRONMENT "${_rcs_api_test_env}")
    endif()
    rcs_discover_gtests(${name} DISCOVERY_TIMEOUT 60 LABELS api TIMING ${ARG_TIMING}
      PROPERTIES ${_props})
  endfunction()

  rcs_api_add_test(rcs_api_codec_test SOURCES
    ${_t}/test_codec.cpp ${_t}/test_validation.cpp ${_t}/test_fuzz_regressions.cpp
    ${_t}/fuzz/fuzz_decode.cpp)
  rcs_api_add_test(rcs_api_logic_test SOURCES
    ${_t}/test_idempotency_cache.cpp ${_t}/test_request_handler.cpp ${_t}/test_stub_robot.cpp
    ${_t}/test_state_publisher.cpp)
  # timing: publish-rate and publish-count floors, round-trip and stop() latency bounds
  # (250-500 ms), a retry budget of 1 s racing a 300 ms reply, 500 ms receive timeouts while
  # draining a 2 kHz stream.
  rcs_api_add_test(rcs_api_server_test SERIAL SOURCES
    ${_t}/test_server.cpp ${_t}/test_stalled_subscriber.cpp
    TIMING
      */Server.StateIsPublishedAtTheConfiguredRate/*
      */Server.BusyIsReturnedImmediatelyAndNotCached/*
      */Server.StopIsPromptEvenWithClientsConnectedAndTraffic/*
      */Server.ClientRetryAfterALateReplyIsNotExecutedTwice/*
      ServerLifecycle.RepeatedStartStopNeverHangs
      StalledSubscriber.*)

  if(RCS_API_BUILD_APPS)
    find_package(Python3 COMPONENTS Interpreter)
    if(Python3_FOUND)
      # One unittest module, two ctest entries: the tests marked @timing in test_client.py run as
      # api_python_client_timing (label `timing`), all others as api_python_client.
      foreach(_sel other timing)
        if(_sel STREQUAL "timing")
          set(_name api_python_client_timing)
          set(_labels "api;python;timing")
        else()
          set(_name api_python_client)
          set(_labels "api;python")
        endif()
        add_test(NAME ${_name}
          COMMAND ${Python3_EXECUTABLE} -m unittest discover -v
                  -s "${RCS_API_REPO}/clients/python/tests" -t "${RCS_API_REPO}/clients/python")
        set_tests_properties(${_name} PROPERTIES
          LABELS "${_labels}"
          RUN_SERIAL TRUE
          TIMEOUT 180
          ENVIRONMENT "RCS_PY_TESTS=${_sel};RCS_API_DEMO=$<TARGET_FILE:rcs_api_demo>;PYTHONPATH=${RCS_API_REPO}/clients/python;PYTHONDONTWRITEBYTECODE=1;${_rcs_api_test_env}")
      endforeach()
    endif()
  endif()
endif()
