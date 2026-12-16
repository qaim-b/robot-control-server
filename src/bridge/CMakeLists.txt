# rcs_bridge: the live-viewer bridge. A ZeroMQ client of the API (src/api) on one side, a
# WebSocket server for the browser viewer on the other. See docs/bridge.md.
#
# Self-contained, like src/api: the root includes it with `add_subdirectory(src/bridge)` after
# src/api. It defines
#   rcs_bridge_proto (rcs::bridge_proto)  WebSocket framing and handshake, JSON, the live
#                                         protocol messages, UR5e forward kinematics. No I/O.
#   rcs_bridge_lib   (rcs::bridge)        translator, viewer connections, event loop, metrics
#   rcs_bridge                            the app (apps/rcs_bridge/main.cpp)
#   rcs_bridge_test                       unit tests (tests/bridge), with RCS_BUILD_TESTS
#   integration.bridge_e2e, integration.bridge_slow_viewer
#                                         rcs_api_demo + rcs_bridge + a WebSocket client
#   rcs_bridge_fuzz_ws                    libFuzzer target, only with RCS_API_FUZZ=ON (clang)

cmake_path(SET RCS_BRIDGE_REPO NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/../..")

# libcrypto only, for SHA-1 in the opening handshake (Sec-WebSocket-Accept). It is already in the
# image: cpp-httplib's development package depends on libssl-dev.
find_package(OpenSSL REQUIRED COMPONENTS Crypto)

add_library(rcs_bridge_proto STATIC
  utf8.cpp
  ws_frame.cpp
  ws_handshake.cpp
  json.cpp
  live_protocol.cpp
  kinematics.cpp)
add_library(rcs::bridge_proto ALIAS rcs_bridge_proto)
target_include_directories(rcs_bridge_proto PUBLIC "${RCS_BRIDGE_REPO}/include")
target_link_libraries(rcs_bridge_proto PUBLIC Eigen3::Eigen PRIVATE OpenSSL::Crypto rcs::warnings)
target_compile_features(rcs_bridge_proto PUBLIC cxx_std_20)

add_library(rcs_bridge_lib STATIC
  metrics.cpp
  translator.cpp
  viewer_connection.cpp
  bridge.cpp)
add_library(rcs::bridge ALIAS rcs_bridge_lib)
target_link_libraries(rcs_bridge_lib
  PUBLIC rcs::bridge_proto rcs::api rcs::obs
  PRIVATE rcs::common rcs::warnings)

if(RCS_API_FUZZ)
  # Coverage instrumentation for the code under test; the fuzz binary links libFuzzer itself.
  target_compile_options(rcs_bridge_proto PRIVATE -fsanitize=fuzzer-no-link)
  target_compile_options(rcs_bridge_lib PRIVATE -fsanitize=fuzzer-no-link)
  add_executable(rcs_bridge_fuzz_ws "${RCS_BRIDGE_REPO}/tests/bridge/fuzz/fuzz_ws.cpp")
  target_link_libraries(rcs_bridge_fuzz_ws PRIVATE rcs::bridge rcs::warnings)
  target_compile_options(rcs_bridge_fuzz_ws PRIVATE -fsanitize=fuzzer)
  target_link_options(rcs_bridge_fuzz_ws PRIVATE -fsanitize=fuzzer)
  return()
endif()

add_executable(rcs_bridge "${RCS_BRIDGE_REPO}/apps/rcs_bridge/main.cpp")
target_link_libraries(rcs_bridge PRIVATE rcs::bridge rcs::obs_http rcs::common rcs::warnings)

if(NOT RCS_BUILD_TESTS)
  return()
endif()

include("${RCS_BRIDGE_REPO}/cmake/RcsTesting.cmake")  # rcs_discover_gtests()

# TSan cannot see libzmq's internal synchronisation (see tests/api/tsan.supp).
set(_rcs_bridge_test_env "")
if(RCS_SANITIZE MATCHES "thread")
  set(_rcs_bridge_test_env
    "TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1:suppressions=${RCS_BRIDGE_REPO}/tests/api/tsan.supp")
endif()

set(_t "${RCS_BRIDGE_REPO}/tests/bridge")
add_executable(rcs_bridge_test
  ${_t}/test_ws.cpp
  ${_t}/test_json.cpp
  ${_t}/test_live_protocol.cpp
  ${_t}/test_kinematics.cpp
  ${_t}/test_translator.cpp
  ${_t}/test_viewer_connection.cpp
  ${_t}/test_fuzz_seeds.cpp
  ${_t}/fuzz/fuzz_ws.cpp)
target_link_libraries(rcs_bridge_test PRIVATE rcs::bridge GTest::gtest GTest::gtest_main
                                              rcs::warnings)
target_compile_definitions(rcs_bridge_test PRIVATE RCS_BRIDGE_TEST_DATA_DIR="${_t}")
set(_props)
if(_rcs_bridge_test_env)
  list(APPEND _props ENVIRONMENT "${_rcs_bridge_test_env}")
endif()
rcs_discover_gtests(rcs_bridge_test DISCOVERY_TIMEOUT 60 LABELS bridge PROPERTIES ${_props})

# End to end, with real processes: rcs_api_demo (the API on the stub robot) + rcs_bridge + a
# WebSocket client written in the test (tests/bridge/bridge_e2e.py).
find_package(Python3 COMPONENTS Interpreter)
if(NOT Python3_Interpreter_FOUND OR NOT TARGET rcs_api_demo)
  message(STATUS "python3 or rcs_api_demo missing: integration.bridge_* not registered")
  return()
endif()
# The script reads the processes' stdout as they run, so it cannot start them through
# scripts/tsan_launcher.sh (which buffers it); it retries the TSan start-up failure itself, as
# clients/python/tests/test_client.py does.
foreach(_check e2e slow_viewer)
  add_test(NAME integration.bridge_${_check}
    COMMAND Python3::Interpreter ${_t}/bridge_e2e.py --check ${_check}
            --bridge $<TARGET_FILE:rcs_bridge> --api-demo $<TARGET_FILE:rcs_api_demo>)
  set_tests_properties(integration.bridge_${_check} PROPERTIES
    LABELS "integration;bridge"
    TIMEOUT 180
    ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;${_rcs_bridge_test_env}")
endforeach()
# timing: the slow-viewer check measures what a fast viewer receives in a 3 s window while a
# second viewer stalls.
set_tests_properties(integration.bridge_slow_viewer PROPERTIES
  LABELS "integration;bridge;timing"
  RUN_SERIAL TRUE)
