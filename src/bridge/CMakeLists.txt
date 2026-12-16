# rcs_bridge: the live-viewer bridge. A ZeroMQ client of the API (src/api) on one side, a
# WebSocket server for the browser viewer on the other.
#
# Self-contained, like src/api: the root includes it with `add_subdirectory(src/bridge)` after
# src/api. It defines
#   rcs_bridge_proto (rcs::bridge_proto)  WebSocket framing and handshake, JSON, the live
#                                         protocol messages, UR5e forward kinematics. No I/O.
#   rcs_bridge_test                       unit tests (tests/bridge), with RCS_BUILD_TESTS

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

if(RCS_API_FUZZ OR NOT RCS_BUILD_TESTS)
  return()
endif()

include("${RCS_BRIDGE_REPO}/cmake/RcsTesting.cmake")  # rcs_discover_gtests()

set(_t "${RCS_BRIDGE_REPO}/tests/bridge")
add_executable(rcs_bridge_test
  ${_t}/test_ws.cpp
  ${_t}/test_json.cpp
  ${_t}/test_live_protocol.cpp
  ${_t}/test_kinematics.cpp)
target_link_libraries(rcs_bridge_test PRIVATE rcs::bridge_proto GTest::gtest GTest::gtest_main
                                              rcs::warnings)
target_compile_definitions(rcs_bridge_test PRIVATE RCS_BRIDGE_TEST_DATA_DIR="${_t}")
rcs_discover_gtests(rcs_bridge_test DISCOVERY_TIMEOUT 60 LABELS bridge)
