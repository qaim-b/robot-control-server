# rcs_add_test(<name> SOURCES <files...> LIBS <targets...> [LABELS <labels...>] [SERIAL])
# Builds one GoogleTest binary and registers each TEST() with ctest.
function(rcs_add_test name)
  cmake_parse_arguments(ARG "SERIAL" "" "SOURCES;LIBS;LABELS" ${ARGN})
  add_executable(${name} ${ARG_SOURCES})
  target_link_libraries(${name} PRIVATE ${ARG_LIBS} GTest::gtest GTest::gtest_main rcs::warnings)
  set(_props LABELS "${ARG_LABELS}")
  if(ARG_SERIAL)
    list(APPEND _props RUN_SERIAL TRUE)
  endif()
  gtest_discover_tests(${name} DISCOVERY_MODE PRE_TEST PROPERTIES ${_props})
endfunction()

add_subdirectory(smoke)
