include(RcsTesting)  # rcs_discover_gtests()

# rcs_add_test(<name> SOURCES <files...> LIBS <targets...> [LABELS <labels...>] [SERIAL]
#              [TIMING <gtest patterns...>])
# Builds one GoogleTest binary and registers each TEST() with ctest. TIMING names the tests whose
# result depends on wall-clock time (Suite.Name, Suite.*): they also get the label `timing` and
# run in the serial step of scripts/run_tests.sh. See docs/testing.md.
function(rcs_add_test name)
  cmake_parse_arguments(ARG "SERIAL" "" "SOURCES;LIBS;LABELS;TIMING" ${ARGN})
  add_executable(${name} ${ARG_SOURCES})
  target_link_libraries(${name} PRIVATE ${ARG_LIBS} GTest::gtest GTest::gtest_main rcs::warnings)
  set(_props)
  if(ARG_SERIAL)
    list(APPEND _props RUN_SERIAL TRUE)
  endif()
  rcs_discover_gtests(${name} LABELS ${ARG_LABELS} TIMING ${ARG_TIMING} PROPERTIES ${_props})
endfunction()

add_subdirectory(smoke)
add_subdirectory(rt)
add_subdirectory(lockfree)
add_subdirectory(driver)
add_subdirectory(safety)
add_subdirectory(control)
add_subdirectory(faults)
add_subdirectory(obs)
add_subdirectory(fieldbus)
if(RCS_WITH_AMC)
  add_subdirectory(plant)
endif()
add_subdirectory(jobs)
add_subdirectory(integration)
