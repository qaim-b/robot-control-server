# rcs_discover_gtests(<target> [LABELS <labels...>] [TIMING <gtest patterns...>]
#                     [PROPERTIES <ctest properties...>] [DISCOVERY_TIMEOUT <seconds>])
#
# Registers every TEST() of the GoogleTest binary <target> with ctest (gtest_discover_tests,
# DISCOVERY_MODE PRE_TEST) and gives each test the LABELS.
#
# TIMING lists the tests whose result depends on wall-clock time, as gtest filter patterns
# (`Suite.Name`, `Suite.*`, `Prefix/Suite.Name/*`). They get the extra label `timing` and
# RUN_SERIAL. The default test run (scripts/run_tests.sh) runs every other test in parallel, then
# the `timing` tests one at a time. Which tests count as timing: docs/testing.md.
#
# The labels are applied by a small ctest script after discovery, because gtest_discover_tests
# cannot pass a list value through PROPERTIES (it splits "a;b" into separate arguments, so only
# the first label would stick).
function(rcs_discover_gtests target)
  cmake_parse_arguments(ARG "" "DISCOVERY_TIMEOUT" "LABELS;TIMING;PROPERTIES" ${ARGN})
  set(discover DISCOVERY_MODE PRE_TEST)
  if(ARG_DISCOVERY_TIMEOUT)
    list(APPEND discover DISCOVERY_TIMEOUT ${ARG_DISCOVERY_TIMEOUT})
  endif()
  if(ARG_PROPERTIES)
    list(APPEND discover PROPERTIES ${ARG_PROPERTIES})
  endif()

  set(script "${CMAKE_CURRENT_BINARY_DIR}/${target}_labels.cmake")
  set(content "")
  if(ARG_TIMING)
    list(JOIN ARG_TIMING ":" filter)
    gtest_discover_tests(${target} ${discover} TEST_FILTER "-${filter}" TEST_LIST ${target}_TESTS)
    gtest_discover_tests(${target} ${discover} TEST_FILTER "${filter}"
                         TEST_LIST ${target}_TIMING_TESTS)
    set(timing_labels ${ARG_LABELS} timing)
    # A pattern typo would silently move tests out of the timing step: fail loudly instead. (Both
    # lists are empty when the binary is not built yet; ctest then reports <target>_NOT_BUILT.)
    string(APPEND content
      "if(\"\${${target}_TIMING_TESTS}\" STREQUAL \"\" AND NOT \"\${${target}_TESTS}\" STREQUAL \"\")\n"
      "  message(FATAL_ERROR \"${target}: no test matches the TIMING patterns ${filter}\")\n"
      "endif()\n"
      "foreach(t IN LISTS ${target}_TIMING_TESTS)\n"
      "  set_tests_properties(\"\${t}\" PROPERTIES LABELS \"${timing_labels}\" RUN_SERIAL TRUE)\n"
      "endforeach()\n")
  else()
    gtest_discover_tests(${target} ${discover} TEST_LIST ${target}_TESTS)
  endif()
  if(ARG_LABELS)
    string(APPEND content
      "foreach(t IN LISTS ${target}_TESTS)\n"
      "  set_tests_properties(\"\${t}\" PROPERTIES LABELS \"${ARG_LABELS}\")\n"
      "endforeach()\n")
  endif()
  file(WRITE "${script}" "${content}")
  # After the discovery include files that gtest_discover_tests just added, so the test lists
  # exist when this runs.
  set_property(DIRECTORY APPEND PROPERTY TEST_INCLUDE_FILES "${script}")
endfunction()
