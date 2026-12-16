# End-to-end: start rcs_server with the compose configuration, scrape /metrics, stop it with
# SIGTERM, then check the binary log it wrote with scripts/replay_log.py.
find_package(Python3 COMPONENTS Interpreter)
if(NOT Python3_Interpreter_FOUND)
  message(STATUS "python3 not found: integration.rcs_server_metrics is not registered")
  return()
endif()

# Under the tsan preset, start the server through the same launcher the other tests use.
set(_launcher_args)
foreach(_part IN LISTS CMAKE_CROSSCOMPILING_EMULATOR)
  list(APPEND _launcher_args --launcher ${_part})
endforeach()

add_test(NAME integration.rcs_server_metrics
  COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/server_smoke.py
          --server $<TARGET_FILE:rcs_server> --repo ${PROJECT_SOURCE_DIR} --replay
          ${_launcher_args})
# timing: the loop must advance > 200 cycles in 1 s and the logger must drop nothing.
set_tests_properties(integration.rcs_server_metrics PROPERTIES
  LABELS "integration;smoke;timing"
  RUN_SERIAL TRUE
  TIMEOUT 180)
