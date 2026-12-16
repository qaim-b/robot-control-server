# M3 plant (needs arm-motion-control): MuJoCo plant + ShmDriver, ControlCycle over the fieldbus,
# and both sides on real 1 kHz RtThreads. Timing-sensitive parts: run serially.
add_executable(rcs_plant_test plant_test.cpp)
target_link_libraries(rcs_plant_test PRIVATE rcs::plant rcs::fieldbus rcs::control rcs::obs
                                             rcs::rt GTest::gtest GTest::gtest_main rcs::warnings)
target_include_directories(rcs_plant_test PRIVATE "${PROJECT_SOURCE_DIR}/tests/fieldbus")
set(_rcs_plant_test_props LABELS "plant" RUN_SERIAL TRUE)
if(RCS_SANITIZE MATCHES "thread")
  list(APPEND _rcs_plant_test_props ENVIRONMENT
       "TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1:suppressions=${CMAKE_CURRENT_SOURCE_DIR}/tsan.supp")
endif()
gtest_discover_tests(rcs_plant_test DISCOVERY_MODE PRE_TEST PROPERTIES ${_rcs_plant_test_props})
