# M3 plant (needs arm-motion-control): MuJoCo plant + ShmDriver, ControlCycle over the fieldbus,
# and both sides on real 1 kHz RtThreads.
# timing: PlantRealTime.* runs the plant and the server side on real 1 kHz RtThreads (SCHED_OTHER)
# and waits for > 500 round trips, then for the plant to brake. PlantSim.* steps both sides by
# hand on simulated time: exact cycle counts, no wall-clock dependence.
add_executable(rcs_plant_test plant_test.cpp)
target_link_libraries(rcs_plant_test PRIVATE rcs::plant rcs::fieldbus rcs::control rcs::obs
                                             rcs::rt GTest::gtest GTest::gtest_main rcs::warnings)
target_include_directories(rcs_plant_test PRIVATE "${PROJECT_SOURCE_DIR}/tests/fieldbus")
set(_rcs_plant_test_props)
if(RCS_SANITIZE MATCHES "thread")
  list(APPEND _rcs_plant_test_props ENVIRONMENT
       "TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1:suppressions=${CMAKE_CURRENT_SOURCE_DIR}/tsan.supp")
endif()
rcs_discover_gtests(rcs_plant_test LABELS plant TIMING PlantRealTime.*
                    PROPERTIES ${_rcs_plant_test_props})
