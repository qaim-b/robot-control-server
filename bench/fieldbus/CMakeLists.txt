# M3 benchmarks: shared-memory channel stress (threads / processes), the 60 s round-trip latency
# run, and the SIGKILL fault tests. Long runs: bench/fieldbus/run_m3.sh (writes docs/results/m3_*).
add_executable(rcs_fieldbus_stress stress_main.cpp)
target_link_libraries(rcs_fieldbus_stress PRIVATE rcs_bench_common rcs::fieldbus rcs::rt
                                                  rcs::warnings)

add_executable(rcs_fieldbus_rtt rtt_main.cpp)
target_link_libraries(rcs_fieldbus_rtt PRIVATE rcs_bench_common rcs::fieldbus rcs::rt
                                               rcs::warnings)

if(RCS_WITH_AMC)
  add_executable(rcs_fieldbus_faults faults_main.cpp)
  target_link_libraries(rcs_fieldbus_faults PRIVATE rcs_bench_common rcs::fieldbus rcs::control
                                                    rcs::obs rcs::rt rcs::warnings)
  # The plant binary the fault tests spawn must be up to date.
  add_dependencies(rcs_fieldbus_faults rcs_plant)
endif()

if(RCS_BUILD_TESTS)
  add_test(NAME bench.fieldbus.stress_threads_quick
    COMMAND rcs_fieldbus_stress --mode threads --messages 200000 --readers 2
            --out "${CMAKE_CURRENT_BINARY_DIR}/stress_threads_quick.json")
  add_test(NAME bench.fieldbus.stress_processes_quick
    COMMAND rcs_fieldbus_stress --mode processes --messages 200000 --readers 2
            --out "${CMAKE_CURRENT_BINARY_DIR}/stress_processes_quick.json")
  set(_fieldbus_quick bench.fieldbus.stress_threads_quick bench.fieldbus.stress_processes_quick)
  if(RCS_WITH_AMC)
    set(_faults_experiments plant_kill,server_kill)
    if(RCS_SANITIZE MATCHES "thread")
      # Under TSan both 1 kHz loops overrun all the time, so the server_kill observer never sees
      # the 100 ms of steady following it waits for. plant_kill runs the same server code
      # (ShmDriver + ControlCycle) against a TSan-built plant child.
      set(_faults_experiments plant_kill)
    endif()
    add_test(NAME bench.fieldbus.faults_quick
      COMMAND rcs_fieldbus_faults --plant-bin "$<TARGET_FILE:rcs_plant>" --trials 1 --boxes 0
              --experiments ${_faults_experiments}
              --out "${CMAKE_CURRENT_BINARY_DIR}/faults_quick.json")
    if(RCS_SANITIZE MATCHES "thread")
      set_tests_properties(bench.fieldbus.faults_quick PROPERTIES ENVIRONMENT
        "TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1:suppressions=${PROJECT_SOURCE_DIR}/tests/plant/tsan.supp")
    endif()
    # timing: the real 1 kHz ControlCycle loop (5 consecutive overruns fault it) and the plant
    # loop, in separate processes; SIGKILL detection within 3 cycles; an attempt spoiled by a
    # stall or a preempted kill() is repeated at most 5 times, then the trial fails.
    set_tests_properties(bench.fieldbus.faults_quick PROPERTIES
      LABELS "bench;quick;fieldbus;timing"
      RUN_SERIAL TRUE)
  endif()
  set_tests_properties(${_fieldbus_quick} PROPERTIES
    LABELS "bench;quick;fieldbus"
    RUN_SERIAL TRUE)
endif()
