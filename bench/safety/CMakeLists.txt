add_executable(rcs_bench_stop stop_bench.cpp)
target_link_libraries(rcs_bench_stop PRIVATE rcs_bench_common rcs::control rcs::rt rcs::warnings)

# Quick variant (one trial per trigger at full speed). The full table is bench/safety/run_stops.sh.
# timing: same 1 kHz rig as FaultInjection (an overrun storm or a late heartbeat fails the trial).
if(RCS_BUILD_TESTS)
  add_test(NAME bench.safety.stop_quick
    COMMAND rcs_bench_stop --speeds 1 --reps 1
            --out "${CMAKE_CURRENT_BINARY_DIR}/stop_quick.json")
  set_tests_properties(bench.safety.stop_quick PROPERTIES
    LABELS "bench;quick;safety;timing"
    RUN_SERIAL TRUE)
endif()
