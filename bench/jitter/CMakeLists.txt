add_executable(rcs_bench_jitter jitter_main.cpp)
target_link_libraries(rcs_bench_jitter PRIVATE rcs_bench_common rcs::rt rcs::warnings)

# Quick (1 s) variant of every scenario. The 60 s runs are bench/jitter/run_jitter.sh.
if(RCS_BUILD_TESTS)
  foreach(scenario idle cpu flood)
    add_test(NAME bench.jitter.${scenario}_quick
      COMMAND rcs_bench_jitter --scenario ${scenario} --duration-s 1 --warmup-cycles 100
              --out "${CMAKE_CURRENT_BINARY_DIR}/jitter_${scenario}_quick.json")
    set_tests_properties(bench.jitter.${scenario}_quick PROPERTIES
      LABELS "bench;quick"
      RUN_SERIAL TRUE)
  endforeach()
endif()
