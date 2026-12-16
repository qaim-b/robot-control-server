add_executable(rcs_bench_logger logger_bench.cpp)
target_link_libraries(rcs_bench_logger PRIVATE rcs_bench_common rcs::obs rcs::rt rcs::warnings)

# Quick variants. The 30 s and stress runs are bench/obs/run_logger.sh.
if(RCS_BUILD_TESTS)
  add_test(NAME bench.obs.logger_rate_quick
    COMMAND rcs_bench_logger --mode rate --rate-hz 1000 --duration-s 1
            --out "${CMAKE_CURRENT_BINARY_DIR}/logger_rate_quick.json")
  add_test(NAME bench.obs.logger_drain_quick
    COMMAND rcs_bench_logger --mode drain --records 50000
            --out "${CMAKE_CURRENT_BINARY_DIR}/logger_drain_quick.json")
  set_tests_properties(bench.obs.logger_rate_quick bench.obs.logger_drain_quick PROPERTIES
    LABELS "bench;quick;obs"
    RUN_SERIAL TRUE)
endif()
