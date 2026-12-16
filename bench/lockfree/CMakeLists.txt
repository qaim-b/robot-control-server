add_executable(rcs_stress_lockfree stress_main.cpp)
target_link_libraries(rcs_stress_lockfree PRIVATE rcs_bench_common rcs::lockfree rcs::warnings)

add_executable(rcs_bench_queues queue_compare.cpp)
target_link_libraries(rcs_bench_queues PRIVATE rcs_bench_common rcs::lockfree rcs::rt
                                               rcs::warnings)

find_package(benchmark REQUIRED)
add_executable(rcs_bench_lockfree_micro micro_bm.cpp)
target_link_libraries(rcs_bench_lockfree_micro PRIVATE rcs::lockfree benchmark::benchmark
                                                       rcs::warnings)

if(RCS_BUILD_TESTS)
  # Quick variants. The 10^8-operation run is bench/lockfree/run_stress.sh (tsan build) and the
  # full comparison is bench/lockfree/run_queue_compare.sh (release build).
  add_test(NAME bench.lockfree.stress_quick
    COMMAND rcs_stress_lockfree --ops 1000000 --capacity 64 --readers 3
            --out "${CMAKE_CURRENT_BINARY_DIR}/stress_quick.json")
  add_test(NAME bench.lockfree.queues_quick
    COMMAND rcs_bench_queues --items 200000 --runs 1 --latency-msgs 20000
            --out "${CMAKE_CURRENT_BINARY_DIR}/queues_quick.json")
  set_tests_properties(bench.lockfree.stress_quick bench.lockfree.queues_quick PROPERTIES
    LABELS "bench;quick;lockfree"
    RUN_SERIAL TRUE)
endif()
