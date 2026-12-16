# Benchmarks. Long runs are driven by the scripts in bench/ and write to docs/results/;
# ctest only runs short ("quick") variants of them, labelled `bench`.
add_library(rcs_bench_common INTERFACE)
target_include_directories(rcs_bench_common INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/common")
target_link_libraries(rcs_bench_common INTERFACE rcs::rt)

add_subdirectory(jitter)
add_subdirectory(lockfree)
add_subdirectory(fieldbus)
add_subdirectory(safety)
add_subdirectory(obs)
