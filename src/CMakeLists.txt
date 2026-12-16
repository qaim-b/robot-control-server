# rcs_common: logging and build information.
add_library(rcs_common STATIC common/log.cpp)
add_library(rcs::common ALIAS rcs_common)
target_include_directories(rcs_common PUBLIC
  "${PROJECT_SOURCE_DIR}/include"
  "${PROJECT_BINARY_DIR}/generated")
target_link_libraries(rcs_common PRIVATE rcs::warnings)

# rcs_rt: RT thread, timing statistics, allocation guard.
add_library(rcs_rt STATIC
  rt/alloc_guard.cpp
  rt/rt_thread.cpp
  rt/timing_stats.cpp)
add_library(rcs::rt ALIAS rcs_rt)
target_link_libraries(rcs_rt PUBLIC rcs::common Threads::Threads PRIVATE rcs::warnings)
target_compile_definitions(rcs_rt PRIVATE
  RCS_ALLOC_GUARD_ENABLED=$<IF:$<BOOL:${RCS_ALLOC_GUARD}>,1,0>)

# rcs_lockfree: header-only SPSC ring and seqlock.
add_library(rcs_lockfree INTERFACE)
add_library(rcs::lockfree ALIAS rcs_lockfree)
target_include_directories(rcs_lockfree INTERFACE "${PROJECT_SOURCE_DIR}/include")
