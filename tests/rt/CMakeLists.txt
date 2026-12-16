rcs_add_test(rcs_timing_stats_test
  SOURCES timing_stats_test.cpp
  LIBS rcs::rt
  LABELS rt unit)

# Timing-sensitive and death tests: run serially so parallel ctest jobs do not distort them.
rcs_add_test(rcs_rt_thread_test
  SOURCES rt_thread_test.cpp alloc_guard_test.cpp rt_fallback_test.cpp
  LIBS rcs::rt
  LABELS rt
  SERIAL)
