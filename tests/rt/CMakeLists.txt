rcs_add_test(rcs_timing_stats_test
  SOURCES timing_stats_test.cpp
  LIBS rcs::rt
  LABELS rt unit)

# Timing-sensitive and death tests: run serially so parallel ctest jobs do not distort them.
# timing: at least 10 cycles in 50 ms; after an overrun, wake at the first free period boundary
# (+-1 period at 2 ms, SCHED_OTHER).
rcs_add_test(rcs_rt_thread_test
  SOURCES rt_thread_test.cpp alloc_guard_test.cpp rt_fallback_test.cpp
  LIBS rcs::rt
  LABELS rt
  SERIAL
  TIMING RtThread.RequestStopFromAnotherThread RtThread.CountsOverrunsAndSkipsMissedPeriods)
