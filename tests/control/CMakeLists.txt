# ControlCycle on simulated time: deterministic, no RT thread.
rcs_add_test(rcs_control_test
  SOURCES control_cycle_test.cpp
  LIBS rcs::control rcs::obs rcs::rt
  LABELS control unit)

# The job stream (M5): the planner side played by the test, on simulated time.
rcs_add_test(rcs_job_stream_test
  SOURCES job_stream_test.cpp
  LIBS rcs::control rcs::obs rcs::rt
  LABELS control unit)
