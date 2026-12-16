# ControlCycle on simulated time: deterministic, no RT thread.
rcs_add_test(rcs_control_test
  SOURCES control_cycle_test.cpp
  LIBS rcs::control rcs::obs rcs::rt
  LABELS control unit)
