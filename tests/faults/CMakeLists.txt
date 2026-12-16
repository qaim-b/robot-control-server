# Fault injection on a real 1 kHz RT thread (allocation guard armed in guard builds).
# Timing-sensitive: run serially. bench/safety/run_faults.sh runs it with a JSON report.
# timing: every test runs the real 1 kHz loop (5 consecutive overruns fault it) and checks
# detection and stop times within tens of ms, with 1-3 s deadlines.
rcs_add_test(rcs_fault_test
  SOURCES fault_injection_test.cpp
  LIBS rcs::control rcs::obs rcs::rt
  LABELS faults
  SERIAL
  TIMING FaultInjection.*)
