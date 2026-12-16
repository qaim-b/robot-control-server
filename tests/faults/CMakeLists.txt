# Fault injection on a real 1 kHz RT thread (allocation guard armed in guard builds).
# Timing-sensitive: run serially. bench/safety/run_faults.sh runs it with a JSON report.
rcs_add_test(rcs_fault_test
  SOURCES fault_injection_test.cpp
  LIBS rcs::control rcs::obs rcs::rt
  LABELS faults
  SERIAL)
