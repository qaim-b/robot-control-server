rcs_add_test(rcs_safety_test
  SOURCES state_machine_test.cpp stop_generator_test.cpp watchdog_test.cpp
  LIBS rcs::safety rcs::rt
  LABELS safety unit)
