rcs_add_test(rcs_driver_test
  SOURCES fake_driver_test.cpp
  LIBS rcs::driver rcs::rt
  LABELS driver unit)
