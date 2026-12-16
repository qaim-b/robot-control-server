rcs_add_test(rcs_smoke_test
  SOURCES smoke_test.cpp
  LIBS rcs::common
  LABELS smoke)

# The server binary itself starts and reports its build.
add_test(NAME smoke.rcs_server_version COMMAND rcs_server --version)
set_tests_properties(smoke.rcs_server_version PROPERTIES
  LABELS smoke
  PASS_REGULAR_EXPRESSION "rcs_server ${PROJECT_VERSION}")

# The server runs its RT loop for a moment and exits cleanly.
add_test(NAME smoke.rcs_server_runs COMMAND rcs_server --duration-s 0.5 --metrics-port 0)
set_tests_properties(smoke.rcs_server_runs PROPERTIES
  LABELS smoke
  RUN_SERIAL TRUE
  PASS_REGULAR_EXPRESSION "final cycles=[1-9][0-9]*")
