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
# The server starts the ZeroMQ API, so under TSan it needs the same libzmq suppressions as the
# API tests (libzmq is not instrumented; races in our own code are still reported).
if(RCS_SANITIZE MATCHES "thread")
  set_tests_properties(smoke.rcs_server_runs PROPERTIES ENVIRONMENT
    "TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1:suppressions=${PROJECT_SOURCE_DIR}/tests/api/tsan.supp")
endif()
