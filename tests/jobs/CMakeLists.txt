# The job pipeline (M5).
# The API backend over a ControlCycle on simulated time and a fake job queue.
rcs_add_test(rcs_job_backend_test
  SOURCES test_server_backend.cpp
  LIBS rcs::job_backend rcs::control rcs::obs rcs::rt
  LABELS jobs unit)

# The planner and the computed-torque tracker need arm-motion-control. JobPlannerLoop runs the
# planner thread against a real 1 kHz loop in wall-clock time.
if(RCS_WITH_AMC)
  rcs_add_test(rcs_jobs_test
    SOURCES test_job_planner.cpp
    LIBS rcs::jobs rcs::control rcs::obs rcs::rt
    LABELS jobs
    TIMING JobPlannerLoop.*)
endif()
