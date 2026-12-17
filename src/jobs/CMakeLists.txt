# M5, the job pipeline.
# rcs_job_backend: the API backend (CommandSink + StateSource) over the ControlCycle and a
# JobQueue. No arm-motion-control, so rcs_server always builds.
add_library(rcs_job_backend STATIC server_backend.cpp)
add_library(rcs::job_backend ALIAS rcs_job_backend)
target_link_libraries(rcs_job_backend PUBLIC rcs::api rcs::control rcs::fieldbus
                                      PRIVATE rcs::warnings)

# rcs_jobs: the planner thread (amc planning + TOPP-RA) and the computed-torque tracker.
if(RCS_WITH_AMC)
  add_library(rcs_jobs STATIC
    computed_torque_tracker.cpp
    job_planner.cpp)
  add_library(rcs::jobs ALIAS rcs_jobs)
  target_link_libraries(rcs_jobs
    PUBLIC rcs::control rcs::fieldbus rcs::common
    PRIVATE amc::planning amc::trajectory amc::dynamics amc::control amc::sim amc::kinematics
            rcs::warnings)
endif()
