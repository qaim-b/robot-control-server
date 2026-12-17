add_executable(rcs_server main.cpp demo_client.cpp)
target_link_libraries(rcs_server PRIVATE rcs::control rcs::obs_http rcs::rt rcs::fieldbus
                                         rcs::api rcs::job_backend rcs::warnings)
# The job planner (M5) needs arm-motion-control; without it the API refuses motion commands.
if(RCS_WITH_AMC)
  target_link_libraries(rcs_server PRIVATE rcs::jobs)
  target_compile_definitions(rcs_server PRIVATE RCS_SERVER_WITH_JOBS=1)
else()
  target_compile_definitions(rcs_server PRIVATE RCS_SERVER_WITH_JOBS=0)
endif()
