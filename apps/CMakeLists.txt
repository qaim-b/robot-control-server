add_subdirectory(rcs_server)

if(RCS_WITH_AMC)
  add_subdirectory(rcs_plant)  # M3: MuJoCo plant process behind the shared-memory fieldbus
endif()
# TODO(M4): rcs_cli, rcs_loadgen
