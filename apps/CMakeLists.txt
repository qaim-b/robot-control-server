add_subdirectory(rcs_server)

if(RCS_WITH_AMC)
  add_subdirectory(rcs_plant)  # M3: MuJoCo plant process behind the shared-memory fieldbus
endif()
# rcs_api_demo, rcs_cli and rcs_loadgen (M4) are defined in src/api/CMakeLists.txt, next to the
# rcs::api library they link; their sources are in apps/<name>/main.cpp.
