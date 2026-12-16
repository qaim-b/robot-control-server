add_subdirectory(rcs_server)

# TODO(M3): rcs_plant  (MuJoCo plant process; needs RCS_WITH_AMC)
# rcs_api_demo, rcs_cli and rcs_loadgen (M4) are defined in src/api/CMakeLists.txt, next to the
# rcs::api library they link; their sources are in apps/<name>/main.cpp.
