add_executable(rcs_server main.cpp demo_client.cpp)
target_link_libraries(rcs_server PRIVATE rcs::control rcs::obs_http rcs::rt rcs::warnings)
