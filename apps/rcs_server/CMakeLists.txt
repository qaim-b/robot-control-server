add_executable(rcs_server main.cpp)
target_link_libraries(rcs_server PRIVATE rcs::common rcs::warnings)
