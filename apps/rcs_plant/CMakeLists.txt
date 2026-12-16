add_executable(rcs_plant main.cpp)
target_link_libraries(rcs_plant PRIVATE rcs::plant rcs::rt rcs::common rcs::warnings)
