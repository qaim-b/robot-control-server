# rcs_common: logging and build information.
add_library(rcs_common STATIC common/log.cpp)
add_library(rcs::common ALIAS rcs_common)
target_include_directories(rcs_common PUBLIC
  "${PROJECT_SOURCE_DIR}/include"
  "${PROJECT_BINARY_DIR}/generated")
target_link_libraries(rcs_common PRIVATE rcs::warnings)
