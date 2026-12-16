# rcs_fieldbus (M3): shared-memory process image, the server's ShmDriver and the plant's
# PlantLink. Needs nothing from arm-motion-control, so it is always built.
add_library(rcs_fieldbus STATIC
  shared_memory.cpp
  shm_driver.cpp
  plant_link.cpp)
add_library(rcs::fieldbus ALIAS rcs_fieldbus)
target_link_libraries(rcs_fieldbus PUBLIC rcs::driver rcs::rt rcs::lockfree PRIVATE rcs::warnings)
