# rcs_plant_sim (M3): the MuJoCo plant behind the fieldbus (arm-motion-control's Simulation, the
# simulated servo drive, the plant end of the process image). The rcs_plant app runs it.
add_library(rcs_plant_sim STATIC
  drive.cpp
  plant.cpp)
add_library(rcs::plant ALIAS rcs_plant_sim)
target_link_libraries(rcs_plant_sim PUBLIC rcs::fieldbus rcs::rt PRIVATE amc::sim rcs::warnings)
