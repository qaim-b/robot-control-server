# rcs_common: logging and build information.
add_library(rcs_common STATIC common/log.cpp)
add_library(rcs::common ALIAS rcs_common)
target_include_directories(rcs_common PUBLIC
  "${PROJECT_SOURCE_DIR}/include"
  "${PROJECT_BINARY_DIR}/generated")
target_link_libraries(rcs_common PRIVATE rcs::warnings)

# rcs_rt: RT thread, timing statistics, allocation guard.
add_library(rcs_rt STATIC
  rt/alloc_guard.cpp
  rt/rt_thread.cpp
  rt/timing_stats.cpp)
add_library(rcs::rt ALIAS rcs_rt)
target_link_libraries(rcs_rt PUBLIC rcs::common Threads::Threads PRIVATE rcs::warnings)
target_compile_definitions(rcs_rt PRIVATE
  RCS_ALLOC_GUARD_ENABLED=$<IF:$<BOOL:${RCS_ALLOC_GUARD}>,1,0>)

# rcs_lockfree: header-only SPSC ring and seqlock.
add_library(rcs_lockfree INTERFACE)
add_library(rcs::lockfree ALIAS rcs_lockfree)
target_include_directories(rcs_lockfree INTERFACE "${PROJECT_SOURCE_DIR}/include")

# rcs_driver: RobotDriver interface and the FakeDriver plant (M6). The shared-memory driver
# (M3, ShmDriver) is in rcs_fieldbus, src/fieldbus.
add_library(rcs_driver STATIC driver/fake_driver.cpp)
add_library(rcs::driver ALIAS rcs_driver)
target_link_libraries(rcs_driver PUBLIC rcs::rt rcs::lockfree Eigen3::Eigen PRIVATE rcs::warnings)

# rcs_safety: state machine, watchdog, overrun policy, controlled stop, and the jog motion
# source that stands in for the M5 trajectory stream (M6).
add_library(rcs_safety STATIC
  safety/state_machine.cpp
  safety/stop_generator.cpp
  motion/jog.cpp)
add_library(rcs::safety ALIAS rcs_safety)
target_link_libraries(rcs_safety PUBLIC rcs::driver rcs::rt PRIVATE rcs::warnings)

# rcs_obs: metrics registry and binary logger (M7). Lock-free on the RT side.
add_library(rcs_obs STATIC
  obs/metrics.cpp
  obs/binary_logger.cpp)
add_library(rcs::obs ALIAS rcs_obs)
target_link_libraries(rcs_obs PUBLIC rcs::rt rcs::lockfree rcs::driver Threads::Threads
                              PRIVATE rcs::warnings)

# rcs_obs_http: GET /metrics over cpp-httplib. Debian ships cpp-httplib as a compiled library;
# its pkg-config file carries the feature macros (OpenSSL/zlib/brotli) that the header must see
# to match the library's ABI.
add_library(rcs_obs_http STATIC obs/metrics_http.cpp)
add_library(rcs::obs_http ALIAS rcs_obs_http)
target_link_libraries(rcs_obs_http PUBLIC rcs::obs PRIVATE PkgConfig::HTTPLIB rcs::warnings)

# rcs_control: the RT cycle body that ties driver, safety and observability together (M6/M7).
add_library(rcs_control STATIC control/control_cycle.cpp)
add_library(rcs::control ALIAS rcs_control)
target_link_libraries(rcs_control PUBLIC rcs::safety rcs::driver rcs::obs rcs::rt rcs::lockfree
                                  PRIVATE rcs::warnings)

# M3: shared-memory fieldbus (always) and the MuJoCo plant (needs arm-motion-control).
add_subdirectory(fieldbus)
if(RCS_WITH_AMC)
  add_subdirectory(plant)
endif()
# M5: the job pipeline (the planner part only with arm-motion-control).
add_subdirectory(jobs)
