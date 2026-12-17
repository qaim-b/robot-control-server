# arm-motion-control (amc) as a FetchContent dependency (RCS_WITH_AMC=ON).
#
# Source: git repository RCS_AMC_GIT_REPOSITORY at commit RCS_AMC_GIT_TAG (the pin in the root
# CMakeLists.txt, or RCS_AMC_GIT_TAG_OVERRIDE). Locally that is the
# sibling checkout mounted at /ws/arm-motion-control; the clone is taken from its committed
# history, so uncommitted work in that checkout never leaks into this build. CI can point
# RCS_AMC_GIT_REPOSITORY at GitHub. FetchContent's standard override also works:
# -DFETCHCONTENT_SOURCE_DIR_AMC=<path> builds an existing source tree as it is, without git.
#
# Settings applied to amc (normal variables; amc's option() calls honour them, CMP0077):
#   AMC_BUILD_TESTS/BENCHMARKS/APPS OFF  amc already defaults them to OFF when it is not the
#                                        top-level project; set explicitly so its tests can
#                                        never land in our ctest.
#   AMC_WARNINGS_AS_ERRORS OFF           amc still compiles with its own warning flags, but a
#                                        dependency's warnings must not fail our -Werror build.
#   AMC_SANITIZER left empty             RCS_SANITIZE's flags are directory-wide
#                                        (cmake/RcsSanitizers.cmake, included before this file),
#                                        and amc is added below that directory, so it is
#                                        instrumented with the same sanitizer as our code.
# SYSTEM makes amc's include directories system includes for our targets, so our stricter
# warning set does not apply to amc's headers.
include(FetchContent)

set(AMC_BUILD_TESTS OFF)
set(AMC_BUILD_BENCHMARKS OFF)
set(AMC_BUILD_APPS OFF)
set(AMC_WARNINGS_AS_ERRORS OFF)

FetchContent_Declare(amc
  GIT_REPOSITORY "${RCS_AMC_GIT_REPOSITORY}"
  GIT_TAG "${RCS_AMC_GIT_TAG}"
  SYSTEM)
FetchContent_MakeAvailable(amc)

foreach(_rcs_amc_target amc::sim amc::model amc::kinematics amc::planning amc::trajectory
                        amc::dynamics amc::control)
  if(NOT TARGET ${_rcs_amc_target})
    message(FATAL_ERROR "arm-motion-control at ${RCS_AMC_GIT_TAG} does not define ${_rcs_amc_target}")
  endif()
endforeach()
message(STATUS "rcs: arm-motion-control ${RCS_AMC_GIT_TAG} from ${RCS_AMC_GIT_REPOSITORY} "
               "(source: ${amc_SOURCE_DIR})")
