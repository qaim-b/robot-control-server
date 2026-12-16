# Warning flags shared by every target in this repo. Link `rcs::warnings` PRIVATE.
add_library(rcs_warnings INTERFACE)
add_library(rcs::warnings ALIAS rcs_warnings)

target_compile_options(rcs_warnings INTERFACE
  -Wall
  -Wextra
  -Wpedantic
  -Wshadow
  -Wconversion
  -Wsign-conversion
  -Wold-style-cast
  -Wnon-virtual-dtor
  -Woverloaded-virtual
  -Wnull-dereference
  -Wdouble-promotion
  -Wformat=2
  -Wimplicit-fallthrough
  -Wcast-qual
  -Wundef
)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  # (-Wuseless-cast is left out: it flags casts that are only redundant on LP64, e.g. time_t.)
  target_compile_options(rcs_warnings INTERFACE
    -Wduplicated-cond
    -Wduplicated-branches
    -Wlogical-op
  )
endif()

if(RCS_WARNINGS_AS_ERRORS)
  target_compile_options(rcs_warnings INTERFACE -Werror)
endif()
