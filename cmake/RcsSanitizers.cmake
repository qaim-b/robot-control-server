# Sanitizers apply to every target (libraries, tests, benches) so that instrumented and
# uninstrumented code never mix inside this project.
#   RCS_SANITIZE=address,undefined  -> ASan + UBSan (asan preset, gcc)
#   RCS_SANITIZE=thread             -> TSan (tsan preset, clang: gcc 13's TSan runtime aborts
#                                      with "unexpected memory mapping" on kernels that use
#                                      vm.mmap_rnd_bits=32, e.g. the WSL2 6.6 kernel)
if(RCS_SANITIZE STREQUAL "")
  # Debug builds also get libstdc++'s cheap precondition checks (operator[] bounds etc).
  add_compile_definitions($<$<CONFIG:Debug>:_GLIBCXX_ASSERTIONS>)
  return()
endif()

if(RCS_SANITIZE MATCHES "thread" AND RCS_SANITIZE MATCHES "address")
  message(FATAL_ERROR "TSan and ASan cannot be combined (RCS_SANITIZE='${RCS_SANITIZE}')")
endif()

set(_rcs_san_flags
  -fsanitize=${RCS_SANITIZE}
  -fno-omit-frame-pointer
  -fno-sanitize-recover=all
  # -O1 keeps sanitized builds fast enough for the stress tests while staying debuggable.
  -O1
  -g)

add_compile_options(${_rcs_san_flags})
add_link_options(-fsanitize=${RCS_SANITIZE})
add_compile_definitions(_GLIBCXX_ASSERTIONS)
