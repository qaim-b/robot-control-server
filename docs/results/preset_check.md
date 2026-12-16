# Preset check

- commit: 9377fc3 (+ uncommitted changes)
- kernel: `Linux c6da12a9750f 6.6.87.2-microsoft-standard-WSL2 #1 SMP PREEMPT_DYNAMIC Thu Jun  5 18:30:46 UTC 2025 x86_64 x86_64 x86_64 GNU/Linux`
- compilers: g++-13 (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0; Ubuntu clang version 18.1.3 (1ubuntu1)
- RT kernel: no

| preset | configure | build (warnings as errors) | tests |
|---|---|---|---|
| dev | ok | ok | 100% tests passed, 0 tests failed out of 40 |
| release | ok | ok | 100% tests passed, 0 tests failed out of 40; skipped: 5 (allocation-guard death tests; guard is compiled out of Release) |
| asan | ok | ok | 100% tests passed, 0 tests failed out of 40 |
| tsan | ok | ok | BLOCKED by environment: TSan runtime could not disable ASLR (vm.mmap_rnd_bits=32, personality() denied by seccomp); ctest FAILED to run |
| clang-dev | ok | ok | 100% tests passed, 0 tests failed out of 40 |

Logs: `/ws/build/robot-control-server/logs/<preset>.{configure,build,test}.log` (in the build volume).
