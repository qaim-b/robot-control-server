# Preset check

- commit: cf7555d (+ uncommitted changes)
- kernel: `Linux 31dfc8bea0ed 6.6.87.2-microsoft-standard-WSL2 #1 SMP PREEMPT_DYNAMIC Thu Jun  5 18:30:46 UTC 2025 x86_64 x86_64 x86_64 GNU/Linux`
- vm.mmap_rnd_bits: 32
- compilers: g++-13 (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0; Ubuntu clang version 18.1.3 (1ubuntu1)
- RT kernel: no

| preset | configure | build (warnings as errors) | tests |
|---|---|---|---|
| dev | ok | ok | 100% tests passed, 0 tests failed out of 59 |
| release | ok | ok | 100% tests passed, 0 tests failed out of 59; skipped: AllocGuardDeathTest.OperatorNewAborts AllocGuardDeathTest.MallocAborts AllocGuardDeathTest.FreeAborts AllocGuardDeathTest.VectorGrowthAborts AllocGuardDeathTest.AllocationInsideRtLoopAborts |
| asan | ok | ok | 100% tests passed, 0 tests failed out of 59 |
| tsan | ok | ok | 100% tests passed, 0 tests failed out of 59; skipped: RtThread.NoPageFaultsAfterWarmup; TSan start-up failures retried by scripts/tsan_launcher.sh: 145 restarts over 45 processes (worst: attempt 21) |
| clang-dev | ok | ok | 100% tests passed, 0 tests failed out of 59 |

Skipped tests: `AllocGuardDeathTest.*` in release (the allocation guard is compiled out);
`RtThread.NoPageFaultsAfterWarmup` in tsan (the TSan runtime's own trace buffers fault in;
see docs/notes/M1-rt-loop.md).

Logs: `/ws/build/robot-control-server/logs/<preset>.{configure,build,test}.log` (in the build volume).
