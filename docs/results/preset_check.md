# Preset check

- commit: 5dd531e (+ uncommitted changes)
- kernel: `Linux 2d09c4d3e09a 6.6.87.2-microsoft-standard-WSL2 #1 SMP PREEMPT_DYNAMIC Thu Jun  5 18:30:46 UTC 2025 x86_64 x86_64 x86_64 GNU/Linux`
- vm.mmap_rnd_bits: 32
- compilers: g++-13 (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0; Ubuntu clang version 18.1.3 (1ubuntu1)
- RT kernel: no

| preset | configure | build (warnings as errors) | tests |
|---|---|---|---|
| dev | ok | ok | 100% tests passed, 0 tests failed out of 245 |
| release | ok | ok | 100% tests passed, 0 tests failed out of 245; skipped: AllocGuardDeathTest.OperatorNewAborts AllocGuardDeathTest.MallocAborts AllocGuardDeathTest.FreeAborts AllocGuardDeathTest.VectorGrowthAborts AllocGuardDeathTest.AllocationInsideRtLoopAborts |
| asan | ok | ok | 99% tests passed, 1 tests failed out of 245; failed: 215 - StalledSubscriber.TcpQueueAndMemoryStayBounded (Failed); |
| tsan | ok | ok | 99% tests passed, 1 tests failed out of 245; failed: 213 - StalledSubscriber.InprocQueueIsCappedByTheHighWaterMark (Failed);; skipped: RtThread.NoPageFaultsAfterWarmup |
| clang-dev | ok | ok | 98% tests passed, 4 tests failed out of 245; failed: 113 - FaultInjection.ResetFromFaultGoesThroughRecoveringToIdle (Failed);213 - StalledSubscriber.InprocQueueIsCappedByTheHighWaterMark (Failed);234 - Transports/Server.StateIsPublishedAtTheConfiguredRate/"tcp" (Failed);237 - api_python_client (Failed); |

Skipped tests: `AllocGuardDeathTest.*` in release (the allocation guard is compiled out);
`RtThread.NoPageFaultsAfterWarmup` in tsan (the TSan runtime's own trace buffers fault in;
see docs/notes/M1-rt-loop.md).

Logs: `/ws/build/robot-control-server/logs/<preset>.{configure,build,test}.log` (in the build volume).

## Merge verification: api (M4) merged into main (M0-M2, M6, M7)

The table above is the last of several full runs at the merge commit (`5dd531e` before the
history rewrite; the "uncommitted changes" were only this file and
`m4_fuzz_merge_smoke.txt`). All runs used the same build trees. Every preset configures and
builds with warnings as errors in every run. 245 tests = main's 143 + the api branch's 102.

Every preset passed 245/245 in at least one full run. The failures that did occur are all
timing floors in tests that assume an idle machine. They appeared while other builds were
compiling in the same 8-vCPU Docker VM (1-min load average 7-12). They are recorded here, not
retried away:

| run | load (1 min) | dev | release | asan | tsan | clang-dev |
|---|---|---|---|---|---|---|
| 1 | ~7 | 245/245 | 244 (MetricsHttp.ScrapesALiveControlLoop) | 245/245 | 245/245 | 244 (Server.StateIsPublishedAtTheConfiguredRate/inproc: 224.99 msg/s, floor > 225) |
| 2 | - | aborted: Docker Desktop crashed (host disk full) during the run | | | | |
| 3 | 8.6 -> 7.0 | 244 (StalledSubscriber inproc) | 243 (StalledSubscriber tcp; publish rate tcp 172.7 msg/s) | 244 (StalledSubscriber inproc) | 245/245 | 245/245 |
| release only | 6.6 | | 245/245 | | | |
| 4 (table above) | 5.0 -> 8.4 | 245/245 | 245/245 | 244 (StalledSubscriber tcp) | 244 (StalledSubscriber inproc) | 241 (see below) |

What failed, with the measured numbers:

- `StalledSubscriber.*` (api): `published` under the floor (e.g. 2,706-2,888 vs > 3,000 inproc;
  4,273-4,396 vs > 4,500 tcp), with 1,100-1,600 publish ticks folded, so the API thread was
  starved of CPU. Once a `ping_max_ms` of 378 ms (limit 250). The property the test exists for
  held in every run: the queue for the stalled subscriber stayed capped (31 inproc, 255-319 tcp).
- `Server.StateIsPublishedAtTheConfiguredRate` (api): published 172.7-224.99 msg/s vs > 225,
  while the kernel timer itself ran at 250.0-250.6 ticks/s (the late ticks were folded, as
  designed).
- `MetricsHttp.ScrapesALiveControlLoop` and `FaultInjection.ResetFromFaultGoesThroughRecoveringToIdle`
  (main, M6/M7, code the merge does not touch): the state was not `Idle` when scraped / did not
  reach `Idle` within 2 s at 1 kHz under SCHED_OTHER.
- `api_python_client` (clang-dev, run 4): `test_subscribe_state_streams_increasing_sequences`
  saw a repeated `sequence` (24 distinct of 25, order kept). `StubRobot::snapshot()` derives
  `sequence` from wall-clock milliseconds, so two publishes less than 1 ms apart (a late tick
  followed by an on-time one) carry the same value. This is load-dependent, not a decode error,
  but it is a real gap in the documented contract (`docs/protocol.md`: the sequence "increases
  monotonically"); left for M5, see the merge report.

Isolation re-runs (same binaries, `--gtest_repeat`, load 5-12):

| test | result |
|---|---|
| `MetricsHttp.ScrapesALiveControlLoop`, release, x20 | 20/20 passed |
| `StateIsPublishedAtTheConfiguredRate/*`, clang-dev, x5 each transport | 10/10 passed (241-250 msg/s) |
| `StalledSubscriber` (capped inproc + tcp) + `StateIsPublished/*`, x3, load 12 -> 7.6 | release 12/12, asan 12/12, dev 11/12, clang-dev 10/12 (published 2,619-2,723 vs > 3,000) |
| `FaultInjection.ResetFromFaultGoesThroughRecoveringToIdle`, clang-dev, x5, load 9.2 | 4/5 passed |
| `api_python_client`, clang-dev and release, load 9-10 | failed on the first repeat in both (the repeated `sequence` above) |

Fuzz smoke (preset `fuzz`): `bench/api/run_fuzz.sh` with `SECS=30`, see
`m4_fuzz_merge_smoke.txt`: 192,151 executions in 31 s, 0 crashes, leaks, timeouts or property
violations. The recorded 150 s run is `m4_fuzz.txt`.

## Merge verification: fieldbus (M3) with main (M4 API, M6, M7, bridge)

Branch `fieldbus` at `0879442` (main at `b3c5680` merged in), built in the worktree's own build
trees (`/ws/build/rcs-fieldbus/<preset>`). One preset at a time, its tree deleted afterwards:

```
cmake --preset <p> && cmake --build --preset <p> -j3 && scripts/run_tests.sh <p> --output-on-failure
```

- kernel: `Linux 1f7cc30b716a 6.6.87.2-microsoft-standard-WSL2 #1 SMP PREEMPT_DYNAMIC Thu Jun  5 18:30:46 UTC 2025 x86_64 x86_64 x86_64 GNU/Linux` (8 vCPUs, not PREEMPT_RT)
- vm.mmap_rnd_bits: 32
- compilers: g++-13 (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0; Ubuntu clang version 18.1.3 (1ubuntu1)
- arm-motion-control: `3ccad088175dd4b467bbca6282359741c981688c` (`RCS_WITH_AMC=ON`)
- 361 ctest entries in dev and in release (`ctest -N`), 29 of them labelled `timing` (`ctest -N -L '^timing$'`)
- load: other builds were running in the same Docker VM throughout

| preset | configure, build | step 1: no `timing` label, parallel | step 2: `timing`, `-j1` | load before tests (1/5/15 min) |
|---|---|---|---|---|
| dev | ok | 100% tests passed, 0 tests failed out of 332 | 97% tests passed, 1 tests failed out of 29; failed: `Transports/Server.StateIsPublishedAtTheConfiguredRate/"tcp"` (rate 224.89192975739857 vs > 225) | 13.82 12.38 12.05 |
| dev, step 2 re-run alone | | | 100% tests passed, 0 tests failed out of 29 | 15.30 13.10 12.33 |
| release | ok | 100% tests passed, 0 tests failed out of 332; skipped: `AllocGuardDeathTest.*` (5) | **not finished**: 26 of 29 ran and passed, then the run was stopped during `integration.bridge_slow_viewer` because C: had 2,404,576 KB free (below the 2.5 GB disk guard); `bench.fieldbus.faults_quick` and `bench.safety.stop_quick` did not run | 9.17 10.37 11.33 |
| asan | not run (disk) | | | |
| tsan | not run (disk) | | | |
| clang-dev | not run (disk) | | | |

Every M3 entry that ran passed, in dev (including both step-2 runs) and in release: the 35
`tests/fieldbus` and 7 `tests/plant` entries, `bench.fieldbus.stress_threads_quick` and
`bench.fieldbus.stress_processes_quick`. `bench.fieldbus.faults_quick` ran in dev only (passed
in both step-2 runs).

Earlier dev runs on this branch, after the first merge of main (`4d1a043`, 296 entries: 268 + 28
`timing`). Step 1 passed 268/268 in each. The timing step was not re-run alone for these: the code
changed before the next run.

| commit | step 2 | load before tests | failed |
|---|---|---|---|
| `b1bd239` | 82% tests passed, 5 tests failed out of 28 | 13.53 15.77 11.79 | `FaultInjection.ResetFromFaultGoesThroughRecoveringToIdle`, `StalledSubscriber.InprocQueueIsCappedByTheHighWaterMark`, `StalledSubscriber.TcpQueueAndMemoryStayBounded`, `Transports/Server.StateIsPublishedAtTheConfiguredRate/"inproc"`, `bench.fieldbus.faults_quick` (server_kill: "the plant never followed the server" within the 120 s set-up wait; run alone right after at load 8.08, server_kill passed: 3 cycles, 2.414 ms, stop 17.0 ms) |
| `6a4b88f` | 82% tests passed, 5 tests failed out of 28 | 11.19 10.95 11.04 | `FaultInjection.EStopMidMotionBrakesAndResetRecovers`, `PlantRealTime.LinkRunsAndEachSideDetectsTheOtherStopping` (first read after both loops stopped returned `kOk`, expected `kDeviceFault`: a race in the test, fixed in `7f70edd`), `StalledSubscriber.TcpQueueAndMemoryStayBounded` (published 3820 vs > 4500), `Transports/Server.StateIsPublishedAtTheConfiguredRate/"inproc"` (149.1 msg/s) and `/"tcp"` (199.0 msg/s) |
| `7f70edd` | 89% tests passed, 3 tests failed out of 28 | 8.09 11.77 11.79 | `FaultInjection.HeartbeatLossMidMotionStopsThenIdles`, `FaultInjection.ResetFromFaultGoesThroughRecoveringToIdle`, `Transports/Server.StateIsPublishedAtTheConfiguredRate/"inproc"` |

The `PlantRealTime` fix: the test waited for the plant to brake after the server loop stopped,
but accepted a brake that a scheduling stall had put on before. The brake does not latch, so the
plant then read the server's last command as fresh, followed it, and its last sample showed no
brake. The wait now requires a braking cycle whose echo is the server's last command; the
assertions are unchanged.

Logs: `/ws/build/rcs-fieldbus/logs/m-<preset>.{configure,build}.log` (in the build volume); the
test output above was copied from the console.
