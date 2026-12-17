# Running the tests

## The default run

After configuring and building a preset, run its tests with:

```
scripts/dev.sh "scripts/run_tests.sh dev"     # any test preset: dev, release, asan, tsan, clang-dev
```

`scripts/run_tests.sh` runs ctest twice:

1. `ctest --preset <p> --label-exclude '^timing$'`: every test without the `timing` label, in
   parallel (the preset's 4 jobs).
2. `ctest --preset <p> --label-regex '^timing$' -j1`: the `timing` tests, one at a time.

Both steps always run, and the script fails if either fails. Extra arguments go to both ctest
calls, for example `scripts/run_tests.sh dev -R api`. CI (`.github/workflows/ci.yml`),
`scripts/check_presets.sh` and `bench/api/run_tests.sh` all use this script.

Plain `ctest --preset dev` still runs every test. The timing tests also carry `RUN_SERIAL`, so
ctest never runs one of them next to another test.

## What counts as a timing test

A test gets the `timing` label when a busy machine can make it fail even though the code is
correct. That covers tests that:

- check a rate, or a count within a wall-clock window (state published at > 225 msg/s; more than
  10 RT cycles in 50 ms);
- check a latency or duration bound with less than about a second of slack (a BUSY reply within
  250 ms; `stop()` within 500 ms);
- have a deadline that races other work by less than about a second (a 1 s retry budget against
  a reply that takes 300 ms; a second command that must arrive while a 1 s job still runs);
- run the real 1 kHz control loop, which faults after 5 consecutive overruns.

These do not count: timeouts with seconds of slack that only catch a hang, lower bounds that load
can only make easier (`elapsed >= 299 ms` after a sleep), and tests on simulated time
(`tests/control`).

The thresholds are what an idle machine achieves. They are not loosened for load. When other jobs
share the CPU (other builds in the same Docker VM, load average 7-12 on 8 vCPUs), a timing test
can miss them. Running the timing tests on their own removes contention between our own tests,
but not from other processes. So if a timing test fails on a busy machine, re-run step 2 on a quiet
one (`ctest --preset <p> -L '^timing$' -j1`). If it still fails there, it is a real failure.
Nothing retries automatically.

## The timing tests

33 ctest entries with arm-motion-control built (`RCS_WITH_AMC=ON`; counted in dev and release);
without it the six entries marked (amc) are not registered:

| ctest entries | Why |
|---|---|
| `Transports/Server.StateIsPublishedAtTheConfiguredRate/*` (2) | publish rate > 225 msg/s, > 200 messages received in 1 s |
| `Transports/Server.BusyIsReturnedImmediatelyAndNotCached/*` (2) | slowest of 200 BUSY round trips < 250 ms |
| `Transports/Server.StopIsPromptEvenWithClientsConnectedAndTraffic/*` (2) | `stop()` < 500 ms |
| `Transports/Server.ClientRetryAfterALateReplyIsNotExecutedTwice/*` (2) | 10 x 100 ms retries must outlast a 300 ms reply |
| `ServerLifecycle.RepeatedStartStopNeverHangs` | each `stop()` < 500 ms |
| `StalledSubscriber.*` (4) | publish count floors at 2 kHz, ping max < 250 ms, the drain stops at a 500 ms receive timeout |
| `api_python_client_timing` | the Python tests marked `@timing`: conflated subscriber (> 200 ms newer sample after 300 ms), BUSY while a 1 s job runs |
| `RtThread.RequestStopFromAnotherThread` | > 10 cycles in 50 ms |
| `RtThread.CountsOverrunsAndSkipsMissedPeriods` | after an overrun, wakes at the first free 2 ms boundary (one period of slack, SCHED_OTHER) |
| `FaultInjection.*` (5) | real 1 kHz loop; heartbeat detection and stop time within 50 ms of plan, EStop stop < 0.2 s, 1-3 s deadlines |
| `MetricsHttp.ScrapesALiveControlLoop` | real loop must advance every 60 ms and stay Idle (no overrun-storm fault) |
| `integration.rcs_server_metrics` | > 200 loop cycles in 1 s, 0 logger drops |
| `bench.safety.stop_quick` | the FaultInjection rig: a late heartbeat or an overrun storm fails the trial |
| `integration.bridge_slow_viewer` | a fast viewer must receive >= 75 % of 60 states/s in a 3 s window while a second viewer stalls |
| `FieldbusLink.ASecondServerIsRefusedWhileTheFirstIsWriting`, `FieldbusLink.ASecondPlantIsRefusedWhileTheFirstIsWriting` (2) | the first writer, a thread writing every 1 ms, must be seen writing within the 50 ms writer check |
| `PlantRealTime.LinkRunsAndEachSideDetectsTheOtherStopping` (amc) | plant and server on real 1 kHz RtThreads (SCHED_OTHER): > 500 round trips within 30 s, plant brake within 2 s of the server stopping |
| `bench.fieldbus.faults_quick` (amc) | SIGKILL of the plant (and of the server, except tsan): detection within 3 cycles on the real 1 kHz ControlCycle and plant loops; at most 5 attempts per trial |
| `JobPlannerLoop.*` (3, amc) | the planner thread on a real 1 kHz loop (FakeDriver, SCHED_OTHER): a MoveJ, a cancelled job and an unplannable job end within 120 s (planning time on a debug build), the cancel within 10 s |
| `integration.job_e2e` (amc) | rcs_plant + rcs_server (compose configuration) + the Python client: the controller must reach MOVING within 240 s of PickPlace, the arm must be still within 2 s of EStop and Idle within 5 s of Reset, and the job of a client that stops pinging must end in Idle within 5 s |

`ctest --preset <p> -N -L '^timing$'` prints the current list.

## Marking a new test

- GoogleTest in `tests/<module>/`: `rcs_add_test(... TIMING Suite.Name Suite.*)`. The patterns use
  gtest filter syntax (`Prefix/Suite.Name/*` for parameterized tests). In `src/api/CMakeLists.txt`
  use `rcs_api_add_test(... TIMING ...)`. Both call `rcs_discover_gtests()`
  (`cmake/RcsTesting.cmake`). If a binary's patterns match none of its tests, ctest stops with an
  error instead of quietly running them in the parallel step.
- A plain `add_test()`: add `timing` to its `LABELS` and set `RUN_SERIAL TRUE`.
- Python client tests: decorate the method with `@timing` in `clients/python/tests/test_client.py`.
