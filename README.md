# robot-control-server

A C++20 server that runs a simulated six-joint robot arm. A 1 kHz real-time loop reads the arm,
runs the safety state machine and writes the next command. Around it sit lock-free queues, a
shared-memory link to a separate plant (drive) process, a ZeroMQ/msgpack API, a job pipeline that
plans and streams pick-and-place motions, a binary logger with Prometheus metrics, and a WebSocket
bridge that feeds a live 3D viewer in the browser.

Solo project. It works together with
[arm-motion-control](https://github.com/qaim-b/arm-motion-control) (amc), which provides the
MuJoCo UR5e kitchen scene, the motion planner, TOPP-RA timing, the computed-torque controller and
the browser viewer. This repo is the controller side: everything that has to happen every
millisecond, and everything that talks to clients.

## What it does

- `rcs_server` runs the control loop at 1 kHz on a `SCHED_FIFO` thread with memory locked and,
  in every non-release build, an allocation guard that aborts on any heap allocation from the RT thread
  (`include/rcs/rt/alloc_guard.hpp`).
- `rcs_plant` is the simulated drive: the MuJoCo arm on its own 1 kHz thread, a velocity loop
  with gravity compensation, a safe brake and a suction gripper. The server and the plant share a
  fixed process image in POSIX shared memory, one seqlock channel per direction, with heartbeats
  and per-message checksums (`include/rcs/fieldbus/process_image.hpp`). It plays the part a
  fieldbus such as EtherCAT would play on a real cell.
- Clients use a ZeroMQ ROUTER socket for requests and a PUB socket for the state stream, both in
  msgpack (`docs/protocol.md`). Commands: `MoveJ`, `MoveL`, `PickPlace`, `RunJob`, `Stop`,
  `EStop`, `Reset`, `SetPayload`, `GetState`, `Ping`. There is a C++ client, a CLI and a Python
  client in `clients/python`.
- The job pipeline plans a whole pick-and-place with amc on a planner thread, times each motion
  with TOPP-RA and streams 1 kHz samples to the RT thread in 128-sample chunks over SPSC rings.
  The next motion is prepared while the current one plays, so the arm does not wait between
  motions.
- Safety: a controlled stop when the client's heartbeat stops, an emergency stop that brakes at
  once and latches until `Reset`, an overrun policy that faults after 5 overruns in a row, and a
  fault when the plant goes silent.
- `rcs_bridge` connects to the API as an ordinary client and serves a WebSocket on port 8765 for
  the amc viewer's live mode (`docs/bridge.md`). A browser tab can watch the arm and the items
  move, send a job, stop or emergency stop.
- The kitchen helper: with `--kitchen standard`, a job for one item becomes a fetch from its
  shelf to a free handover spot on the counter. The phone page for it lives in amc and only
  sends the bridge's `send_job` with an item name.

## Results

All runs were on a laptop (i7-11370H, 8 logical CPUs) inside Docker Desktop on WSL2. That kernel
is not PREEMPT_RT, so the latency tails below show this VM's stalls, not the limits of the code.
Each results file records its kernel, build and machine load.

| what | number | source |
|---|---|---|
| RT loop wake-up latency, 60 s idle | p50 33.8 µs, p99 1245 µs, max 10.8 ms | `docs/results/jitter/summary.md` |
| same, under an API flood | p50 22.5 µs, p99 106.5 µs, max 16.6 ms | `docs/results/jitter/summary.md` |
| page faults after warm-up, all jitter runs | 0 | `docs/results/jitter/summary.md` |
| SPSC ring vs mutex + `std::queue`, throughput | 39.03 vs 5.06 M msg/s (×7.7) | `docs/results/lockfree/queue_compare.md` |
| same, p99 latency | 19,967 ns vs 2,097,151 ns | `docs/results/lockfree/queue_compare.md` |
| fieldbus torn reads, across processes | 0 in 10^8 messages | `docs/results/m3_summary.md` |
| plant killed with SIGKILL: server faults | within 3 cycles, 20 of 20 trials | `docs/results/m3_summary.md` |
| server killed: plant brakes | within 3 cycles, 20 of 20 trials | `docs/results/m3_summary.md` |
| API under 10,000 req/s from 50 clients | p50 267 µs, p99 2.98 ms, 0 lost | `docs/results/m4_loadgen.csv` |
| API fuzzing (libFuzzer, ASan + UBSan) | 717,778 runs, 0 crashes | `docs/results/m4_fuzz.txt` |
| controlled stop at full speed | 315 ms, plan 314.1 ms | `docs/results/m6_stop_table.md` |
| emergency brake at full speed | 93 ms, model 93.4 ms | `docs/results/m6_stop_table.md` |
| binary logger at 1 kHz with disk and CPU stress | 30,000 records, 0 dropped | `docs/results/m7_logger.md` |
| kitchen job (8 items), pipelined vs not | median 40.78 s vs 43.27 s | `docs/results/m5_summary.md` |
| idle gaps between motions, pipelined vs not | 0.000 s vs median 2.147 s per job | `docs/results/m5_summary.md` |
| kitchen helper, single fetches | 16 of 16, median 5.24 s | `docs/results/kitchen_helper/fetch_e2e_summary.txt` |
| viewer emergency stop, bridge round trip | ack in 0.9 ms | `docs/results/bridge/e2e_release.txt` |

Not everything passed. In the M5 runs one of the 20 kitchen jobs (pipelined, seed 3) ended in
`Fault(overrun_storm)` after 51 of 81 motions, and every run had RT overruns, so the
"no overrun" goal is not met on this VM (`docs/results/m5_summary.md`,
`docs/results/m5_idle_baseline.txt` shows overruns with no job running at all). The
round trip over the process image had a p99 of 9.4 ms against a 1 ms cycle on the same VM,
which is why the compose setup bridges up to 100 stale plant cycles instead of 1
(`docker/rcs_server.conf`). A few wall-clock tests fail under sanitizers on a loaded machine;
`docs/results/preset_check.md` lists which.

## How it is put together

```
 browser viewer ──WebSocket──> rcs_bridge ──ZeroMQ (msgpack)──> rcs_server ──shared memory──> rcs_plant
                                                                 │ API thread                  MuJoCo arm, drive,
                                                                 │ planner thread (amc)        brake, suction
                                                                 │ RT thread, 1 kHz
                                                                 │ logger thread, /metrics
```

The RT thread never locks or allocates. It talks to the other threads through SPSC rings
(`include/rcs/lockfree/spsc_ring.hpp`) and seqlocks (`include/rcs/lockfree/seqlock.hpp`):
commands and trajectory chunks come in, state snapshots and log records go out. The API thread
answers `BUSY` at once when the command queue is full instead of blocking.

| directory | contents |
|---|---|
| `include/rcs/rt`, `src/rt` | RT thread, clock, timing stats, allocation guard |
| `include/rcs/lockfree` | SPSC ring, seqlock |
| `include/rcs/control`, `safety`, `motion` | control cycle, state machine, watchdog, stop generator, trajectory stream |
| `include/rcs/fieldbus`, `plant`, `driver` | process image, shared-memory driver, plant process, fake driver |
| `include/rcs/api` | protocol, codec, validation, server, client |
| `include/rcs/jobs` | job planner, queue, computed-torque tracker, API backend |
| `include/rcs/obs` | binary logger, metrics, `/metrics` HTTP |
| `include/rcs/bridge` | WebSocket, JSON, live viewer protocol |
| `apps/` | `rcs_server`, `rcs_plant`, `rcs_bridge`, `rcs_cli`, `rcs_loadgen`, `rcs_api_demo` |
| `bench/`, `docs/results/` | benchmarks and their saved results |

## Building and running

Everything builds and runs in one Linux dev image (Ubuntu 24.04, gcc 13, clang 18, MuJoCo 4.1.0,
ZeroMQ, msgpack). The image is defined in `docker/Dockerfile`.

```bash
docker build -t robotics-dev:mujoco-4.1.0 docker/
scripts/dev.sh "cmake --preset dev && cmake --build --preset dev && scripts/run_tests.sh dev"
```

`scripts/dev.sh` runs a command in that image with `SYS_NICE`, `rtprio` and `memlock` set, and
mounts this checkout and a sibling `arm-motion-control` checkout under `/ws`. Build trees go to
the Docker volume `robotics-build`, not into the repo. The presets are `dev`, `release`, `asan`,
`tsan`, `clang-dev` and `fuzz` (`CMakePresets.json`), all with warnings as errors.
`scripts/run_tests.sh` runs the tests in two steps: the normal tests in parallel, then the tests
labelled `timing` one at a time.

The plant, the job pipeline and the kitchen need amc. CMake fetches it with FetchContent at the
commit pinned in `CMakeLists.txt`. With `RCS_WITH_AMC=OFF` the rest builds and runs on the
`FakeDriver`.

To run the whole stack (plant, server and bridge):

```bash
docker compose -f docker/compose.yml --profile demo up
# then open the amc viewer with ?live=ws://localhost:8765
# metrics: curl http://localhost:9100/metrics (server), :9101 (bridge)
```

The kitchen helper uses the same stack with other settings:

```bash
docker compose -f docker/compose.yml --env-file docker/kitchen.env --profile demo up -d
```

The `job` profile runs one kitchen job from the Python client and exits.

## Known limitations

- There is no real hardware. The "drive" is a MuJoCo simulation in a second process, and the
  fieldbus is shared memory on one machine.
- All numbers come from a non-real-time kernel in a VM. The PREEMPT_RT targets in
  `docs/results/jitter/summary.md` (max under 100 µs, p99.9 under 50 µs) have not been checked
  on a real-time kernel.
- The controlled stop is a joint-space ramp. It does not yet slow down along the planned
  Cartesian path (`include/rcs/safety/stop_generator.hpp`).
- `MoveL` is rejected by `rcs_server`, `SetPayload` is accepted but not used, and there is no API
  query for a job's status; the server writes a job report file instead (`docs/protocol.md`).
- The compose setup uses the dev image for every service.
