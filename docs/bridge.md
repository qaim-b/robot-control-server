# rcs_bridge: the live viewer bridge

`rcs_bridge` lets one browser tab watch the arm move and drive it. It is a separate process with
two sides:

- a **client of the controller API** (docs/protocol.md): two DEALER sockets on the ROUTER for
  requests, one SUB socket on the PUB state stream;
- a **WebSocket server** for the browser viewer's live mode, speaking `amc-live` version 1 as
  specified in the viewer's `viewer/FORMAT.md`, section 3.

```
 browser viewer(s) ──WebSocket :8765──> rcs_bridge ──DEALER (commands)──> API ROUTER :5555
   hello/state/status/event/ack/error      │        ──DEALER (estop)─────>
   <── command send_job/stop/estop/reset   │        <──SUB──────────────── API PUB :5556 (250 Hz)
                                           └── /metrics :9101 (Prometheus)
```

Since M5 the controller behind the demo is `rcs_server` on the MuJoCo plant (`rcs_plant`): a
`send_job` runs a real planned pick-and-place, and the items move in the viewer. `rcs_api_demo`
(the API on `StubRobot`) still works behind the bridge and is what the bridge's own integration
tests use. The bridge talks to either through the same API.

## Running the demo stack

With Docker (the `demo` profile of `docker/compose.yml`: plant, server and bridge; the first
start builds the release binaries):

```bash
docker compose -f docker/compose.yml --profile demo up
# browser, hosted viewer:   https://arm-motion-control.vercel.app/?live=ws://localhost:8765
#   or the amc viewer:      cd viewer && npm run dev, then http://localhost:5173/?live=ws://localhost:8765
# metrics:                  curl http://localhost:9101/metrics   (rcs_server: :9100)
```

The bridge accepts pages from localhost and from `https://arm-motion-control.vercel.app`
(`--allow-origin`); the hosted page may connect to `ws://localhost` because browsers treat
localhost as a secure context. Pick an item and **Send job**: the server plans the item's
pick-and-place in the kitchen as it is now, and the arm and the item move. Items already on a
shelf are skipped; restart the plant (`docker compose ... restart plant server`) to put them
back on the counter.

To check a running stack without a browser: `python3 bench/jobs/check_m5_demo.py` (the hosted
viewer's Origin, hello with the item bodies, states, a whole job, an emergency stop mid-motion,
reset, metrics; `docs/results/m5_demo_check.txt`). The M4-era checker for the stub robot is
`bench/bridge/check_demo_stack.py`.

`RCS_BRIDGE_ARGS` passes extra flags, e.g. `--allow-origin http://192.168.1.20:5173` when the
viewer is served from another machine.

Without Compose, in the dev container (`scripts/dev.sh`), from a built tree:

```bash
B=/ws/build/robot-control-server/release
$B/apps/rcs_plant/rcs_plant --boxes 8 --server-tolerance 100 &
$B/apps/rcs_server/rcs_server --driver shm --stale-tolerance 100 --heartbeat-timeout-ms 500 \
  --api-router tcp://127.0.0.1:5555 --api-pub tcp://127.0.0.1:5556 &
$B/src/bridge/rcs_bridge --api tcp://127.0.0.1:5555 --state tcp://127.0.0.1:5556 --item-poses \
  --items milk_carton_00,porridge_oats_01,milk_carton_02,rice_bag_03,cracker_box_04,cracker_box_05,coffee_bag_06,cracker_box_07
```

(or `rcs_api_demo --router tcp://127.0.0.1:5555 --pub tcp://127.0.0.1:5556` instead of the
plant and the server, with the default `box_00..box_11` items and no `--item-poses`).

`rcs_bridge --help` lists every flag. The useful ones: `--port` (default 8765, 0 = any free
port), `--items` (the scene's pickable items, default `box_00..box_11`; the index is the API's
`box_id`), `--item-poses` (stream the items' poses from the controller, see below),
`--heartbeat-ms` (100, 0 = off), `--scene` (the bundle URL sent in `hello`), `--stream-hz` (60),
`--status-hz` (5), `--allow-origin` (repeatable, `*` = any), `--sndbuf` (per-viewer socket send
buffer), `--metrics-port` (9101, -1 = off).

The 3-minute demo: open the viewer, see the arm at home and the plots running; pick an item and
click **Send job**: after a short planning pause the arm moves in 3D, picks the item up by
suction and puts it on a shelf, and q/qd/tau move in the plots; the status panel says `moving`
with the job id. Send another and click **Emergency stop** while it moves: the ack is back in
milliseconds, a stop marker appears on the timeline, the arm holds (an item on the cup stays
there), the status says `estop`, and Send job is refused (`rejected`) until **Reset**.

## Design

### One thread, one poll loop (`src/bridge/bridge.cpp:Bridge::run`)

Everything happens on one thread in one `zmq_poll` over: the SUB socket, both DEALERs, the
listening socket, every viewer's socket, an eventfd for `stop()`, and the app's signalfd. The
poll timeout is the next timer deadline (stream tick, status tick, request retry, handshake or
close timeout), so an idle bridge sleeps. Each pass, in this order:

1. read every readable viewer (complete messages are collected into one batch);
2. hand the batch to the Translator: **emergency stops in it are handled before anything else**;
3. take emergency-stop replies, then command replies;
4. take states (all queued ones; only the newest matters);
5. accept new connections (over `--max-viewers` they get an HTTP 503);
6. write pending output to sockets that are writable;
7. run the timers; drop closed connections.

Nothing in a pass blocks. Viewer sockets are non-blocking; ZeroMQ sends use `ZMQ_DONTWAIT` and
the DEALERs have `ZMQ_IMMEDIATE`, so a request to a controller that is not connected is refused
at once (the viewer gets `unavailable`) instead of being queued for a controller that may come
back much later and then execute a stale emergency stop or job.

The only other thread is the metrics exporter (`rcs/obs` `MetricsHttpServer`), which reads
relaxed atomics and never touches the loop's state.

Why not a thread per viewer, or an async library? The bridge's work per message is tiny (parse a
command, build a JSON string); the cost is in waiting, and one poll loop waits on everything at
once without locks. A single thread also makes the ordering rules (emergency stop first, one
answer per command) trivial to state and to test.

### The Translator (`src/bridge/translator.cpp`)

All protocol logic lives in `Translator`, which has no sockets, threads or clocks: the loop feeds
it (`on_viewer_messages`, `on_state`, `on_reply`, `on_tick`) and gives it a sink to write to. So
every rule below is unit-tested with a fake sink and a hand-driven clock
(`tests/bridge/test_translator.cpp`).

**Streaming.** States arrive at the API's publish rate (250 Hz). The Translator keeps only the
newest one. On a 60 Hz timer (FORMAT.md: "60 Hz is plenty") it runs forward kinematics and sends
one `state` message if a new sample came in since the last one. FK runs once per frame for all
viewers, and the frame is encoded once and the same bytes queued to every viewer.

**Forward kinematics** (`src/bridge/kinematics.cpp`). The viewer does no robot maths: each
`state` must carry the world pose of every moving body. The API streams joint positions only, so
the bridge computes poses for the 7 moving bodies of the UR5e + suction tool model
(`arm-motion-control/models/ur5e_torque.xml`, base rotated by pi about z as in `cell.xml`),
composed exactly as MuJoCo composes its body tree. It matches MuJoCo 4.1.0's `mj_kinematics` to
round-off on 64 configurations (unit test), and the viewer's own recorded bundle to float32
precision over 181 frames (`docs/results/bridge/fk_bundle_check.txt`). Since `q` and `-q` are the
same rotation, each body's quaternion sign is kept continuous from frame to frame, so a viewer
can interpolate between frames as it does with the recorded bundles.

**Timeline.** `t` is the controller's own sample time (`timestamp_ns`) minus the first sample's,
so every viewer shares one timeline starting near 0, and the plots show controller time, not
network arrival time. If the controller restarts (its sequence goes back), the timeline starts
again at 0 and the viewer, seeing `t` go backwards, clears its history (FORMAT.md 3.1).

**Commands.** The bridge checks the viewer rules (FORMAT.md 3.2) against the newest state before
it involves the controller, and the controller still has the last word:

| cmd | bridge check (newest state) | API request | channel |
|---|---|---|---|
| `send_job` | item is in `hello.items` (else `invalid_argument`); `idle` and no job of ours just accepted (else `busy` while a job runs, `rejected` in estop/fault) | `PickPlace{box_id}` | commands |
| `stop` | `planning`, `moving` or a job of ours accepted (else `rejected`) | `Stop` | commands |
| `estop` | none: never gated | `EStop` | **estop** |
| `reset` | `idle`: no-op ack; `estop`/`fault` with every \|qd\| <= 0.01 rad/s: forwarded; otherwise `rejected` | `Reset` | commands |

Controller error codes map to viewer codes: `BUSY` -> `busy`, `INVALID_ARGUMENT` ->
`invalid_argument`, `REJECTED` -> `rejected` (with the controller's message), anything else ->
`internal`. A request without a reply within 400 ms is resent with the **same bytes and id**, up
to 3 sends; the API's idempotency cache answers a duplicate from memory, so a retried job never
runs twice. After the third, the viewer gets `unavailable`: 1.2 s in all, inside the viewer's 3 s
command timeout. Every command gets exactly one answer (checked by the fuzz target for arbitrary
input, and by the unit tests for each path).

### Emergency stop takes the fastest path

- **Its own socket.** EStop goes out on a second DEALER connection to the ROUTER. It never waits
  behind a job request in a ZeroMQ queue or a TCP send buffer.
- **First in every batch.** If one read of the viewers yields `send_job, stop, estop`, the estop
  is sent first.
- **Never gated.** No state check, no "unavailable because stale": if the controller is
  connected, the EStop goes out. (If it is not connected, `ZMQ_IMMEDIATE` refuses the send and
  the viewer learns that at once.)
- **Coalesced.** An EStop already waiting for its reply absorbs later ones; its one reply acks
  them all. Pressing the button ten times sends one request.
- **Measured.** `rcs_bridge_command_latency_seconds{cmd="estop"}` is the time from the viewer's
  message being read to the ack being queued (bridge + API round trip). In the end-to-end test
  the viewer-side round trip (send to ack received) is about 1 ms on loopback.

### Slow viewers (`src/bridge/viewer_connection.cpp`)

A viewer on a bad network must not slow the loop or the other viewers, and must not make the
bridge's memory grow.

- Every message is written to the socket at once; what the kernel does not take stays in that
  connection's backlog and goes out on POLLOUT. The kernel buffer is capped with `SO_SNDBUF`
  (64 KiB by default; autotuning could otherwise grow it to megabytes, i.e. many seconds of
  stale frames).
- **Stream messages** (`state`, periodic `status`) are skipped while the backlog is not empty.
  A viewer that falls behind therefore holds at most one partly sent frame in user space, and
  gets the newest state when it catches up, not a queue of old ones. Skips are counted in
  `rcs_bridge_frames_dropped_total`, and the viewer can see them as jumps in `state.seq`.
- **Reliable messages** (`hello`, `ack`, `error`, `event`, `status` on change, pong, close) are
  never skipped. They are small and rare, so they queue, up to 1 MiB; a viewer whose backlog
  passes that has stopped reading and is disconnected
  (`rcs_bridge_viewers_disconnected_slow_total`).

The trade-off: a slow viewer sees a lower frame rate rather than a delayed one. For a live
monitor that is the right way round: the operator must see where the arm is *now*.

### WebSocket (RFC 6455), written here

`src/bridge/ws_frame.cpp` and `ws_handshake.cpp` implement the server side of RFC 6455 with no
extensions and no subprotocols, because the bridge needs a small, strict subset and an
external library would be most of the attack surface:

- handshake: `GET` + HTTP/1.1, `Upgrade: websocket`, `Connection: Upgrade` (token lists,
  case-insensitive), a `Sec-WebSocket-Key` that is base64 of exactly 16 bytes, version 13;
  `Sec-WebSocket-Accept` = base64(SHA-1(key + GUID)) with SHA-1 from libcrypto (OpenSSL 3, already
  in the image). Refusals get the right status: 400, 403 (origin), 405, 426 (with
  `Sec-WebSocket-Version: 13`), 431 (head over 8 KiB), 505.
- frames: client frames must be masked, RSV bits clear, known opcodes, minimal length encoding;
  control frames at most 125 bytes and unfragmented, interleaved with fragments; text checked as
  UTF-8 across fragment boundaries (close 1007 on failure); messages over 16 KiB closed with 1009
  as soon as the header says so, before the payload arrives; close codes checked (1002 on an
  invalid one).
- closing: the peer's Close is echoed with its code; on a protocol error the bridge sends Close
  with the error code; then it half-closes (`shutdown(SHUT_WR)`) and reads until the peer
  closes or 1 s passes, so the last frames are not lost to a TCP reset. On SIGTERM every viewer
  gets Close 1001 (going away).
- **Origin check.** Browsers let any web page open a WebSocket to `localhost`, so without a
  check any site the operator visits could press Send job (cross-site WebSocket hijacking). By
  default only pages from loopback hosts (`localhost`, `127.0.0.1`, `[::1]`, any port) are
  accepted; others need `--allow-origin`. A missing Origin (non-browser clients) is allowed.

Tested against the RFC's own examples (the handshake of section 1.3, the frames of section 5.7),
RFC 4648 base64 vectors and FIPS 180 SHA-1 vectors, a table of protocol violations with their
close codes, byte-at-a-time feeding, and a libFuzzer target (below).

## Schema decisions

FORMAT.md section 3 leaves a few things open. What the bridge does, and why. All additions are
new fields or new values, which FORMAT.md's version rules allow (readers ignore what they do not
know), so the viewer needs no change for any of them.

1. **`state.seq` (added).** The controller's sample counter, strictly increasing on the stream.
   It makes gaps (frames skipped for a slow viewer) visible and gives tests something exact to
   check.
2. **`status.state: "offline"` (new value).** When no state has arrived for 1 s, the status says
   `offline`, with `fault` naming the endpoint ("no state from the controller (tcp://...)"). The
   viewer shows unknown states as they are. Commands are then refused with `unavailable`, except
   `estop`, which is still tried.
3. **Error codes `unavailable` and `internal` (new values).** `unavailable`: the controller did
   not answer (after retries) or is not connected. `internal`: the controller answered with an
   error a correct bridge should never cause (`MALFORMED`, `UNKNOWN_COMMAND`, ...). Neither fits
   the five FORMAT.md codes, and folding them into `rejected` would tell the operator the robot
   refused, when in fact the link failed.
4. **`job.progress: null`.** The API does not report job progress (docs/protocol.md has no such
   field), and a made-up number would be worse than none. The viewer currently draws `null` as
   0%; it could hide the bar instead (noted for the viewer's owner).
5. **No `loop` in `status`.** The API carries no loop statistics; the field is optional in the
   viewer. `rcs_server` serves the API since M5 but its state messages carry no loop timing
   (it is on its /metrics); once they do, the bridge can pass it through.
6. **`job.item` for jobs this bridge did not send** is `"another client's job"` (a job from
   `rcs_cli` or the Python client shows up in the state stream with only an id). Job ids are
   `"J<api job id>"`.
7. **`job.phase`** comes from the controller mode: `Planning`, `Moving`, `Stopping`, `Braking`
   (estop), `Faulted`, `Recovering`.
8. **Events.** A `stop` event goes out when the controller **accepts** a stop or emergency stop
   (not when the viewer asks, and not for a rejected one), stamped with the controller time at
   which the bridge sent the command (newest sample's time + time since it arrived), because the
   viewer measures stopping time and distance from that moment. An emergency stop while already in
   `estop` is acked without a second event. An ESTOP or FAULT the bridge did not cause (e.g. a
   hardware button, or another API client) also produces an event ("Emergency stop (not sent from
   a viewer)", "Fault, code N").
9. **Which bodies are streamed.** The 7 moving bodies of the arm and tool, and with
   `--item-poses` (M5) the items after them: `hello.bodies` lists the `--items` names after the
   arm's, and each `state` appends their poses from the controller state's `items` (the plant's
   scene, docs/protocol.md section 6), in the same order. FORMAT.md 3.1 already allows any
   bundle body in `bodies`, so this needed no protocol change. A state with fewer item poses
   than that (a controller without a scene) is not streamed but counted
   (`rcs_bridge_states_without_items_total`), because the viewer would drop a message with the
   wrong number of poses anyway. Item quaternions keep a continuous sign like the arm's.
   Without `--item-poses` (the stub robot does not move its boxes) bodies not listed stay at
   the bundle's pose.
10. **`send_job` while a job is running is `busy`; in `estop`/`fault` it is `rejected`.**
    FORMAT.md: busy = "a job is running", rejected = "not allowed in this state".
11. **`stop` when idle is `rejected`** ("nothing to stop"); FORMAT.md accepts it in `planning`
    and `moving` only.
12. **Channel limits.** `q` limits are the API's own validation limits (the model's `jnt_range`);
    `tau` limits are the model's motor `ctrlrange` (150/150/150/28/28/28 N m); both name their
    source in `hello`.
13. **Heartbeat (M5).** `rcs_server` stops a job when no client has pinged for its heartbeat
   timeout (the M6 watchdog). A viewer has no such message, so the bridge pings for its
   viewers: one `Ping` every `--heartbeat-ms` (100) while at least one viewer is connected,
   none when the last one has gone. Closing the browser therefore stops the job it started
   (within the server's timeout, 500 ms in the compose configuration), as a dead-man switch
   should; with a viewer open, a job sent by another client is also kept alive. Pings use ids
   from 2^62 up so their replies never match a viewer command, are never retried, and are
   counted (`rcs_bridge_heartbeats_sent_total`, `rcs_bridge_heartbeat_replies_total`).

## Metrics

On `--metrics-port` (default 9101), in the existing registry and exporter (`rcs/obs`):

| series | meaning |
|---|---|
| `rcs_bridge_viewers` | open WebSocket connections |
| `rcs_bridge_viewer_connections_total`, `rcs_bridge_handshakes_rejected_total` | handshakes accepted / refused with an HTTP error |
| `rcs_bridge_frames_sent_total{class="stream"\|"reliable"}` | frames queued to viewers |
| `rcs_bridge_frames_dropped_total` | stream frames skipped for a viewer that was behind |
| `rcs_bridge_viewers_disconnected_slow_total` | viewers cut off for not reading |
| `rcs_bridge_command_latency_seconds{cmd}` | viewer message read -> answer queued, for commands that went to the controller (histogram) |
| `rcs_bridge_commands_total{cmd,result="ack"\|"error"}` | answers by command and outcome |
| `rcs_bridge_api_states_received_total`, `rcs_bridge_states_streamed_total` | states in from the API / frames built for viewers |
| `rcs_bridge_api_request_retries_total`, `rcs_bridge_api_request_timeouts_total`, `rcs_bridge_api_send_failures_total`, `rcs_bridge_api_stale_replies_total` | the controller link |
| `rcs_bridge_heartbeats_sent_total`, `rcs_bridge_heartbeat_replies_total` | the heartbeat Pings (M5) |
| `rcs_bridge_states_without_items_total` | states not streamed for lack of item poses (`--item-poses`) |

## Testing

| what | where |
|---|---|
| RFC vectors, handshake, frames, protocol violations, UTF-8 | `tests/bridge/test_ws.cpp` |
| JSON parser and writer | `tests/bridge/test_json.cpp` |
| message shapes, command parsing | `tests/bridge/test_live_protocol.cpp` |
| FK vs MuJoCo | `tests/bridge/test_kinematics.cpp` + `data/fk_mujoco.csv` |
| every Translator rule (fake sink and clock) | `tests/bridge/test_translator.cpp` |
| connection state machine, slow viewer, lingering close (socket pairs) | `tests/bridge/test_viewer_connection.cpp` |
| fuzz properties over the seed corpus | `tests/bridge/test_fuzz_seeds.cpp` |
| real processes: rcs_api_demo + rcs_bridge + WebSocket clients | `tests/bridge/bridge_e2e.py` (`integration.bridge_e2e`, `integration.bridge_slow_viewer`) |
| the M5 demo stack (plant, rcs_server, bridge) from the host, hosted viewer's Origin | `bench/jobs/check_m5_demo.py` -> `docs/results/m5_demo_check.txt` |
| fuzzing (libFuzzer, ASan + UBSan) | `tests/bridge/fuzz/fuzz_ws.cpp`, `bench/bridge/run_fuzz.sh` |

Results are in `docs/results/bridge/`: `presets.txt` (every preset), `e2e_release.txt` and
`slow_viewer_release.txt` (the two integration checks with their numbers), `fuzz.txt` (120 s,
474k inputs, no crash), `compose_demo.txt` (the demo stack from the host),
`fk_bundle_check.txt` (FK reference vs the viewer's recording). The learning note is
`docs/notes/bridge-live-viewer.md`.

## Known limits

- One process serves one controller; the item list is configured (`--items`), not read from
  the scene bundle or the controller, so it must match the server's kitchen (seed 0 in compose).
- The heartbeat is per bridge, not per viewer: any connected viewer keeps any job alive.
- No TLS (`wss://`): run it on the cell network or behind a reverse proxy that terminates TLS.
- No authentication beyond the Origin check: anyone who can reach port 8765 from a non-browser
  client can send commands, as anyone who can reach the API's port can today.
