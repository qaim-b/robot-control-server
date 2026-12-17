# robot-control-server API protocol (schema version 1)

This is the wire protocol between the controller server and its clients. The server implementation
is in `src/api/` (`codec.cpp` is the authoritative encoder/decoder), and the clients are
`clients/python/rcs_client`, `include/rcs/api/client.hpp` and `rcs_cli`.

## 1. Transport

| Socket on the server | Default endpoint | Pattern | Purpose |
|---|---|---|---|
| ROUTER | `tcp://*:5555` | request/reply, asynchronous | commands and queries |
| PUB | `tcp://*:5556` | publish/subscribe | robot state stream, 250 Hz by default |

- **Requests.** Clients use a DEALER socket and send one frame, the msgpack request. The server
  answers with one frame. REQ sockets also work (REQ adds an empty delimiter frame, and the server
  echoes it back). A client may keep several requests in flight on one DEALER socket and match the
  replies by `id`.
- **Client identity.** The ZeroMQ routing id identifies the client. Clients should set
  `ZMQ_ROUTING_ID` to a stable value that is unique per client instance (the Python client uses
  `rcs-py-<16 hex>`, the C++ client `rcs-cpp-<16 hex>`). Routing ids must not start with a zero
  byte, which is reserved for ids that ZeroMQ generates itself. The server sets
  `ZMQ_ROUTER_HANDOVER`, so a client that reconnects with the same routing id takes over its old
  connection and keeps its idempotency key (section 5).
- **Frames.** After the routing id, the server accepts exactly `[payload]` or `["", payload]`. Any
  other layout is answered with `MALFORMED`.
- **Size limit.** Requests over 64 KiB are refused by the transport (`ZMQ_MAXMSGSIZE`, which
  disconnects the peer). The decoder also enforces this limit, plus: arrays of at most 256
  elements, maps of at most 64 entries, strings and binaries of at most 1024 bytes, and nesting at
  most 8 levels deep. A request over any limit gets `MALFORMED`.
- **No `Subscribe` command.** To receive state, connect a normal ZeroMQ SUB socket to the PUB
  endpoint and subscribe to the empty prefix `""`. Every state message is a single frame. With
  `ZMQ_CONFLATE=1` on the SUB socket, ZeroMQ keeps only the newest message, so a slow reader
  always gets the latest state instead of a backlog. This is the default in both clients.
  `ZMQ_CONFLATE` only works with single-frame messages, which is one reason the stream uses one
  frame.

## 2. Encoding

- Every message is one msgpack **map with string keys**. Strings are UTF-8 (msgpack `str`).
- Numbers: any field documented as `float` also accepts msgpack integers, so `0` and `1` from
  Python are fine. `uint` fields need a non-negative msgpack integer. In the other direction the
  server and the C++ client always write a `float` as msgpack float64 (`0xcb`), even when the
  value is integral, so a reader sees exactly one wire type per field.
- Unknown keys are ignored, so newer clients can send optional fields to older servers. If a key
  appears twice, the request is `MALFORMED`.
- Joint vectors are arrays of exactly 6 floats, in radians (or rad/s, or N·m). Joint order is
  shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3 (UR5e).

## 3. Request

| Key | Type | Required | Meaning |
|---|---|---|---|
| `schema_version` | uint | yes | must be in the supported range, currently `1..1` |
| `id` | uint64 | yes | chosen by the client. Unique per client within the TTL; see section 5 |
| `cmd` | str | yes | command name (case-sensitive), see the table below |
| `args` | map or nil | no | command arguments. May be absent, or nil, for commands without arguments |

Example (`MoveJ`), shown as JSON:

```json
{"schema_version": 1, "id": 17, "cmd": "MoveJ",
 "args": {"q": [0.1, -1.2, 1.4, -0.3, 0.2, 0.0], "speed_scale": 0.5}}
```

### Commands

| `cmd` | `args` | Effect | `result` on OK |
|---|---|---|---|
| `MoveJ` | `q`: float[6] rad; `speed_scale`: float in (0, 1] | queue a joint-space move | `{"job_id": uint}` |
| `MoveL` | `pose`: `{"position": float[3] m, "orientation": float[4] (w, x, y, z), unit quaternion}`; `speed_scale`: float in (0, 1] | queue a straight-line tool move. `rcs_server` answers `REJECTED`: its job pipeline (M5) plans joint-space and pick-and-place jobs only | `{"job_id": uint}` |
| `PickPlace` | `box_id`: uint in [0, `num_boxes`) | queue a pick-and-place of one item (box) | `{"job_id": uint}` |
| `RunJob` | `box_ids`: uint[1..64], each in [0, `num_boxes`), no duplicates | queue one pick-and-place job over these items. `rcs_server` puts all of them away in one job but chooses the order itself (amc's sequencer: tallest first, deferring an item it cannot plan yet), see below | `{"job_id": uint}` |
| `Stop` | none | controlled stop: drop queued motions; every joint decelerates within its limits so that all stop together (a joint-space stop from the current state, not yet along the planned path: `docs/notes/M6-safety.md`) | `{}` |
| `EStop` | none | emergency stop: immediate brake, latched until `Reset`. Never `BUSY` | `{}` |
| `Reset` | none | clear a fault or the EStop latch | `{}` |
| `SetPayload` | `mass`: float kg in [0, 5]; `com`: float[3] m, \|com\| ≤ 0.5 | set the payload on the flange. `rcs_server` accepts and keeps it but does not use it: its planner and controller put each held item's own mass and inertia on the tool at the grasp and remove it at the release | `{}` |
| `GetState` | none | read the current state | `{"state": <state map>}` |
| `Ping` | none | liveness check and heartbeat: every `Ping` feeds the motion watchdog (M5), so a client that runs a job pings faster than the server's heartbeat timeout (100 ms by default; the demo uses 500 ms) | `{"server_time_ns": uint}` (server CLOCK_MONOTONIC) |

### Validation (answered with `INVALID_ARGUMENT`, and the command never reaches the robot)

- Every float must be finite: NaN and ±Inf are rejected.
- `MoveJ.q[i]` must be inside the joint limits: ±6.28319 rad for every joint except the elbow
  (`q[2]`), which has ±3.1415 rad. These are the UR5e limits from
  `arm-motion-control/models/ur5e_torque.xml`.
- `speed_scale` must be in (0, 1].
- `MoveL.pose.position` must be within 1.0 m of the base, and `| |orientation| − 1 |` must be at
  most 1e-3.
- Box ids must be in [0, `num_boxes`): 12 by default (the stub robot of `rcs_api_demo`);
  `rcs_server` sets it to its kitchen's item count (`--items`, 8). `RunJob` lists must be
  non-empty, have at most 64 entries and no duplicates.
- `SetPayload`: 0 ≤ mass ≤ 5 kg, and \|com\| ≤ 0.5 m.

The message names the field, for example `args.q[2] = 3.5 rad is outside [-3.1415, 3.1415]`.
The limits are `ValidationLimits` in `include/rcs/api/validation.hpp` and can be configured on the
server.

### Jobs on `rcs_server` (M5)

`rcs_server` (with arm-motion-control, `docs/notes/M5-job-pipeline.md`) turns `MoveJ`,
`PickPlace` and `RunJob` into jobs for its planner thread:

- **Accepted** (`OK`, `job_id`): the job is queued. The queue holds 4 jobs behind the running
  one; a fifth gets `BUSY`. Motion commands are `REJECTED` in `FAULT` and `ESTOP` ("Reset
  first") and in `STOPPING` and `RECOVERING` ("try again when it is Idle").
- **Running**: the state stream's `job_id` is the job's id from the moment the controller takes
  it (`PLANNING`) until it ends; `mode` is `PLANNING` while the path is planned (whole job at
  once), then `MOVING` for every motion, hold and suction switch, including the short waits
  between motions when the planner is behind.
- **Ended**: `job_id` returns to 0 and `mode` to `IDLE` (or `STOPPING`, `FAULT`, `ESTOP` if the
  job was stopped). The outcome (done, failed with a reason, aborted) is in the server's log and
  its job report (`--job-report`); the API has no job-status query yet.
- **Items**: an item that is no longer on the counter (put away earlier, or moved) is skipped.
  A job that starts with an item on the suction cup (left there by an EStop) fails; restart
  the plant to reset the kitchen.
- **Heartbeat**: while a job runs, some client must `Ping` faster than the server's heartbeat
  timeout, or the controller does a controlled stop and the job is aborted (M6 watchdog). Any
  client's `Ping` counts.
- `Stop` and `EStop` also drop the queued jobs and cancel the running one.

## 4. Reply

| Key | Type | Meaning |
|---|---|---|
| `schema_version` | uint | the server's version (currently 1) |
| `id` | uint64 or nil | the request's `id`. nil only if the request was too broken to read an id |
| `code` | uint | error code, see below. `0` = OK |
| `message` | str | human-readable detail. Empty on success |
| `result` | map | command-specific (table above). `{}` when there is nothing to return, and always `{}` when `code != 0` |

### Error codes

| Code | Name | Meaning | Executed? | Retry? |
|---|---|---|---|---|
| 0 | `OK` | done, or accepted into the queue | yes | — |
| 1 | `BUSY` | the robot's bounded command queue is full. Returned immediately; the server never blocks | **no** | yes, later. The same `id` is fine because `BUSY` is not cached |
| 2 | `INVALID_ARGUMENT` | `args` has the wrong type or shape, or fails validation (NaN, joint limits, ranges) | no | no, fix the request |
| 3 | `UNKNOWN_COMMAND` | `cmd` is not a command of this schema version | no | no |
| 4 | `BAD_SCHEMA_VERSION` | `schema_version` is missing or outside the supported range | no | no, upgrade the client or server |
| 5 | `MALFORMED` | not msgpack, not a map, missing or mistyped `id`/`cmd`, a duplicate key, trailing bytes, over a size limit, or wrong frame layout | no | no |
| 6 | `REJECTED` | the robot refused in its current state, for example motion while EStop is latched. `message` says why | no | after fixing the state (for example `Reset`) **with a new id**, because this reply is cached |
| 7 | `ID_REUSED` | this client already used this `id` within the TTL for a *different* request | no | use a new id |
| 8 | `INTERNAL` | unexpected server failure (a bug) | unknown | with care |

Checks run in this order: parse → `id` → `schema_version` → `cmd` → `args` structure →
idempotency cache → validation → robot. A reply to a request whose `id` could not be read has
`id: nil`.

## 5. Request ids, retries and idempotency

The **idempotency key** is the pair (client routing id, request `id`). The server keeps a reply
cache in `include/rcs/api/idempotency_cache.hpp`:

- When a motion or control command (`MoveJ`, `MoveL`, `PickPlace`, `RunJob`, `Stop`, `EStop`,
  `Reset`, `SetPayload`) gets a definitive answer (`OK` or `REJECTED`), the encoded reply is
  stored under its key, together with a 64-bit FNV-1a hash of the request bytes.
- A request whose key is in the cache **is not executed again**. If the bytes hash the same, the
  server returns the stored reply byte for byte. If they differ, it returns `ID_REUSED`.
- These replies are *not* cached, so a retry runs again:
  - `BUSY`, because nothing was executed;
  - validation and parse errors, which are deterministic, so the answer is the same anyway;
  - `GetState` and `Ping`, which are read-only and safe to repeat. A cached `GetState` would
    return stale state, and caching thousands of them per second would push real commands out of
    the cache.
- **Bounds:** at most **4096 entries**. A full cache evicts the least recently used entry. Each
  entry also **expires 60 s after insertion**, whether or not it is used. Both bounds are
  configurable (`IdempotencyCache::Config`). Worst-case memory is roughly 4096 × (key: routing id
  ≤ 255 B + 8 B; reply: 60–150 B; list and hash-map nodes: ~150 B) ≈ 2 MB. This is an estimate
  from the data structure, not a measurement.
- **What the client must do:**
  - Retry by resending the **same bytes** (same `id`) on the **same routing id**. Both clients do
    this.
  - Never reuse an `id` for a different request within 60 s.
  - Pick a fresh routing id per client instance, so a restarted process can never collide with
    its predecessor's cached ids. Both clients do this with a random 64-bit suffix.
- **Guarantee:** a retry that arrives within 60 s of the original, and before 4096 other cached
  commands have pushed the entry out, is executed at most once. After that window a retry would
  run again. A client that retries for longer than 60 s must use a new id and must first check the
  state (`GetState`) itself.

## 6. State stream (PUB)

One frame per message, published at `publish_rate_hz` (default 250 Hz) from a `timerfd`. If the
API thread falls behind (for example because of a long request batch), the missed ticks are
folded into a single message carrying the latest state, rather than a burst of stale copies.

**`sequence` strictly increases.** Every state message has a larger `sequence` than the one
before it on the stream: never the same, never smaller. The server guarantees this itself. On
each tick it reads the latest sample, and if that sample's `sequence` is not greater than the
last one it published, it publishes nothing. This happens when the source has no new sample
yet, for example when two ticks land in the same 1 ms control cycle. The skipped tick is counted
with the folded ticks (`ApiServerStats::publish_ticks_missed`), and the next tick publishes the
latest state.

```json
{"schema_version": 1, "type": "state",
 "state": {"sequence": 123456, "timestamp_ns": 812345678901, "mode": 2, "fault_code": 0,
           "job_id": 17, "q": [...6], "qd": [...6], "tau": [...6]}}
```

| Key in `state` | Type | Meaning |
|---|---|---|
| `sequence` | uint64 | sample counter of the state source: the control-cycle counter (1 kHz) for the real controller, one per sample for the stub backend (`rcs_api_demo`). Strictly increasing on the stream (see above). The step between consecutive messages is not fixed: it is the number of samples the source took in between (about 4 at 1 kHz control and 250 Hz publishing). A larger step than usual means samples were not published (late ticks folded) or this subscriber dropped messages (HWM, conflate) |
| `timestamp_ns` | uint64 | CLOCK_MONOTONIC time of the sample on the server |
| `mode` | uint | 0 IDLE, 1 PLANNING, 2 MOVING, 3 STOPPING, 4 FAULT, 5 ESTOP, 6 RECOVERING |
| `fault_code` | uint32 | 0 = no fault |
| `job_id` | uint64 | job being executed, 0 = none |
| `q`, `qd`, `tau` | float[6] | joint positions [rad], velocities [rad/s], torques [N·m] |
| `items` | float[n][7], optional | M5: each item of the plant's scene, its centre's world pose: x, y, z [m], then the unit quaternion w, x, y, z. Sent only when the server has a scene (`--driver shm`); n ≤ 16, in scenario order |
| `held_item` | int, optional | M5, with `items`: index of the item on the suction cup, -1 = none |

`GetState` returns the same `state` map inside `result`. It reads the source directly and is not
part of the stream's ordering: its `sequence` may equal that of a state message (the same sample).

**Backpressure.** The PUB socket has `ZMQ_SNDHWM` = 64 messages per subscriber and a kernel send
buffer (`SO_SNDBUF`) of 128 KiB. A subscriber that stops reading fills its own queue. After that
the server *drops* messages for that subscriber only, without blocking and without growing memory.
Other subscribers and request handling are not affected. This is measured in
`docs/results/m4_stalled_sub.txt`.

## 7. Versioning policy

- `schema_version` is a single integer. The server accepts requests in
  `[kMinSchemaVersion, kSchemaVersion]` (currently `[1, 1]`) and always replies with its own
  `kSchemaVersion`.
- **No bump (additive):** new optional request fields, new reply or state fields, new commands, new
  error codes, new `mode` values. Old servers ignore unknown fields. Clients must ignore unknown
  reply fields and should treat an unknown `code` as an error. The C++ client maps it to
  `INTERNAL` and puts the raw value in the message; the Python client keeps the int.
- **Bump:** removing or renaming a field, changing a field's type, unit or meaning, or making an
  optional field required. While both versions are in use, the server keeps accepting the old
  version (`kMinSchemaVersion` stays below `kSchemaVersion`) and translates it, and then raises
  `kMinSchemaVersion`.
- Error-code and mode numbers are never reused or renumbered.
