# Replay of rcs_server.rcslog

- records: 13987 x 336 B, cycles 0..13986, span 14.011 s, period 1 ms
- logger drops (cycle gaps): 0
- missed periods (skipped after overruns): 25
- overrun cycles: 20; heartbeat-expired cycles: 2; driver read/write errors: 0/0
- wake-up latency us: p50 39.2, p99 166.5, p99.9 1143.9, max 2407.5
- cycle duration us: p50 1.5, p99 4.5, p99.9 29.6, max 197.9
- tracking error while Moving, rad: max 0.00432, p99 0.00030
- run settings: app=rcs_server 0.1.0 (Release), heartbeat_timeout_ns=100000000, overrun_fault_limit=5, demo=1

| state | time (s) |
|---|---:|
| Idle | 2.886 |
| Moving | 9.342 |
| Stopping | 0.756 |
| EStop | 0.830 |
| Recovering | 0.198 |

Transitions, from the per-cycle records: several transitions in one cycle (Idle ->
Planning -> Moving when a jog is accepted) show as one row, with the last event.

| t (s) | cycle | from | to | event |
|---:|---:|---|---|---|
| 0.306 | 306 | Idle | Moving | PlanReady |
| 1.283 | 1282 | Moving | Idle | MotionDone |
| 1.285 | 1284 | Idle | Moving | PlanReady |
| 2.262 | 2261 | Moving | Idle | MotionDone |
| 2.569 | 2567 | Idle | Moving | PlanReady |
| 3.276 | 3266 | Moving | Stopping | HeartbeatLost |
| 3.465 | 3455 | Stopping | Idle | StopComplete |
| 3.772 | 3761 | Idle | Moving | PlanReady |
| 4.388 | 4377 | Moving | EStop | EStopPressed |
| 4.803 | 4792 | EStop | Recovering | Reset |
| 4.902 | 4891 | Recovering | Idle | RecoveryDone |
| 5.207 | 5196 | Idle | Moving | PlanReady |
| 5.622 | 5611 | Moving | Stopping | StopRequested |
| 5.811 | 5800 | Stopping | Idle | StopComplete |
| 6.118 | 6106 | Idle | Moving | PlanReady |
| 7.095 | 7083 | Moving | Idle | MotionDone |
| 7.099 | 7087 | Idle | Moving | PlanReady |
| 8.076 | 8063 | Moving | Idle | MotionDone |
| 8.384 | 8371 | Idle | Moving | PlanReady |
| 9.091 | 9078 | Moving | Stopping | HeartbeatLost |
| 9.280 | 9267 | Stopping | Idle | StopComplete |
| 9.587 | 9571 | Idle | Moving | PlanReady |
| 10.207 | 10182 | Moving | EStop | EStopPressed |
| 10.622 | 10597 | EStop | Recovering | Reset |
| 10.721 | 10696 | Recovering | Idle | RecoveryDone |
| 11.026 | 11001 | Idle | Moving | PlanReady |
| 11.441 | 11416 | Moving | Stopping | StopRequested |
| 11.630 | 11605 | Stopping | Idle | StopComplete |
| 11.937 | 11912 | Idle | Moving | PlanReady |
| 12.914 | 12889 | Moving | Idle | MotionDone |
| 12.918 | 12893 | Idle | Moving | PlanReady |
| 13.895 | 13870 | Moving | Idle | MotionDone |
