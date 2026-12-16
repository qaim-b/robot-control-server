# M1 jitter results: wake-up latency of the 1 kHz RT loop

- kernel (`uname -a`): `Linux f9df20a06857 6.6.87.2-microsoft-standard-WSL2 #1 SMP PREEMPT_DYNAMIC Thu Jun  5 18:30:46 UTC 2025 x86_64`
- PREEMPT_RT kernel: **NO** — these are **non-real-time** numbers (Docker Desktop / WSL2)
- CPU: 11th Gen Intel(R) Core(TM) i7-11370H @ 3.30GHz, 8 logical CPUs
- build: GNU 13.3.0, Release
- period 1 ms, 60 s per scenario after 1000 warm-up cycles

Wake-up latency = actual wake-up time − scheduled wake-up time (`clock_nanosleep(TIMER_ABSTIME)`). Percentiles are histogram upper bounds (≤ 3.1 % over-estimate); min and max are exact.

| scenario | SCHED_FIFO | pinned | mlock | samples | p50 µs | p99 µs | p99.9 µs | max µs | loop max µs | overruns | page faults after warm-up (minor/major) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Idle | prio 80 | cpu 2 | yes | 60000 | 33.8 | 1245.2 | 5111.8 | 10835.9 | 10233.8 | 716 | 0/0 |
| CPU stress (stress-ng) | prio 80 | cpu 2 | yes | 60000 | 8.4 | 385.0 | 3342.3 | 12062.6 | 441.9 | 342 | 0/0 |
| API flood (TCP loopback) | prio 80 | cpu 2 | yes | 60000 | 22.5 | 106.5 | 1474.6 | 16589.7 | 298.3 | 92 | 0/0 |

## Against the PREEMPT_RT targets (PLAN.md M1)

Targets: max < 100 µs and p99.9 < 50 µs, **on a PREEMPT_RT kernel**. This machine is not one, so the targets are not applicable here; the measured values are listed for reference only and need a PREEMPT_RT machine to be judged.

| scenario | p99.9 µs (target < 50) | verdict | max µs (target < 100) | verdict |
|---|---|---|---|---|
| Idle | 5111.8 | N/A (not PREEMPT_RT) | 10835.9 | N/A (not PREEMPT_RT) |
| CPU stress (stress-ng) | 3342.3 | N/A (not PREEMPT_RT) | 12062.6 | N/A (not PREEMPT_RT) |
| API flood (TCP loopback) | 1474.6 | N/A (not PREEMPT_RT) | 16589.7 | N/A (not PREEMPT_RT) |

## Load during each run

- Idle: no extra load; loadavg 3.22 2.37 1.44 19/696 29 → 4.81 3.13 1.78 2/664 30
- CPU stress (stress-ng): `stress-ng --cpu 8 --cpu-method matrixprod --timeout 66s --quiet`; loadavg 4.81 3.13 1.78 2/664 31 → 8.30 4.43 2.31 2/664 41
- API flood (TCP loopback): 4 client/echo thread pairs, 70,217 round trips/s; loadavg 8.30 4.43 2.31 2/664 42 → 6.11 4.55 2.50 1/652 51

![wake-up latency tail](jitter_ccdf.png)
