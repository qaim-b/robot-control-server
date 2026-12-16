# M2: SPSC ring vs mutex + std::queue

- kernel (`uname -a`): `Linux 8dfc117d448f 6.6.87.2-microsoft-standard-WSL2 #1 SMP PREEMPT_DYNAMIC Thu Jun  5 18:30:46 UTC 2025 x86_64` (not PREEMPT_RT)
- CPU: 11th Gen Intel(R) Core(TM) i7-11370H @ 3.30GHz; build: GNU 13.3.0 Release
- 32-byte messages, capacity 1024, producer pinned to CPU 2, consumer to CPU 4 (different physical cores)
- throughput: 20,000,000 messages per run, 5 runs; latency: 1,000,000 messages, one every 2000 ns, stamped before try_push, measured after try_pop
- every message arrived in order: **True**

| queue | throughput median (M msg/s) | min–max | latency p50 ns | p99 ns | p99.9 ns | max ns |
|---|---|---|---|---|---|---|
| SPSC ring (lock-free) | 39.03 | 27.80–45.05 | 159 | 19,967 | 540,671 | 2,070,459 |
| mutex + std::queue | 5.06 | 4.43–5.29 | 831 | 2,097,151 | 8,126,463 | 14,164,669 |

Ratios: throughput ×7.7, p99 latency ×105.0 lower with the SPSC ring.

Latency percentiles are histogram upper bounds (≤ 3.1 % over-estimate); max is exact. Non-RT kernel: the max column includes hypervisor and scheduler noise.

## Uncontended cost per operation (Google Benchmark, one thread, median of 5)

| benchmark | ns per iteration |
|---|---|
| `BM_SpscPushPop` | 7.1 |
| `BM_MutexQueuePushPop` | 14.5 |
| `BM_SeqlockStore` | 15.4 |
| `BM_SeqlockLoad` | 22.5 |
| `BM_MutexSnapshotStoreLoad` | 24.4 |

`PushPop` = one push + one pop; `SnapshotStoreLoad` = one locked store + one locked load of a 160-byte arm state; the seqlock rows are one store or one load of the same state.

![SPSC vs mutex queue](queue_compare.png)
