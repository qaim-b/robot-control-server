// Uncontended per-operation cost (Google Benchmark): one thread, no sharing, so this is the
// instruction-path cost of each primitive, not its behaviour under contention (that is
// rcs_bench_queues).
#include <benchmark/benchmark.h>

#include <cstdint>
#include <mutex>
#include <queue>

#include "rcs/lockfree/seqlock.hpp"
#include "rcs/lockfree/spsc_ring.hpp"

namespace {

struct Msg {
  std::uint64_t seq{0};
  std::int64_t sent_ns{0};
  std::uint64_t payload[2]{};
};

struct State {  // 6-DoF arm state: q, qd, tau + timestamp + status, 160 bytes
  double q[6]{};
  double qd[6]{};
  double tau[6]{};
  std::int64_t stamp_ns{0};
  std::uint64_t status{0};
};

void BM_SpscPushPop(benchmark::State& state) {
  rcs::lockfree::SpscRing<Msg> ring(1024);
  Msg in;
  Msg out;
  for (auto _ : state) {
    ++in.seq;
    ring.try_push(in);
    ring.try_pop(out);
    benchmark::DoNotOptimize(out);
  }
}
BENCHMARK(BM_SpscPushPop);

void BM_MutexQueuePushPop(benchmark::State& state) {
  std::mutex mutex;
  std::queue<Msg> queue;
  Msg in;
  Msg out;
  for (auto _ : state) {
    ++in.seq;
    {
      const std::lock_guard<std::mutex> lock(mutex);
      queue.push(in);
    }
    {
      const std::lock_guard<std::mutex> lock(mutex);
      out = queue.front();
      queue.pop();
    }
    benchmark::DoNotOptimize(out);
  }
}
BENCHMARK(BM_MutexQueuePushPop);

void BM_SeqlockStore(benchmark::State& state) {
  rcs::lockfree::Seqlock<State> lock;
  State s;
  for (auto _ : state) {
    s.stamp_ns++;
    lock.store(s);
    benchmark::ClobberMemory();
  }
}
BENCHMARK(BM_SeqlockStore);

void BM_SeqlockLoad(benchmark::State& state) {
  rcs::lockfree::Seqlock<State> lock;
  for (auto _ : state) {
    benchmark::DoNotOptimize(lock.load());
  }
}
BENCHMARK(BM_SeqlockLoad);

void BM_MutexSnapshotStoreLoad(benchmark::State& state) {
  std::mutex mutex;
  State shared;
  State s;
  for (auto _ : state) {
    s.stamp_ns++;
    {
      const std::lock_guard<std::mutex> lock(mutex);
      shared = s;
    }
    State copy;
    {
      const std::lock_guard<std::mutex> lock(mutex);
      copy = shared;
    }
    benchmark::DoNotOptimize(copy);
  }
}
BENCHMARK(BM_MutexSnapshotStoreLoad);

}  // namespace

BENCHMARK_MAIN();
