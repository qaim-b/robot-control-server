// Multi-threaded stress checks for SpscRing and Seqlock, shared by the quick gtest variants
// (tests/lockfree) and the long runner (rcs_stress_lockfree, 10^8 operations under TSan).
//
// SPSC: one producer pushes items 0..N-1, one consumer pops and checks that item k arrives k-th
//   (order: no loss, no duplication, no reordering) and that every field matches k (integrity:
//   no torn or stale slot). Pops alternate between try_pop() and front()/pop_front().
// Seqlock: one writer stores snapshots 1..N, R readers load continuously and check that every
//   snapshot is internally consistent (integrity: no torn read accepted), that snapshot numbers
//   never go backwards for a reader (order), and that the returned version equals 2 * snapshot
//   number (the version really describes the data returned).
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

#include "rcs/lockfree/cache_line.hpp"
#include "rcs/lockfree/seqlock.hpp"
#include "rcs/lockfree/spsc_ring.hpp"

namespace rcs::stress {

struct Report {
  bool ok{true};
  std::string error;
  std::uint64_t operations{0};   // items transferred (SPSC) or snapshots written (seqlock)
  std::uint64_t reads{0};        // seqlock: successful reads across all readers
  std::uint64_t retries{0};      // seqlock: read attempts rejected because a write overlapped
  std::uint64_t full_spins{0};   // SPSC: push attempts that found the ring full
  std::uint64_t empty_spins{0};  // SPSC: pop attempts that found the ring empty
  double seconds{0.0};
};

inline std::uint64_t mix(std::uint64_t x) noexcept {  // splitmix64 finaliser
  x ^= x >> 30U;
  x *= 0xBF58476D1CE4E5B9ULL;
  x ^= x >> 27U;
  x *= 0x94D049BB133111EBULL;
  return x ^ (x >> 31U);
}

// ---------------------------------------------------------------------------------------------
// SPSC ring
// ---------------------------------------------------------------------------------------------
struct Item {
  std::uint64_t seq{0};
  std::uint64_t a{0};
  std::uint64_t b{0};
  std::uint64_t check{0};
};

inline Item make_item(std::uint64_t seq) noexcept {
  return Item{seq, seq * 0x9E3779B97F4A7C15ULL, ~seq, mix(seq)};
}

inline bool item_matches(const Item& item, std::uint64_t seq) noexcept {
  return item.seq == seq && item.a == seq * 0x9E3779B97F4A7C15ULL && item.b == ~seq &&
         item.check == mix(seq);
}

inline Report stress_spsc(std::uint64_t items, std::size_t capacity) {
  lockfree::SpscRing<Item> ring(capacity);
  std::atomic<bool> go{false};
  std::atomic<bool> abort{false};
  Report report;
  std::uint64_t bad_seq = 0;
  std::uint64_t got_seq = 0;
  std::uint64_t full_spins = 0;
  std::uint64_t empty_spins = 0;

  std::thread producer([&] {
    while (!go.load(std::memory_order_acquire)) {
    }
    for (std::uint64_t seq = 0; seq < items; ++seq) {
      const Item item = make_item(seq);
      while (!ring.try_push(item)) {
        if (abort.load(std::memory_order_relaxed)) {
          return;
        }
        ++full_spins;
        lockfree::cpu_relax();
      }
    }
  });
  std::thread consumer([&] {
    while (!go.load(std::memory_order_acquire)) {
    }
    std::uint64_t expect = 0;
    Item item;
    while (expect < items) {
      bool popped = false;
      if ((expect & 1U) == 0) {
        popped = ring.try_pop(item);
      } else if (const Item* front = ring.front(); front != nullptr) {
        item = *front;
        ring.pop_front();
        popped = true;
      }
      if (!popped) {
        ++empty_spins;
        lockfree::cpu_relax();
        continue;
      }
      if (!item_matches(item, expect)) {
        bad_seq = expect;
        got_seq = item.seq;
        abort.store(true, std::memory_order_relaxed);
        return;
      }
      ++expect;
    }
  });

  const auto start = std::chrono::steady_clock::now();
  go.store(true, std::memory_order_release);
  producer.join();
  consumer.join();
  report.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  report.full_spins = full_spins;
  report.empty_spins = empty_spins;
  if (abort.load()) {
    report.ok = false;
    report.error = "item " + std::to_string(bad_seq) + " corrupted or out of order (got seq " +
                   std::to_string(got_seq) + ")";
    report.operations = bad_seq;
  } else {
    report.operations = items;
    if (!ring.empty_approx()) {
      report.ok = false;
      report.error = "ring not empty after all items were consumed";
    }
  }
  return report;
}

// ---------------------------------------------------------------------------------------------
// Seqlock
// ---------------------------------------------------------------------------------------------
struct Snapshot {  // 64 bytes: the size of a small robot state message
  std::uint64_t seq{0};
  std::uint64_t words[7]{};
};

inline Snapshot make_snapshot(std::uint64_t seq) noexcept {
  Snapshot s;
  s.seq = seq;
  for (std::uint64_t i = 0; i < 7; ++i) {
    s.words[i] = mix(seq * 8U + i + 1U);
  }
  return s;
}

inline bool snapshot_consistent(const Snapshot& s) noexcept {
  for (std::uint64_t i = 0; i < 7; ++i) {
    if (s.words[i] != mix(s.seq * 8U + i + 1U)) {
      return false;
    }
  }
  return true;
}

inline Report stress_seqlock(std::uint64_t writes, int readers) {
  lockfree::Seqlock<Snapshot> lock(make_snapshot(0));
  std::atomic<bool> go{false};
  std::atomic<bool> done{false};
  std::atomic<bool> failed{false};
  std::atomic<std::uint64_t> total_reads{0};
  std::atomic<std::uint64_t> total_retries{0};
  std::vector<std::string> errors(static_cast<std::size_t>(readers));
  std::vector<std::thread> threads;

  for (int r = 0; r < readers; ++r) {
    threads.emplace_back([&, r] {
      while (!go.load(std::memory_order_acquire)) {
      }
      std::uint64_t last = 0;
      std::uint64_t reads = 0;
      std::uint64_t retries = 0;
      std::string& error = errors[static_cast<std::size_t>(r)];
      auto check = [&](const Snapshot& s, std::uint64_t version) {
        if (!snapshot_consistent(s)) {
          error = "torn snapshot accepted (seq " + std::to_string(s.seq) + ")";
        } else if (s.seq < last) {
          error = "snapshot went backwards: " + std::to_string(s.seq) + " after " +
                  std::to_string(last);
        } else if (version != 2U * s.seq) {
          error = "version " + std::to_string(version) + " does not match snapshot " +
                  std::to_string(s.seq);
        }
        last = s.seq;
        return error.empty();
      };
      Snapshot s;
      std::uint64_t version = 0;
      while (!done.load(std::memory_order_acquire) && !failed.load(std::memory_order_relaxed)) {
        if (!lock.try_load(s, &version)) {
          ++retries;
          lockfree::cpu_relax();
          continue;
        }
        ++reads;
        if (!check(s, version)) {
          failed.store(true);
          break;
        }
      }
      // After the writer has finished, the final value must be visible and exact.
      if (error.empty()) {
        s = lock.load(&version);
        ++reads;
        if (check(s, version) && s.seq != writes) {
          error =
              "final snapshot is " + std::to_string(s.seq) + ", expected " + std::to_string(writes);
        }
        if (!error.empty()) {
          failed.store(true);
        }
      }
      total_reads.fetch_add(reads);
      total_retries.fetch_add(retries);
    });
  }

  const auto start = std::chrono::steady_clock::now();
  go.store(true, std::memory_order_release);
  for (std::uint64_t seq = 1; seq <= writes; ++seq) {
    lock.store(make_snapshot(seq));
    if ((seq & 0xFFFFU) == 0 && failed.load(std::memory_order_relaxed)) {
      break;
    }
  }
  done.store(true, std::memory_order_release);
  for (auto& t : threads) {
    t.join();
  }

  Report report;
  report.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  report.operations = writes;
  report.reads = total_reads.load();
  report.retries = total_retries.load();
  for (const auto& e : errors) {
    if (!e.empty()) {
      report.ok = false;
      report.error = e;
      break;
    }
  }
  return report;
}

}  // namespace rcs::stress
