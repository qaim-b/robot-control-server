// rcs_stress_lockfree: long order/integrity stress of SpscRing and Seqlock.
//   rcs_stress_lockfree [--ops N] [--capacity C] [--readers R] [--out FILE]
// The M2 acceptance run uses --ops 100000000 on the tsan build (bench/lockfree/run_stress.sh).
#include <cstdio>
#include <cstdlib>
#include <string>

#include "bench_env.hpp"
#include "json_writer.hpp"
#include "stress.hpp"

namespace {

void write_report(rcs::bench::JsonWriter& json, const char* key, const rcs::stress::Report& r) {
  json.begin_object(key);
  json.field("ok", r.ok);
  json.field("error", r.error);
  json.field("operations", r.operations);
  json.field("seconds", r.seconds);
  json.field("ops_per_s", r.seconds > 0 ? static_cast<double>(r.operations) / r.seconds : 0.0);
  json.field("reads", r.reads);
  json.field("read_retries", r.retries);
  json.field("full_spins", r.full_spins);
  json.field("empty_spins", r.empty_spins);
  json.end_object();
}

}  // namespace

int main(int argc, char** argv) {
  std::uint64_t ops = 1'000'000;
  std::size_t capacity = 1024;
  int readers = 3;
  std::string out = "-";
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string arg = argv[i];
    if (arg == "--ops") {
      ops = static_cast<std::uint64_t>(std::stod(argv[i + 1]));
    } else if (arg == "--capacity") {
      capacity = std::stoul(argv[i + 1]);
    } else if (arg == "--readers") {
      readers = std::stoi(argv[i + 1]);
    } else if (arg == "--out") {
      out = argv[i + 1];
    } else {
      std::fprintf(stderr,
                   "usage: rcs_stress_lockfree [--ops N] [--capacity C] [--readers R] "
                   "[--out FILE]\n");
      return 2;
    }
  }

  std::fprintf(stderr, "spsc: %llu items through a ring of %zu...\n",
               static_cast<unsigned long long>(ops), capacity);
  const rcs::stress::Report spsc = rcs::stress::stress_spsc(ops, capacity);
  std::fprintf(stderr, "spsc: %s in %.1f s %s\n", spsc.ok ? "OK" : "FAILED", spsc.seconds,
               spsc.error.c_str());
  std::fprintf(stderr, "seqlock: %llu writes, %d readers...\n",
               static_cast<unsigned long long>(ops), readers);
  const rcs::stress::Report seq = rcs::stress::stress_seqlock(ops, readers);
  std::fprintf(stderr, "seqlock: %s in %.1f s, %llu reads, %llu retries %s\n",
               seq.ok ? "OK" : "FAILED", seq.seconds, static_cast<unsigned long long>(seq.reads),
               static_cast<unsigned long long>(seq.retries), seq.error.c_str());

  rcs::bench::JsonWriter json;
  json.field("benchmark", "lockfree_stress");
  rcs::bench::write_environment(json);
  json.begin_object("config");
  json.field("operations", ops);
  json.field("spsc_capacity", static_cast<std::uint64_t>(capacity));
  json.field("seqlock_readers", readers);
  json.end_object();
  write_report(json, "spsc", spsc);
  write_report(json, "seqlock", seq);
  if (!json.write_file(out)) {
    std::fprintf(stderr, "cannot write %s\n", out.c_str());
    return 1;
  }
  return spsc.ok && seq.ok ? 0 : 1;
}
