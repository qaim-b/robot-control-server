// rcs_loadgen: open-loop load generator for the API (milestone M4 acceptance check).
//
//   rcs_loadgen [--endpoint EP] [--clients 50] [--rate 1000] [--duration 20] [--warmup 2]
//               [--threads 4] [--mix getstate|mixed] [--label NAME] [--json FILE]
//
// N DEALER clients (each its own socket and routing id) share the target rate equally. Every
// client sends on a fixed schedule (open loop: it does not wait for replies, several requests can
// be in flight), so a slow server cannot slow the offered load down. Latency is measured from the
// *scheduled* send time to the reply ("response time", which includes any delay in sending, so
// it does not hide queueing: no coordinated omission) and also from the actual send ("service
// time"). Worker threads sleep in zmq_poll on a timerfd armed for the next scheduled send, so they
// neither busy-spin nor oversleep by a scheduler tick.
//
// Only requests scheduled after the warm-up and before the end are measured.
#include <sys/timerfd.h>
#include <sys/utsname.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <zmq.hpp>

#include "rcs/api/codec.hpp"

namespace {

using namespace rcs::api;

std::int64_t mono_ns() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<std::int64_t>(ts.tv_sec) * 1'000'000'000LL + ts.tv_nsec;
}

struct Options {
  std::string endpoint = "tcp://127.0.0.1:5555";
  int clients = 50;
  double rate = 1000.0;  // total requests per second
  double duration_s = 20.0;
  double warmup_s = 2.0;
  int threads = 4;
  std::string mix = "getstate";
  std::string label;
  std::string json;
};

// Request kinds of the mixed workload, and their share in percent.
enum Kind : std::uint8_t {
  kGetState,
  kPing,
  kMoveJ,
  kMoveL,
  kPickPlace,
  kSetPayload,
  kBadMoveJ,
  kKinds
};
constexpr std::array<const char*, kKinds> kKindNames = {
    "GetState", "Ping", "MoveJ", "MoveL", "PickPlace", "SetPayload", "MoveJ(invalid)"};
constexpr std::array<int, kKinds> kMixedShare = {40, 10, 25, 10, 5, 5, 5};

struct Pending {
  std::int64_t sched_ns = 0;
  std::int64_t sent_ns = 0;
  std::uint64_t id = 0;
  Kind kind = kGetState;
  bool live = false;
};

struct Sample {
  std::int64_t response_ns;  // reply time - scheduled send time
  std::int64_t service_ns;   // reply time - actual send time
  Kind kind;
};

struct ClientState {
  std::unique_ptr<zmq::socket_t> sock;
  std::uint64_t next_id = 1;
  std::int64_t next_send_ns = 0;
  std::int64_t interval_ns = 0;
  std::vector<Pending> ring;  // indexed by id & mask
  std::uint64_t rng = 0;
};

struct WorkerResult {
  std::vector<Sample> samples;
  std::uint64_t sent_in_window = 0;
  std::uint64_t sent_total = 0;
  std::uint64_t send_failures = 0;
  std::uint64_t lost = 0;       // scheduled in the window, no reply before the drain ended
  std::uint64_t unmatched = 0;  // replies whose id was not pending (should be 0)
  std::array<std::uint64_t, kNumErrorCodes> codes{};
};

constexpr std::size_t kRing = 1 << 15;

std::uint64_t xorshift(std::uint64_t& s) {
  s ^= s << 13;
  s ^= s >> 7;
  s ^= s << 17;
  return s;
}

Kind pick_kind(const Options& o, std::uint64_t& rng) {
  if (o.mix == "getstate") return kGetState;
  int r = static_cast<int>(xorshift(rng) % 100);
  for (std::uint8_t k = 0; k < kKinds; ++k) {
    if (r < kMixedShare[k]) return static_cast<Kind>(k);
    r -= kMixedShare[k];
  }
  return kGetState;
}

Command make_command(Kind k, std::uint64_t& rng) {
  const double jitter = static_cast<double>(xorshift(rng) % 1000) * 1e-4;  // vary payloads
  switch (k) {
    case kGetState:
      return GetState{};
    case kPing:
      return Ping{};
    case kMoveJ: {
      MoveJ m;
      m.q << 0.1 + jitter, -1.2, 1.4, -0.3, 0.2, 0.0;
      m.speed_scale = 0.5;
      return m;
    }
    case kMoveL: {
      MoveL m;
      m.pose.position = {0.4, 0.1 + jitter, 0.3};
      m.speed_scale = 0.5;
      return m;
    }
    case kPickPlace:
      return PickPlace{static_cast<std::uint32_t>(xorshift(rng) % 12)};
    case kSetPayload:
      return SetPayload{1.0 + jitter, Eigen::Vector3d(0, 0, 0.05)};
    case kBadMoveJ: {
      MoveJ m;
      m.q << 0.0, 0.0, 4.0, 0.0, 0.0, 0.0;  // elbow outside +-pi: INVALID_ARGUMENT
      m.speed_scale = 0.5;
      return m;
    }
    case kKinds:
      break;
  }
  return Ping{};
}

void worker(const Options& o, zmq::context_t& ctx, int first, int count, std::int64_t start_ns,
            std::int64_t warm_ns, std::int64_t end_ns, WorkerResult& out) {
  const std::int64_t drain_end_ns = end_ns + 2'000'000'000LL;
  const double per_client_rate = o.rate / o.clients;
  std::vector<ClientState> cs(static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i) {
    auto& c = cs[static_cast<std::size_t>(i)];
    c.sock = std::make_unique<zmq::socket_t>(ctx, zmq::socket_type::dealer);
    c.sock->set(zmq::sockopt::linger, 0);
    c.sock->set(zmq::sockopt::sndhwm, 100000);
    c.sock->set(zmq::sockopt::rcvhwm, 100000);
    c.sock->set(zmq::sockopt::routing_id, "loadgen-" + std::to_string(first + i));
    c.sock->connect(o.endpoint);
    c.interval_ns = static_cast<std::int64_t>(std::llround(1e9 / per_client_rate));
    // Spread the clients' phases over one interval so they do not fire in lock step.
    c.next_send_ns = start_ns + c.interval_ns * (first + i) / o.clients;
    c.ring.resize(kRing);
    const std::uint64_t golden = 0x9E3779B97F4A7C15ULL;
    c.rng = golden * static_cast<std::uint64_t>(first + i + 1);
  }
  const int tfd = timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK | TFD_CLOEXEC);
  std::vector<zmq_pollitem_t> items(static_cast<std::size_t>(count) + 1);
  items[0] = {nullptr, tfd, ZMQ_POLLIN, 0};
  for (int i = 0; i < count; ++i) {
    items[static_cast<std::size_t>(i) + 1] = {cs[static_cast<std::size_t>(i)].sock->handle(), 0,
                                              ZMQ_POLLIN, 0};
  }
  out.samples.reserve(static_cast<std::size_t>(per_client_rate * count * (o.duration_s + 1)));
  Bytes buf;
  std::uint64_t outstanding = 0;

  for (;;) {
    std::int64_t now = mono_ns();
    if (now >= drain_end_ns || (now >= end_ns && outstanding == 0)) break;
    // Arm the timer for the next scheduled send (or the drain deadline).
    std::int64_t next = drain_end_ns;
    for (const auto& c : cs) {
      if (c.next_send_ns < end_ns) next = std::min(next, c.next_send_ns);
    }
    itimerspec its{};
    its.it_value.tv_sec = static_cast<time_t>(next / 1'000'000'000LL);
    its.it_value.tv_nsec = static_cast<long>(next % 1'000'000'000LL);
    timerfd_settime(tfd, TFD_TIMER_ABSTIME, &its, nullptr);

    if (zmq_poll(items.data(), static_cast<int>(items.size()), -1) < 0) continue;
    if ((items[0].revents & ZMQ_POLLIN) != 0) {
      std::uint64_t exp = 0;
      (void)!read(tfd, &exp, sizeof exp);
    }

    // Send everything that is due.
    now = mono_ns();
    for (auto& c : cs) {
      while (c.next_send_ns <= now && c.next_send_ns < end_ns) {
        const Kind k = pick_kind(o, c.rng);
        Request req;
        req.id = c.next_id++;
        req.command = make_command(k, c.rng);
        encode_request(req, buf);
        const std::int64_t sent = mono_ns();
        Pending& p = c.ring[req.id & (kRing - 1)];
        if (p.live) ++out.lost;  // ring wrapped over a request that never got a reply
        if (c.sock->send(zmq::buffer(buf), zmq::send_flags::dontwait)) {
          p = {c.next_send_ns, sent, req.id, k, true};
          ++outstanding;
          ++out.sent_total;
          if (c.next_send_ns >= warm_ns) ++out.sent_in_window;
        } else {
          ++out.send_failures;
        }
        c.next_send_ns += c.interval_ns;
      }
    }

    // Collect replies, timestamping each one as it is read.
    for (std::size_t i = 0; i < cs.size(); ++i) {
      if ((items[i + 1].revents & ZMQ_POLLIN) == 0) continue;
      auto& c = cs[i];
      zmq::message_t msg;
      while (c.sock->recv(msg, zmq::recv_flags::dontwait)) {
        const std::int64_t t = mono_ns();
        auto d = decode_reply(ByteView(static_cast<const std::uint8_t*>(msg.data()), msg.size()));
        if (!d || !d.value->id) {
          ++out.unmatched;
          continue;
        }
        Pending& p = c.ring[*d.value->id & (kRing - 1)];
        if (!p.live || p.id != *d.value->id) {
          ++out.unmatched;
          continue;
        }
        p.live = false;
        --outstanding;
        ++out.codes[static_cast<std::size_t>(d.value->code)];
        if (p.sched_ns >= warm_ns && p.sched_ns < end_ns) {
          out.samples.push_back({t - p.sched_ns, t - p.sent_ns, p.kind});
        }
      }
    }
  }
  for (const auto& c : cs) {
    for (const auto& p : c.ring) {
      if (p.live && p.sched_ns >= warm_ns) ++out.lost;
    }
  }
  close(tfd);
}

double pct(const std::vector<std::int64_t>& sorted, double p) {
  if (sorted.empty()) return 0.0;
  const auto idx = static_cast<std::size_t>(std::min<double>(
      static_cast<double>(sorted.size() - 1),
      std::max(0.0, std::ceil(p / 100.0 * static_cast<double>(sorted.size())) - 1)));
  return static_cast<double>(sorted[idx]) / 1000.0;  // ns -> us
}

std::string read_first_line(const char* path) {
  std::ifstream f(path);
  std::string s;
  std::getline(f, s);
  return s;
}

std::string json_escape(const std::string& s) {
  std::string o;
  for (char ch : s) {
    if (ch == '"' || ch == '\\') o.push_back('\\');
    o.push_back(ch);
  }
  return o;
}

// ---- results ---------------------------------------------------------------------------------
// Kept in small functions: one giant function with a long ostream chain made gcc's ASan+UBSan
// build of this file take many minutes.

struct Summary {
  std::vector<std::int64_t> resp, svc;  // sorted, ns
  std::array<std::vector<std::int64_t>, kKinds> by_kind;
  std::uint64_t sent = 0, sent_total = 0, failures = 0, lost = 0, unmatched = 0;
  std::array<std::uint64_t, kNumErrorCodes> codes{};
  double offered = 0, achieved = 0;
};

Summary merge(const std::vector<WorkerResult>& results, double duration_s) {
  Summary s;
  for (const auto& r : results) {
    for (const auto& x : r.samples) {
      s.resp.push_back(x.response_ns);
      s.svc.push_back(x.service_ns);
      s.by_kind[static_cast<std::size_t>(x.kind)].push_back(x.response_ns);
    }
    s.sent += r.sent_in_window;
    s.sent_total += r.sent_total;
    s.failures += r.send_failures;
    s.lost += r.lost;
    s.unmatched += r.unmatched;
    for (std::size_t c = 0; c < kNumErrorCodes; ++c) s.codes[c] += r.codes[c];
  }
  std::sort(s.resp.begin(), s.resp.end());
  std::sort(s.svc.begin(), s.svc.end());
  for (auto& v : s.by_kind) std::sort(v.begin(), v.end());
  s.offered = static_cast<double>(s.sent) / duration_s;
  s.achieved = static_cast<double>(s.resp.size()) / duration_s;
  return s;
}

unsigned long long ull(std::uint64_t v) { return static_cast<unsigned long long>(v); }

void print_line(const Options& o, const Summary& s) {
  std::printf("%-16s clients %d target %.0f/s offered %.1f/s achieved %.1f/s", o.label.c_str(),
              o.clients, o.rate, s.offered, s.achieved);
  std::printf("  response p50 %.1f us p99 %.1f us p99.9 %.1f us max %.1f us", pct(s.resp, 50),
              pct(s.resp, 99), pct(s.resp, 99.9), pct(s.resp, 100));
  std::printf(" | service p50 %.1f p99 %.1f p99.9 %.1f us | lost %llu send_fail %llu\n",
              pct(s.svc, 50), pct(s.svc, 99), pct(s.svc, 99.9), ull(s.lost), ull(s.failures));
}

void write_percentiles(std::FILE* f, const char* name, const std::vector<std::int64_t>& v) {
  std::fprintf(f, "  \"%s\": {\"p50\": %.3f, \"p90\": %.3f, \"p99\": %.3f, \"p99.9\": %.3f, ",
               name, pct(v, 50), pct(v, 90), pct(v, 99), pct(v, 99.9));
  std::fprintf(f, "\"max\": %.3f},\n", pct(v, 100));
}

void write_codes(std::FILE* f, const Summary& s) {
  std::fprintf(f, "  \"reply_codes\": {");
  const char* sep = "";
  for (std::size_t c = 0; c < kNumErrorCodes; ++c) {
    if (s.codes[c] == 0) continue;
    std::fprintf(f, "%s\"%s\": %llu", sep,
                 std::string(to_string(static_cast<ErrorCode>(c))).c_str(), ull(s.codes[c]));
    sep = ", ";
  }
  std::fprintf(f, "},\n  \"by_command\": {");
  sep = "";
  for (std::size_t k = 0; k < kKinds; ++k) {
    const auto& v = s.by_kind[k];
    if (v.empty()) continue;
    std::fprintf(f, "%s\"%s\": {\"n\": %zu, \"p50\": %.3f, \"p99\": %.3f, \"p99.9\": %.3f}", sep,
                 kKindNames[k], v.size(), pct(v, 50), pct(v, 99), pct(v, 99.9));
    sep = ", ";
  }
  std::fprintf(f, "},\n");
}

void write_curve(std::FILE* f, const std::vector<std::int64_t>& resp) {
  // Percentiles on a log scale of (100 - p): 0, 5, ..., 50, then 100 - 50/1.25^k down to 99.999.
  std::vector<double> ps;
  for (double p = 0; p < 50; p += 5) ps.push_back(p);
  for (double tail = 50; tail >= 0.001; tail /= 1.25) ps.push_back(100.0 - tail);
  ps.push_back(100.0);
  std::fprintf(f, "  \"response_percentile_curve_us\": [");
  for (std::size_t i = 0; i < ps.size(); ++i) {
    std::fprintf(f, "%s[%.4f, %.3f]", i ? ", " : "", ps[i], pct(resp, std::max(ps[i], 1e-9)));
  }
  std::fprintf(f, "],\n");
}

void write_json(const Options& o, const Summary& s, const std::string& load_start,
                const std::string& load_end) {
  std::FILE* f = std::fopen(o.json.c_str(), "w");
  if (f == nullptr) {
    std::perror(o.json.c_str());
    return;
  }
  utsname u{};
  uname(&u);
  std::fprintf(f, "{\n  \"label\": \"%s\",\n  \"mix\": \"%s\",\n  \"endpoint\": \"%s\",\n",
               json_escape(o.label).c_str(), o.mix.c_str(), json_escape(o.endpoint).c_str());
  std::fprintf(f, "  \"clients\": %d,\n  \"threads\": %d,\n  \"target_rate\": %.1f,\n", o.clients,
               o.threads, o.rate);
  std::fprintf(f, "  \"duration_s\": %.3f,\n  \"warmup_s\": %.3f,\n", o.duration_s, o.warmup_s);
  std::fprintf(f, "  \"sent_in_window\": %llu,\n  \"sent_total\": %llu,\n", ull(s.sent),
               ull(s.sent_total));
  std::fprintf(f, "  \"offered_rate\": %.3f,\n  \"achieved_rate\": %.3f,\n", s.offered,
               s.achieved);
  std::fprintf(f, "  \"replies_measured\": %zu,\n  \"lost\": %llu,\n", s.resp.size(),
               ull(s.lost));
  std::fprintf(f, "  \"send_failures\": %llu,\n  \"unmatched_replies\": %llu,\n", ull(s.failures),
               ull(s.unmatched));
  write_percentiles(f, "response_us", s.resp);
  write_percentiles(f, "service_us", s.svc);
  write_codes(f, s);
  write_curve(f, s.resp);
  const std::string host = std::string(u.sysname) + " " + u.nodename + " " + u.release + " " +
                           u.version + " " + u.machine;
  std::fprintf(f, "  \"host\": {\"uname\": \"%s\", \"nproc\": %u, ", json_escape(host).c_str(),
               std::thread::hardware_concurrency());
  std::fprintf(f, "\"loadavg_start\": \"%s\", \"loadavg_end\": \"%s\"}\n}\n", load_start.c_str(),
               load_end.c_str());
  std::fclose(f);
}

[[noreturn]] void usage() {
  std::fprintf(stderr,
               "usage: rcs_loadgen [--endpoint EP] [--clients N] [--rate REQ_PER_S] "
               "[--duration S] [--warmup S] [--threads N] [--mix getstate|mixed] [--label L] "
               "[--json FILE]\n");
  std::exit(1);
}

}  // namespace

int main(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) usage();
      return argv[++i];
    };
    if (a == "--endpoint")
      o.endpoint = next();
    else if (a == "--clients")
      o.clients = std::atoi(next().c_str());
    else if (a == "--rate")
      o.rate = std::atof(next().c_str());
    else if (a == "--duration")
      o.duration_s = std::atof(next().c_str());
    else if (a == "--warmup")
      o.warmup_s = std::atof(next().c_str());
    else if (a == "--threads")
      o.threads = std::atoi(next().c_str());
    else if (a == "--mix")
      o.mix = next();
    else if (a == "--label")
      o.label = next();
    else if (a == "--json")
      o.json = next();
    else
      usage();
  }
  if (o.clients < 1 || o.rate <= 0 || o.threads < 1 || (o.mix != "getstate" && o.mix != "mixed")) {
    usage();
  }
  o.threads = std::min(o.threads, o.clients);
  if (o.label.empty()) o.label = o.mix + "_" + std::to_string(static_cast<long>(o.rate));

  const std::string load_start = read_first_line("/proc/loadavg");
  zmq::context_t ctx(2);
  const std::int64_t start_ns = mono_ns() + 200'000'000LL;  // let connections establish
  const std::int64_t warm_ns = start_ns + static_cast<std::int64_t>(o.warmup_s * 1e9);
  const std::int64_t end_ns = warm_ns + static_cast<std::int64_t>(o.duration_s * 1e9);

  std::vector<WorkerResult> results(static_cast<std::size_t>(o.threads));
  std::vector<std::thread> threads;
  for (int t = 0; t < o.threads; ++t) {
    const int first = o.clients * t / o.threads;
    const int last = o.clients * (t + 1) / o.threads;
    threads.emplace_back(worker, std::cref(o), std::ref(ctx), first, last - first, start_ns,
                         warm_ns, end_ns, std::ref(results[static_cast<std::size_t>(t)]));
  }
  for (auto& th : threads) th.join();
  const std::string load_end = read_first_line("/proc/loadavg");

  const Summary s = merge(results, o.duration_s);
  print_line(o, s);
  if (!o.json.empty()) write_json(o, s, load_start, load_end);
  return s.lost == 0 && s.failures == 0 ? 0 : 4;
}
