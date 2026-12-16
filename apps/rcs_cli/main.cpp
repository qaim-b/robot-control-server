// rcs_cli: send one API command from the terminal and print the reply.
//
//   rcs_cli [--endpoint EP] [--timeout-ms N] [--attempts N] [--id N] COMMAND [ARGS...]
//
//   ping | state
//   movej Q1 Q2 Q3 Q4 Q5 Q6 [SPEED]          joint target [rad], speed scale (0,1], default 0.5
//   movel X Y Z QW QX QY QZ [SPEED]          tool pose [m], unit quaternion
//   pick BOX | runjob BOX [BOX...]
//   stop | estop | reset
//   payload MASS CX CY CZ                    [kg], centre of mass [m]
//   watch [--sub EP] [--count N]             print the state stream (default tcp://localhost:5556)
//
// Exit status: 0 = OK, 2 = the server answered with an error code, 3 = timeout, 1 = usage.
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include <zmq.hpp>

#include "rcs/api/client.hpp"

namespace {

using namespace rcs::api;

[[noreturn]] void usage() {
  std::fprintf(stderr,
               "usage: rcs_cli [--endpoint EP] [--timeout-ms N] [--attempts N] [--id N] COMMAND "
               "[ARGS...]\n"
               "  ping | state | stop | estop | reset\n"
               "  movej Q1..Q6 [SPEED] | movel X Y Z QW QX QY QZ [SPEED]\n"
               "  pick BOX | runjob BOX [BOX...] | payload MASS CX CY CZ\n"
               "  watch [--sub EP] [--count N]\n");
  std::exit(1);
}

double num(const std::string& s) {
  char* end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (end == s.c_str() || *end != '\0') {
    std::fprintf(stderr, "not a number: '%s'\n", s.c_str());
    std::exit(1);
  }
  return v;
}

std::uint32_t uint_arg(const std::string& s) {
  const double v = num(s);
  if (v < 0 || v > 4294967295.0 || v != static_cast<double>(static_cast<std::uint32_t>(v))) {
    std::fprintf(stderr, "not a non-negative integer: '%s'\n", s.c_str());
    std::exit(1);
  }
  return static_cast<std::uint32_t>(v);
}

void print_state(const RobotStateSnapshot& s) {
  std::printf("seq %llu  t %.6f s  mode %s  fault %u  job %llu\n",
              static_cast<unsigned long long>(s.sequence),
              1e-9 * static_cast<double>(s.timestamp_ns), std::string(to_string(s.mode)).c_str(),
              s.fault_code, static_cast<unsigned long long>(s.job_id));
  auto row = [](const char* name, const JointArray& v) {
    std::printf("  %-4s", name);
    for (double x : v) std::printf(" %9.4f", x);
    std::printf("\n");
  };
  row("q", s.q);
  row("qd", s.qd);
  row("tau", s.tau);
}

Command parse(const std::vector<std::string>& a) {
  const std::string& c = a[0];
  const std::size_t n = a.size() - 1;
  if (c == "ping" && n == 0) return Ping{};
  if (c == "state" && n == 0) return GetState{};
  if (c == "stop" && n == 0) return Stop{};
  if (c == "estop" && n == 0) return EStop{};
  if (c == "reset" && n == 0) return Reset{};
  if (c == "movej" && (n == 6 || n == 7)) {
    MoveJ m;
    for (Eigen::Index i = 0; i < 6; ++i) m.q[i] = num(a[static_cast<std::size_t>(i) + 1]);
    m.speed_scale = n == 7 ? num(a[7]) : 0.5;
    return m;
  }
  if (c == "movel" && (n == 7 || n == 8)) {
    MoveL m;
    m.pose.position = {num(a[1]), num(a[2]), num(a[3])};
    m.pose.orientation = Eigen::Quaterniond(num(a[4]), num(a[5]), num(a[6]), num(a[7]));
    m.speed_scale = n == 8 ? num(a[8]) : 0.5;
    return m;
  }
  if (c == "pick" && n == 1) return PickPlace{uint_arg(a[1])};
  if (c == "runjob" && n >= 1) {
    RunJob j;
    for (std::size_t i = 1; i < a.size(); ++i) j.box_ids.push_back(uint_arg(a[i]));
    return j;
  }
  if (c == "payload" && n == 4) {
    return SetPayload{num(a[1]), Eigen::Vector3d(num(a[2]), num(a[3]), num(a[4]))};
  }
  usage();
}

int watch(zmq::context_t& ctx, const std::string& endpoint, long count) {
  StateSubscriber sub(ctx, endpoint, /*conflate=*/false);
  for (long i = 0; count <= 0 || i < count;) {
    if (auto s = sub.receive(std::chrono::milliseconds{2000})) {
      print_state(*s);
      ++i;
    } else {
      std::fprintf(stderr, "no state message for 2 s from %s\n", endpoint.c_str());
      return 3;
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  std::string endpoint = "tcp://localhost:5555";
  std::string sub_endpoint = "tcp://localhost:5556";
  Client::Options opt;
  long count = 0;
  std::optional<std::uint64_t> id;
  std::vector<std::string> args;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) usage();
      return argv[++i];
    };
    if (a == "--endpoint") {
      endpoint = next();
    } else if (a == "--sub") {
      sub_endpoint = next();
    } else if (a == "--timeout-ms") {
      opt.timeout = std::chrono::milliseconds{static_cast<long>(num(next()))};
    } else if (a == "--attempts") {
      opt.attempts = static_cast<int>(num(next()));
    } else if (a == "--id") {
      id = static_cast<std::uint64_t>(num(next()));
    } else if (a == "--count") {
      count = static_cast<long>(num(next()));
    } else if (a == "-h" || a == "--help") {
      usage();
    } else {
      args.push_back(a);
    }
  }
  if (args.empty()) usage();

  zmq::context_t ctx;
  if (args[0] == "watch") return watch(ctx, sub_endpoint, count);

  const Command cmd = parse(args);
  try {
    Client client(ctx, endpoint, opt);
    const Reply r = id ? client.call(*id, cmd) : client.call(cmd);
    const unsigned long long rid = r.id ? *r.id : 0ULL;
    if (r.code != ErrorCode::kOk) {
      std::printf("%s id=%llu: %s\n", std::string(to_string(r.code)).c_str(), rid,
                  r.message.c_str());
      return 2;
    }
    if (const auto* j = std::get_if<JobAccepted>(&r.result)) {
      std::printf("OK id=%llu job_id=%llu\n", rid, static_cast<unsigned long long>(j->job_id));
    } else if (const auto* s = std::get_if<RobotStateSnapshot>(&r.result)) {
      std::printf("OK id=%llu\n", rid);
      print_state(*s);
    } else if (const auto* p = std::get_if<Pong>(&r.result)) {
      std::printf("OK id=%llu server_time_ns=%llu\n", rid,
                  static_cast<unsigned long long>(p->server_time_ns));
    } else {
      std::printf("OK id=%llu\n", rid);
    }
    return 0;
  } catch (const ClientTimeout& e) {
    std::fprintf(stderr, "timeout: %s (endpoint %s)\n", e.what(), endpoint.c_str());
    return 3;
  }
}
