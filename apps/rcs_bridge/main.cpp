// rcs_bridge: connects to the controller's ZeroMQ API as a client and serves the browser viewer's
// live mode over WebSocket (amc viewer/FORMAT.md section 3). See docs/bridge.md.
//
//   rcs_bridge [--api EP] [--state EP] [--host H] [--port N] [--scene URL] [--items a,b,...]
//              [--item-poses] [--heartbeat-ms MS] [--stream-hz HZ] [--status-hz HZ]
//              [--allow-origin ORIGIN]... [--no-loopback] [--backend TEXT] [--max-viewers N]
//              [--sndbuf BYTES] [--metrics-host H] [--metrics-port N]
//
// Prints "WS ws://<host>:<port>" and "METRICS http://<host>:<port>/metrics" on stdout once it
// listens (port 0 = any free port, so a parent process can read the real one). Stops on SIGINT
// or SIGTERM: closes every viewer with 1001 (going away) and exits 0.
#include <pthread.h>
#include <signal.h>
#include <sys/signalfd.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>
#include <vector>

#include "rcs/api/validation.hpp"
#include "rcs/bridge/bridge.hpp"
#include "rcs/common/log.hpp"
#include "rcs/obs/metrics_http.hpp"

namespace {

constexpr const char* kVersion = "rcs-bridge 0.1";

[[noreturn]] void usage(const char* argv0) {
  std::fprintf(
      stderr,
      "usage: %s [options]\n"
      "  --api EP            controller ROUTER endpoint      (default tcp://127.0.0.1:5555)\n"
      "  --state EP          controller PUB endpoint         (default tcp://127.0.0.1:5556)\n"
      "  --host H            WebSocket listen address        (default 0.0.0.0)\n"
      "  --port N            WebSocket port, 0 = any         (default 8765)\n"
      "  --scene URL         hello.scene.bundle for the viewer (default data/seed0/bundle.json)\n"
      "  --items a,b,...     item names; index = box id      (default box_00,...,box_11)\n"
      "  --item-poses        stream the items' poses from the controller's state (rcs_server\n"
      "                      on the plant); --items must then be the bundle's body names\n"
      "  --heartbeat-ms MS   Ping the controller this often while a viewer is connected,\n"
      "                      0 = never (default 100; rcs_server stops a job without them)\n"
      "  --stream-hz HZ      state messages per second       (default 60)\n"
      "  --status-hz HZ      periodic status per second      (default 5)\n"
      "  --allow-origin O    also accept browser pages from O (repeatable; '*' = any)\n"
      "  --no-loopback       do not accept http(s)://localhost pages by default\n"
      "  --backend TEXT      what serves the API, shown in the viewer (e.g. 'rcs_api_demo')\n"
      "  --max-viewers N     connections at once             (default 32)\n"
      "  --sndbuf BYTES      SO_SNDBUF per viewer, 0 = kernel default (default 65536)\n"
      "  --metrics-host H    Prometheus /metrics address     (default 0.0.0.0)\n"
      "  --metrics-port N    /metrics port, 0 = any, -1 = off (default 9101)\n",
      argv0);
  std::exit(2);
}

std::vector<std::string> split(const std::string& s) {
  std::vector<std::string> out;
  std::size_t start = 0;
  while (start <= s.size()) {
    const std::size_t comma = s.find(',', start);
    const std::string part = s.substr(start, comma == std::string::npos ? comma : comma - start);
    if (!part.empty()) out.push_back(part);
    if (comma == std::string::npos) break;
    start = comma + 1;
  }
  return out;
}

double positive(const char* text, const char* argv0) {
  char* end = nullptr;
  const double v = std::strtod(text, &end);
  if (end == text || *end != '\0' || !(v > 0.0)) usage(argv0);
  return v;
}

long integer(const char* text, const char* argv0) {
  char* end = nullptr;
  const long v = std::strtol(text, &end, 10);
  if (end == text || *end != '\0') usage(argv0);
  return v;
}

}  // namespace

int main(int argc, char** argv) {
  using namespace rcs::bridge;
  BridgeConfig cfg;
  std::string metrics_host = "0.0.0.0";
  long metrics_port = 9101;
  std::string backend;
  std::vector<std::string> items;
  bool item_poses = false;
  long heartbeat_ms = 100;
  for (int i = 0; i < 12; ++i) {
    char name[16];
    std::snprintf(name, sizeof name, "box_%02d", i);
    items.emplace_back(name);
  }
  cfg.translator.hello.scene_bundle = "data/seed0/bundle.json";

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> const char* {
      if (i + 1 >= argc) usage(argv[0]);
      return argv[++i];
    };
    if (a == "--api") {
      cfg.api_endpoint = next();
    } else if (a == "--state") {
      cfg.state_endpoint = next();
    } else if (a == "--host") {
      cfg.listen_host = next();
    } else if (a == "--port") {
      cfg.listen_port = static_cast<int>(integer(next(), argv[0]));
    } else if (a == "--scene") {
      cfg.translator.hello.scene_bundle = next();
    } else if (a == "--items") {
      items = split(next());
    } else if (a == "--item-poses") {
      item_poses = true;
    } else if (a == "--heartbeat-ms") {
      heartbeat_ms = integer(next(), argv[0]);
      if (heartbeat_ms < 0) usage(argv[0]);
    } else if (a == "--stream-hz") {
      cfg.translator.stream_hz = positive(next(), argv[0]);
    } else if (a == "--status-hz") {
      cfg.translator.status_hz = positive(next(), argv[0]);
    } else if (a == "--allow-origin") {
      const std::string o = next();
      if (o == "*") {
        cfg.connection.handshake.origins.allow_any = true;
      } else {
        cfg.connection.handshake.origins.allowed.push_back(o);
      }
    } else if (a == "--no-loopback") {
      cfg.connection.handshake.origins.allow_loopback = false;
    } else if (a == "--backend") {
      backend = next();
    } else if (a == "--max-viewers") {
      cfg.max_viewers = static_cast<std::size_t>(std::max(1L, integer(next(), argv[0])));
    } else if (a == "--sndbuf") {
      cfg.connection.sndbuf_bytes = static_cast<int>(std::max(0L, integer(next(), argv[0])));
    } else if (a == "--metrics-host") {
      metrics_host = next();
    } else if (a == "--metrics-port") {
      metrics_port = integer(next(), argv[0]);
    } else {
      usage(argv[0]);
    }
  }
  if (items.empty()) usage(argv[0]);
  if (item_poses && items.size() > rcs::api::kMaxStateItems) {
    std::fprintf(stderr, "rcs_bridge: --item-poses streams at most %zu items\n",
                 rcs::api::kMaxStateItems);
    return 2;
  }
  cfg.translator.heartbeat = std::chrono::milliseconds(heartbeat_ms);

  live::HelloInfo& hello = cfg.translator.hello;
  hello.items = items;
  if (item_poses) hello.item_bodies = items;
  hello.server = std::string(kVersion) + (backend.empty() ? "" : " / " + backend);
  hello.channel_source = "controller state stream " + cfg.state_endpoint +
                         (backend.empty() ? std::string() : " (" + backend + ")");
  const rcs::api::ValidationLimits limits;
  for (int j = 0; j < 6; ++j) {
    hello.q_lower[static_cast<std::size_t>(j)] = limits.q_min[j];
    hello.q_upper[static_cast<std::size_t>(j)] = limits.q_max[j];
  }
  hello.q_limits_source =
      "API joint limits (rcs::api::ValidationLimits = jnt_range of "
      "arm-motion-control/models/ur5e_torque.xml)";
  hello.tau_limit = {150.0, 150.0, 150.0, 28.0, 28.0, 28.0};
  hello.tau_limits_source = "motor ctrlrange of arm-motion-control/models/ur5e_torque.xml";

  // Block the stop signals before any thread exists (ZeroMQ's I/O thread, the metrics server)
  // so they reach only the signalfd that the event loop polls.
  sigset_t stop_signals;
  sigemptyset(&stop_signals);
  sigaddset(&stop_signals, SIGINT);
  sigaddset(&stop_signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);
  const int sfd = ::signalfd(-1, &stop_signals, SFD_NONBLOCK | SFD_CLOEXEC);
  if (sfd < 0) {
    std::perror("rcs_bridge: signalfd");
    return 1;
  }

  rcs::obs::MetricsRegistry registry;
  Bridge bridge(cfg, registry);
  try {
    bridge.start();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "rcs_bridge: cannot start: %s\n", e.what());
    return 1;
  }
  rcs::obs::MetricsHttpServer http(registry);
  int bound_metrics = -1;
  if (metrics_port >= 0) {
    try {
      bound_metrics = http.start(metrics_host, static_cast<int>(metrics_port));
    } catch (const std::exception& e) {
      std::fprintf(stderr, "rcs_bridge: cannot serve /metrics: %s\n", e.what());
      return 1;
    }
  }

  std::printf("WS ws://%s:%d\n", cfg.listen_host.c_str(), bridge.port());
  if (bound_metrics >= 0) {
    std::printf("METRICS http://%s:%d/metrics\n", metrics_host.c_str(), bound_metrics);
  }
  std::fflush(stdout);
  rcs::log::info("rcs_bridge: %s, API %s, state %s, %zu items%s, stream %.0f Hz, heartbeat %ld ms",
                 kVersion, cfg.api_endpoint.c_str(), cfg.state_endpoint.c_str(), items.size(),
                 item_poses ? " (poses streamed)" : "", cfg.translator.stream_hz, heartbeat_ms);

  bridge.run(sfd);
  http.stop();
  ::close(sfd);
  const auto& m = bridge.metrics();
  std::printf("states_received %llu states_streamed %llu frames_sent %llu frames_dropped %llu\n",
              static_cast<unsigned long long>(m.states_received.value()),
              static_cast<unsigned long long>(m.states_streamed.value()),
              static_cast<unsigned long long>(m.frames_sent_stream.value() +
                                              m.frames_sent_reliable.value()),
              static_cast<unsigned long long>(m.frames_dropped.value()));
  return 0;
}
