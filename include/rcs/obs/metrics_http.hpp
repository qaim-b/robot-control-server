// HTTP exporter for the metrics registry (cpp-httplib), on its own non-RT threads.
//
//   GET /metrics   Prometheus text exposition format 0.0.4 (MetricsRegistry::render)
//   GET /healthz   "ok"
//
// httplib.h stays out of this header (pimpl): it is large, and only metrics_http.cpp needs it.
#pragma once

#include <memory>
#include <string>

#include "rcs/obs/metrics.hpp"

namespace rcs::obs {

class MetricsHttpServer {
 public:
  /// `registry` must outlive the server.
  explicit MetricsHttpServer(const MetricsRegistry& registry);
  /// Stops the server if it is running.
  ~MetricsHttpServer();

  MetricsHttpServer(const MetricsHttpServer&) = delete;
  MetricsHttpServer& operator=(const MetricsHttpServer&) = delete;
  MetricsHttpServer(MetricsHttpServer&&) = delete;
  MetricsHttpServer& operator=(MetricsHttpServer&&) = delete;

  /// Binds `host:port` (port 0 = any free port) and serves on a background thread. Returns the
  /// bound port. Throws std::runtime_error if it cannot bind, std::logic_error if already running.
  int start(const std::string& host, int port);

  /// Stops serving and joins the thread. Safe to call more than once.
  void stop();

  [[nodiscard]] int port() const noexcept { return port_; }
  [[nodiscard]] bool running() const noexcept;
  /// Number of /metrics responses served.
  [[nodiscard]] std::uint64_t scrapes() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  int port_{-1};
};

}  // namespace rcs::obs
