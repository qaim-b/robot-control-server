#include "rcs/obs/metrics_http.hpp"

#include <httplib.h>
#include <sys/socket.h>

#include <atomic>
#include <stdexcept>
#include <string>
#include <thread>

namespace rcs::obs {

struct MetricsHttpServer::Impl {
  explicit Impl(const MetricsRegistry& reg) : registry(reg) {}

  const MetricsRegistry& registry;
  httplib::Server server;
  std::thread thread;
  std::atomic<std::uint64_t> scrapes{0};
  std::atomic<bool> running{false};
};

MetricsHttpServer::MetricsHttpServer(const MetricsRegistry& registry)
    : impl_(std::make_unique<Impl>(registry)) {
  Impl* impl = impl_.get();
  // httplib's default socket options add SO_REUSEPORT, which lets a second server bind the same
  // port and silently share the scrapes. Keep only SO_REUSEADDR (fast restart after TIME_WAIT).
  impl->server.set_socket_options([](socket_t sock) {
    int yes = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
  });
  impl->server.Get("/metrics", [impl](const httplib::Request&, httplib::Response& res) {
    std::string body;
    body.reserve(16 * 1024);
    impl->registry.render_to(body);
    res.set_content(std::move(body), MetricsRegistry::kContentType);
    impl->scrapes.fetch_add(1, std::memory_order_relaxed);
  });
  impl->server.Get("/healthz", [](const httplib::Request&, httplib::Response& res) {
    res.set_content("ok\n", "text/plain");
  });
}

MetricsHttpServer::~MetricsHttpServer() {
  stop();
}

int MetricsHttpServer::start(const std::string& host, int port) {
  if (impl_->thread.joinable()) {
    throw std::logic_error("MetricsHttpServer::start called twice");
  }
  const int bound = port == 0 ? impl_->server.bind_to_any_port(host)
                              : (impl_->server.bind_to_port(host, port) ? port : -1);
  if (bound <= 0) {
    throw std::runtime_error("metrics: cannot bind http://" + host + ":" + std::to_string(port));
  }
  port_ = bound;
  impl_->running.store(true, std::memory_order_release);
  impl_->thread = std::thread([impl = impl_.get()] {
    impl->server.listen_after_bind();
    impl->running.store(false, std::memory_order_release);
  });
  // httplib's stop() is a no-op until the accept loop runs, so a stop() right after start()
  // would otherwise leave listen_after_bind() blocked forever.
  impl_->server.wait_until_ready();
  return bound;
}

void MetricsHttpServer::stop() {
  if (impl_->thread.joinable()) {
    impl_->server.stop();
    impl_->thread.join();
  }
}

bool MetricsHttpServer::running() const noexcept {
  return impl_->running.load(std::memory_order_acquire);
}

std::uint64_t MetricsHttpServer::scrapes() const noexcept {
  return impl_->scrapes.load(std::memory_order_relaxed);
}

}  // namespace rcs::obs
