// rcs_fieldbus_stress: torn-read stress of one process-image channel
// (bench/fieldbus/channel_stress.hpp).
//
//   --mode threads     one process: 1 writer thread and R reader threads on one mapping. This is
//                      the run for ThreadSanitizer, which sees every access.
//   --mode processes   R reader processes and 1 writer process (this binary re-executed with
//                      --role), each with its own mapping of a fresh shared-memory object: the
//                      real cross-process case. TSan cannot follow accesses across processes;
//                      the per-message checksum and the derived-word consistency check do.
//
// The writer stores N messages back to back (the worst case for the seqlock: a write is almost
// always in progress); readers load continuously until they have seen message N. Exit code 0
// only if no reader saw a torn, inconsistent or backwards message.
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "bench_env.hpp"
#include "channel_stress.hpp"
#include "json_writer.hpp"
#include "rcs/fieldbus/shared_memory.hpp"

extern char** environ;

namespace {

using namespace std::chrono_literals;
using rcs::bench::JsonWriter;
using rcs::bench::StressReadResult;
using rcs::fieldbus::ImageMapping;
using rcs::fieldbus::SharedMemory;

struct Options {
  std::string mode{"threads"};
  std::string role;  // internal: writer | reader
  std::string shm;
  std::uint64_t messages{1'000'000};
  int readers{2};
  double timeout_s{600.0};
  std::string out{"-"};
};

std::string format_result(const StressReadResult& r) {
  std::ostringstream s;
  s << r.loads << ' ' << r.failed_attempts << ' ' << r.checksum_errors << ' ' << r.inconsistent
    << ' ' << r.backwards << ' ' << r.distinct << ' ' << r.last << ' ' << (r.timed_out ? 1 : 0);
  return s.str();
}

bool parse_result(const std::string& text, StressReadResult& r) {
  std::istringstream s(text);
  int timed_out = 0;
  s >> r.loads >> r.failed_attempts >> r.checksum_errors >> r.inconsistent >> r.backwards >>
      r.distinct >> r.last >> timed_out;
  r.timed_out = timed_out != 0;
  return static_cast<bool>(s);
}

void write_reader(JsonWriter& json, const StressReadResult& r) {
  json.begin_object();
  json.field("ok", r.ok());
  json.field("loads", r.loads);
  json.field("failed_attempts", r.failed_attempts);
  json.field("checksum_errors", r.checksum_errors);
  json.field("inconsistent", r.inconsistent);
  json.field("backwards", r.backwards);
  json.field("distinct_messages_seen", r.distinct);
  json.field("last", r.last);
  json.field("timed_out", r.timed_out);
  json.end_object();
}

pid_t spawn_self(const std::vector<std::string>& args, const std::string& stdout_path) {
  std::vector<char*> argv;
  std::string self = "/proc/self/exe";
  argv.push_back(self.data());
  std::vector<std::string> copy = args;
  for (auto& a : copy) {
    argv.push_back(a.data());
  }
  argv.push_back(nullptr);
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  if (!stdout_path.empty()) {
    posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, stdout_path.c_str(),
                                     O_WRONLY | O_CREAT | O_TRUNC, 0644);
  }
  pid_t pid = -1;
  const int rc = posix_spawn(&pid, "/proc/self/exe", &actions, nullptr, argv.data(), environ);
  posix_spawn_file_actions_destroy(&actions);
  if (rc != 0) {
    std::fprintf(stderr, "posix_spawn failed: %d\n", rc);
    return -1;
  }
  return pid;
}

int wait_exit(pid_t pid) {
  int status = 0;
  if (waitpid(pid, &status, 0) != pid) {
    return -1;
  }
  return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
}

int run_role(const Options& o) {
  const ImageMapping map = ImageMapping::attach(o.shm, 5000ms);
  auto& channel = map.image().feedback;
  if (o.role == "writer") {
    rcs::bench::stress_write(channel, o.messages);
    return 0;
  }
  const StressReadResult r =
      rcs::bench::stress_read(channel, o.messages,
                              std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::duration<double>(o.timeout_s)));
  std::printf("%s\n", format_result(r).c_str());
  return r.ok() ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto value = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "missing value for %s\n", arg.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--mode") {
      o.mode = value();
    } else if (arg == "--role") {
      o.role = value();
    } else if (arg == "--shm") {
      o.shm = value();
    } else if (arg == "--messages") {
      o.messages = static_cast<std::uint64_t>(std::stod(value()));
    } else if (arg == "--readers") {
      o.readers = std::stoi(value());
    } else if (arg == "--timeout-s") {
      o.timeout_s = std::stod(value());
    } else if (arg == "--out") {
      o.out = value();
    } else {
      std::fprintf(stderr,
                   "usage: rcs_fieldbus_stress [--mode threads|processes] [--messages N] "
                   "[--readers R] [--timeout-s S] [--out FILE]\n");
      return 2;
    }
  }
  if (!o.role.empty()) {
    return run_role(o);
  }
  if (o.readers < 1 || (o.mode != "threads" && o.mode != "processes")) {
    std::fprintf(stderr, "bad --mode or --readers\n");
    return 2;
  }

  const std::string shm = "/rcs_stress_" + std::to_string(::getpid());
  SharedMemory::unlink(shm);
  const ImageMapping map = ImageMapping::create_or_reuse(shm);
  const auto timeout = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(o.timeout_s));

  std::vector<StressReadResult> results(static_cast<std::size_t>(o.readers));
  bool spawn_ok = true;
  const auto start = std::chrono::steady_clock::now();
  if (o.mode == "threads") {
    auto& channel = map.image().feedback;
    std::vector<std::thread> threads;
    for (auto& r : results) {
      threads.emplace_back([&channel, &r, &o, timeout] {
        r = rcs::bench::stress_read(channel, o.messages, timeout);
      });
    }
    std::thread writer([&channel, &o] { rcs::bench::stress_write(channel, o.messages); });
    writer.join();
    for (auto& t : threads) {
      t.join();
    }
  } else {
    const std::string n = std::to_string(o.messages);
    const std::string t = std::to_string(o.timeout_s);
    std::vector<pid_t> readers;
    std::vector<std::string> files;
    for (int i = 0; i < o.readers; ++i) {
      files.push_back("/tmp/rcs_stress_" + std::to_string(::getpid()) + "_" + std::to_string(i));
      readers.push_back(spawn_self(
          {"--role", "reader", "--shm", shm, "--messages", n, "--timeout-s", t}, files.back()));
    }
    std::this_thread::sleep_for(200ms);  // let the readers map the image and start polling
    const pid_t writer = spawn_self({"--role", "writer", "--shm", shm, "--messages", n}, "");
    spawn_ok = writer > 0 && wait_exit(writer) == 0;
    for (std::size_t i = 0; i < readers.size(); ++i) {
      const int rc = readers[i] > 0 ? wait_exit(readers[i]) : -1;
      std::ifstream in(files[i]);
      std::string line;
      std::getline(in, line);
      if (!parse_result(line, results[i])) {
        results[i].timed_out = true;  // no result: count as a failure
        spawn_ok = false;
      }
      if (rc != 0 && results[i].ok()) {
        spawn_ok = false;
      }
      std::remove(files[i].c_str());
    }
  }
  const double elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  SharedMemory::unlink(shm);

  bool ok = spawn_ok;
  std::uint64_t torn = 0;
  for (const auto& r : results) {
    ok = ok && r.ok() && r.last == o.messages;
    torn += r.checksum_errors + r.inconsistent + r.backwards;
  }

  JsonWriter json;
  json.field("benchmark", "fieldbus channel torn-read stress");
  json.field("mode", o.mode);
  json.field("messages", o.messages);
  json.field("message_bytes", static_cast<std::uint64_t>(sizeof(rcs::fieldbus::FeedbackMsg)));
  json.field("readers", o.readers);
  json.field("elapsed_s", elapsed);
  json.field("torn_or_bad_reads", torn);
  json.field("ok", ok);
  json.begin_array("reader_results");
  for (const auto& r : results) {
    write_reader(json, r);
  }
  json.end_array();
  rcs::bench::write_environment(json);
  if (!json.write_file(o.out)) {
    std::fprintf(stderr, "cannot write %s\n", o.out.c_str());
    return 1;
  }
  std::fprintf(stderr, "stress %s: %llu messages, %d readers, %.1f s, torn/bad reads %llu -> %s\n",
               o.mode.c_str(), static_cast<unsigned long long>(o.messages), o.readers, elapsed,
               static_cast<unsigned long long>(torn), ok ? "OK" : "FAIL");
  return ok ? 0 : 1;
}
