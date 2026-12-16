// rcs_server: the robot controller server.
//
// M0: prints build information. Later milestones add the RT loop (M1), fieldbus (M3), API (M4),
// job pipeline (M5), safety (M6) and metrics (M7).
#include <cstdio>
#include <cstring>

#include "rcs/build_info.hpp"
#include "rcs/common/log.hpp"

namespace {

void print_version() {
  std::printf("rcs_server %s (%s, %s, sanitizers='%s', alloc_guard=%s)\n",
              rcs::build_info::kVersion, rcs::build_info::kBuildType, rcs::build_info::kCompiler,
              rcs::build_info::kSanitizers, rcs::build_info::kAllocGuard ? "on" : "off");
}

}  // namespace

int main(int argc, char** argv) {
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--version") == 0) {
      print_version();
      return 0;
    }
    if (std::strcmp(argv[i], "--help") == 0) {
      std::printf("usage: rcs_server [--version] [--help]\n");
      return 0;
    }
    rcs::log::error("unknown argument '%s' (try --help)", argv[i]);
    return 2;
  }
  print_version();
  return 0;
}
