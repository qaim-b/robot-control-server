// Replays the fuzz seed corpus and every saved crash input through the fuzz target's checks, so
// that a decoder bug found by libFuzzer stays fixed in ordinary (gcc, ASan, TSan) test runs.
#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <vector>

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size);

namespace {

namespace fs = std::filesystem;

std::vector<fs::path> inputs(const char* sub) {
  std::vector<fs::path> files;
  const fs::path dir = fs::path(RCS_API_TEST_DATA_DIR) / "fuzz" / sub;
  if (!fs::exists(dir)) return files;
  for (const auto& e : fs::directory_iterator(dir)) {
    if (e.is_regular_file() && e.path().filename() != "README.md") files.push_back(e.path());
  }
  return files;
}

void replay(const fs::path& p) {
  std::ifstream f(p, std::ios::binary);
  const std::vector<char> raw((std::istreambuf_iterator<char>(f)),
                              std::istreambuf_iterator<char>());
  std::vector<std::uint8_t> bytes(raw.begin(), raw.end());
  EXPECT_EQ(LLVMFuzzerTestOneInput(bytes.data(), bytes.size()), 0) << p;
}

TEST(FuzzRegressions, SeedCorpusPassesTheFuzzChecks) {
  const auto files = inputs("seeds");
  EXPECT_GE(files.size(), 10U) << "seed corpus missing";
  for (const auto& p : files) replay(p);
}

TEST(FuzzRegressions, SavedCrashInputsStayFixed) {
  // Every input libFuzzer ever crashed on is copied to tests/api/fuzz/regressions/.
  for (const auto& p : inputs("regressions")) replay(p);
}

}  // namespace
