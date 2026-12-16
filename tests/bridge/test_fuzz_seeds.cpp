// Runs the fuzz target's property checks (fuzz/fuzz_ws.cpp) over the committed seed corpus in
// every test preset, so the properties hold without a libFuzzer build too.
#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <vector>

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size);

TEST(BridgeFuzzSeeds, EverySeedPassesTheFuzzProperties) {
  const std::filesystem::path dir = std::filesystem::path(RCS_BRIDGE_TEST_DATA_DIR) / "fuzz/seeds";
  ASSERT_TRUE(std::filesystem::is_directory(dir)) << dir;
  int n = 0;
  for (const auto& entry : std::filesystem::directory_iterator(dir)) {
    std::ifstream f(entry.path(), std::ios::binary);
    const std::vector<char> bytes{std::istreambuf_iterator<char>(f), {}};
    SCOPED_TRACE(entry.path().filename().string());
    EXPECT_EQ(
        LLVMFuzzerTestOneInput(reinterpret_cast<const std::uint8_t*>(bytes.data()), bytes.size()),
        0);
    ++n;
  }
  EXPECT_GE(n, 10);
}
