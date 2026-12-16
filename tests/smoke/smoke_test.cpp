// M0 smoke test: the toolchain, the generated build header and the logging library work.
#include <gtest/gtest.h>

#include <string>

#include "rcs/build_info.hpp"
#include "rcs/common/log.hpp"

namespace {

TEST(Smoke, BuildInfoIsPopulated) {
  EXPECT_STREQ(rcs::build_info::kVersion, "0.1.0");
  EXPECT_NE(std::string(rcs::build_info::kCompiler).find_first_not_of(' '), std::string::npos);
  EXPECT_GT(std::string(rcs::build_info::kBuildType).size(), 0U);
}

TEST(Smoke, LogLevelFiltersMessages) {
  rcs::log::set_level(rcs::log::Level::kWarn);
  testing::internal::CaptureStderr();
  rcs::log::info("hidden %d", 1);
  rcs::log::warn("shown %d", 2);
  const std::string out = testing::internal::GetCapturedStderr();
  rcs::log::set_level(rcs::log::Level::kInfo);
  EXPECT_EQ(out.find("hidden"), std::string::npos);
  EXPECT_NE(out.find("[rcs warn] shown 2"), std::string::npos);
}

}  // namespace
