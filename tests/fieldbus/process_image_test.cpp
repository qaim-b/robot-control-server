// Process image: layout, creation, attaching, validation and the message checksum.
#include "rcs/fieldbus/process_image.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstring>
#include <stdexcept>
#include <string>

#include "rcs/fieldbus/shared_memory.hpp"
#include "shm_test_util.hpp"

namespace {

using namespace std::chrono_literals;
using rcs::fieldbus::CommandMsg;
using rcs::fieldbus::FeedbackMsg;
using rcs::fieldbus::ImageMapping;
using rcs::fieldbus::ProcessImage;
using rcs::fieldbus::SharedMemory;
using rcs::testing::ShmNameGuard;
using rcs::testing::unique_shm_name;

TEST(ProcessImage, LayoutIsFixedAndChannelsSitOnTheirOwnCacheLines) {
  // The static_asserts in process_image.hpp pin the layout at compile time; this checks the
  // properties that matter for the protocol at run time too.
  EXPECT_EQ(sizeof(ProcessImage), 1664U);
  EXPECT_EQ(offsetof(ProcessImage, scene) % 128, 0U);
  EXPECT_EQ(offsetof(ProcessImage, command) % 128, 0U);
  EXPECT_EQ(offsetof(ProcessImage, feedback) % 128, 0U);
  EXPECT_GE(offsetof(ProcessImage, feedback) - offsetof(ProcessImage, command),
            sizeof(rcs::fieldbus::ShmSeqlock<CommandMsg>));
  EXPECT_TRUE(std::atomic<std::uint64_t>::is_always_lock_free);
}

TEST(ProcessImage, CreatedImageIsVisibleThroughASecondMapping) {
  const ShmNameGuard guard(unique_shm_name("img"));
  const ImageMapping plant = ImageMapping::create_or_reuse(guard.name());
  EXPECT_TRUE(plant.initialised_here());
  EXPECT_FALSE(plant.replaced());
  const ImageMapping server = ImageMapping::attach(guard.name(), 100ms);
  // Two mappings of one object: different virtual addresses, the same memory.
  EXPECT_NE(&plant.image(), &server.image());
  EXPECT_EQ(rcs::fieldbus::header_problem(server.image().header), "");

  FeedbackMsg fb{};
  fb.heartbeat = 7;
  fb.session = 42;
  fb.q[3] = 1.25;
  rcs::fieldbus::seal(fb);
  plant.image().feedback.store(fb);
  FeedbackMsg got{};
  ASSERT_TRUE(server.image().feedback.try_load(got));
  EXPECT_EQ(std::memcmp(&got, &fb, sizeof fb), 0);
}

TEST(ProcessImage, AttachTimesOutWhenThereIsNoImage) {
  const ShmNameGuard guard(unique_shm_name("missing"));
  try {
    static_cast<void>(ImageMapping::attach(guard.name(), 5ms));
    FAIL() << "attach should have thrown";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("does not exist"), std::string::npos) << e.what();
  }
}

TEST(ProcessImage, AttachRejectsAnImageOfAnotherVersion) {
  const ShmNameGuard guard(unique_shm_name("version"));
  const ImageMapping plant = ImageMapping::create_or_reuse(guard.name());
  plant.image().header.version.store(rcs::fieldbus::kImageVersion + 1);
  try {
    static_cast<void>(ImageMapping::attach(guard.name(), 5ms));
    FAIL() << "attach should have thrown";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("layout version"), std::string::npos) << e.what();
  }
}

TEST(ProcessImage, PlantReusesAValidImageAndKeepsItsData) {
  const ShmNameGuard guard(unique_shm_name("reuse"));
  {
    const ImageMapping first = ImageMapping::create_or_reuse(guard.name());
    CommandMsg cmd{};
    cmd.heartbeat = 99;
    cmd.session = 5;
    rcs::fieldbus::seal(cmd);
    first.image().command.store(cmd);
  }
  const ImageMapping second = ImageMapping::create_or_reuse(guard.name());
  EXPECT_FALSE(second.initialised_here());
  CommandMsg got{};
  ASSERT_TRUE(second.image().command.try_load(got));
  EXPECT_EQ(got.heartbeat, 99U);
}

TEST(ProcessImage, PlantReplacesAnObjectOfTheWrongSize) {
  const ShmNameGuard guard(unique_shm_name("size"));
  {
    const SharedMemory junk(guard.name(), 100, SharedMemory::Mode::kCreateOrOpen);
    ASSERT_TRUE(junk.created());
  }
  const ImageMapping plant = ImageMapping::create_or_reuse(guard.name());
  EXPECT_TRUE(plant.replaced());
  EXPECT_TRUE(plant.initialised_here());
  EXPECT_EQ(rcs::fieldbus::header_problem(plant.image().header), "");
}

TEST(ProcessImage, PlantReinitialisesAnImageWithBadMagic) {
  const ShmNameGuard guard(unique_shm_name("magic"));
  {
    const ImageMapping first = ImageMapping::create_or_reuse(guard.name());
    first.image().header.magic.store(0xdeadbeef);
  }
  const ImageMapping second = ImageMapping::create_or_reuse(guard.name());
  EXPECT_TRUE(second.replaced());
  EXPECT_EQ(rcs::fieldbus::header_problem(second.image().header), "");
}

TEST(ProcessImage, RejectsInvalidNames) {
  for (const char* bad : {"", "/", "noslash", "/a/b"}) {
    EXPECT_THROW(rcs::fieldbus::validate_shm_name(bad), std::invalid_argument) << bad;
  }
  EXPECT_THROW(rcs::fieldbus::validate_shm_name("/" + std::string(251, 'x')),
               std::invalid_argument);
  EXPECT_NO_THROW(rcs::fieldbus::validate_shm_name("/rcs_fieldbus"));
}

TEST(Checksum, DetectsAChangeInAnySingleWordAndBit) {
  FeedbackMsg fb{};
  fb.heartbeat = 123;
  fb.session = 0xabcdef;
  for (std::size_t i = 0; i < 6; ++i) {
    fb.q[i] = 0.1 * static_cast<double>(i);
    fb.qd[i] = -0.2 * static_cast<double>(i);
  }
  rcs::fieldbus::seal(fb);
  ASSERT_TRUE(rcs::fieldbus::checksum_ok(fb));
  constexpr std::size_t kWords = offsetof(FeedbackMsg, checksum) / 8;
  for (std::size_t w = 0; w < kWords; ++w) {
    for (unsigned bit : {0U, 17U, 52U, 63U}) {
      FeedbackMsg bad = fb;
      std::uint64_t word = 0;
      auto* bytes = reinterpret_cast<unsigned char*>(&bad);
      std::memcpy(&word, bytes + w * 8, 8);
      word ^= std::uint64_t{1} << bit;
      std::memcpy(bytes + w * 8, &word, 8);
      EXPECT_FALSE(rcs::fieldbus::checksum_ok(bad)) << "word " << w << " bit " << bit;
    }
  }
}

TEST(Checksum, DetectsAMixOfTwoMessages) {
  // A torn read takes some words from one message and the rest from the next.
  FeedbackMsg a{};
  FeedbackMsg b{};
  for (std::size_t i = 0; i < 6; ++i) {
    a.q[i] = 1.0 + static_cast<double>(i);
    b.q[i] = 1.001 + static_cast<double>(i);
  }
  a.heartbeat = 10;
  b.heartbeat = 11;
  rcs::fieldbus::seal(a);
  rcs::fieldbus::seal(b);
  constexpr std::size_t kWords = sizeof(FeedbackMsg) / 8;
  for (std::size_t split = 1; split < kWords; ++split) {
    FeedbackMsg mix = a;
    std::memcpy(reinterpret_cast<unsigned char*>(&mix) + split * 8,
                reinterpret_cast<const unsigned char*>(&b) + split * 8, (kWords - split) * 8);
    EXPECT_FALSE(rcs::fieldbus::checksum_ok(mix)) << "split at word " << split;
  }
}

}  // namespace
