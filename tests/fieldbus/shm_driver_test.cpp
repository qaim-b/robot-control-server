// ShmDriver (server side) and PlantLink (plant side) against each other, cycle by cycle, with no
// threads and no clock dependence: every detection is checked to the exact cycle.
#include "rcs/fieldbus/shm_driver.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <thread>

#include "rcs/fieldbus/plant_link.hpp"
#include "rcs/rt/alloc_guard.hpp"
#include "shm_test_util.hpp"

namespace {

using namespace std::chrono_literals;
using rcs::driver::CommandMode;
using rcs::driver::DriverResult;
using rcs::driver::JointCommand;
using rcs::driver::JointState;
using rcs::fieldbus::CommandInput;
using rcs::fieldbus::FeedbackMsg;
using rcs::fieldbus::PlantLink;
using rcs::fieldbus::PlantLinkConfig;
using rcs::fieldbus::ShmDriver;
using rcs::fieldbus::ShmDriverConfig;
using rcs::testing::ShmNameGuard;
using rcs::testing::unique_shm_name;

class FieldbusLink : public ::testing::Test {
 protected:
  void SetUp() override { make(1, 1); }

  void make(std::uint32_t server_tolerance, std::uint32_t plant_tolerance) {
    driver_.reset();
    plant_.reset();
    PlantLinkConfig pc;
    pc.shm_name = guard_.name();
    pc.stale_tolerance = plant_tolerance;
    pc.writer_check = 0ms;
    plant_ = std::make_unique<PlantLink>(pc);
    ShmDriverConfig dc;
    dc.shm_name = guard_.name();
    dc.stale_tolerance = server_tolerance;
    dc.attach_timeout = 100ms;
    dc.writer_check = 0ms;
    driver_ = std::make_unique<ShmDriver>(dc);
  }

  /// One plant cycle: read the command, publish a feedback message for it.
  CommandInput plant_cycle(std::uint32_t extra_status = 0) {
    const CommandInput in = plant_->read_command();
    FeedbackMsg fb{};
    fb.heartbeat = ++plant_heartbeat_;
    fb.stamp_ns = in.read_ns + 1000;
    fb.cmd_read_ns = in.read_ns;
    fb.cmd_heartbeat = in.cmd.heartbeat;
    fb.cmd_session = in.cmd.session;
    fb.cmd_stamp_ns = in.cmd.stamp_ns;
    fb.status = (in.apply ? 0U : rcs::fieldbus::kStatusBraking | in.reason) | extra_status;
    for (std::size_t i = 0; i < 6; ++i) {
      fb.q[i] = static_cast<double>(plant_heartbeat_) + 0.1 * static_cast<double>(i);
    }
    plant_->write_feedback(fb);
    return in;
  }

  DriverResult server_write(double qd0 = 0.0) {
    JointCommand cmd;
    cmd.mode = CommandMode::kVelocity;
    cmd.qd[0] = qd0;
    cmd.tau_limit.fill(10.0);
    return driver_->write(cmd);
  }

  ShmNameGuard guard_{unique_shm_name("link")};
  std::unique_ptr<PlantLink> plant_;
  std::unique_ptr<ShmDriver> driver_;
  std::uint64_t plant_heartbeat_{0};
  JointState state_{};
};

TEST_F(FieldbusLink, ServerIsNotConnectedUntilThePlantPublishes) {
  EXPECT_EQ(driver_->read(state_), DriverResult::kNotConnected);
  EXPECT_FALSE(driver_->status().connected);
  plant_cycle();
  EXPECT_EQ(driver_->read(state_), DriverResult::kOk);
  EXPECT_TRUE(driver_->status().connected);
  EXPECT_EQ(state_.seq, 1U);
  EXPECT_DOUBLE_EQ(state_.q[2], 1.2);
}

TEST_F(FieldbusLink, ServerBridgesOneMissedCycleThenDeclaresThePlantLost) {
  plant_cycle();
  ASSERT_EQ(driver_->read(state_), DriverResult::kOk);
  // The plant stops. Cycle 1: the previous sample again (a bridged missed cycle).
  EXPECT_EQ(driver_->read(state_), DriverResult::kOk);
  EXPECT_EQ(state_.seq, 1U) << "a bridged sample keeps its seq";
  EXPECT_TRUE(driver_->status().connected);
  // Cycle 2: beyond the tolerance of 1 -> plant lost.
  EXPECT_EQ(driver_->read(state_), DriverResult::kNotConnected);
  EXPECT_FALSE(driver_->status().connected);
  EXPECT_EQ(driver_->status().last_read, DriverResult::kNotConnected);
  auto s = driver_->link_stats();
  EXPECT_EQ(s.missed_cycles, 2U);
  EXPECT_EQ(s.bridged_cycles, 1U);
  EXPECT_EQ(s.plant_lost_events, 1U);
  EXPECT_EQ(s.current_stale_streak, 2U);

  // The plant comes back: connected again, and the streak of 2 is recorded.
  plant_cycle();
  EXPECT_EQ(driver_->read(state_), DriverResult::kOk);
  EXPECT_TRUE(driver_->status().connected);
  s = driver_->link_stats();
  EXPECT_EQ(s.stale_streaks[1], 1U);
  EXPECT_EQ(s.max_stale_streak, 2U);
  EXPECT_EQ(s.plant_lost_events, 1U);
}

TEST_F(FieldbusLink, ZeroToleranceLosesThePlantOnTheFirstMissedCycle) {
  make(0, 1);
  plant_cycle();
  ASSERT_EQ(driver_->read(state_), DriverResult::kOk);
  EXPECT_EQ(driver_->read(state_), DriverResult::kNotConnected);
}

TEST_F(FieldbusLink, ALargerToleranceBridgesMoreCycles) {
  make(3, 1);
  plant_cycle();
  ASSERT_EQ(driver_->read(state_), DriverResult::kOk);
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(driver_->read(state_), DriverResult::kOk) << "missed cycle " << i + 1;
  }
  EXPECT_EQ(driver_->read(state_), DriverResult::kNotConnected);
}

TEST_F(FieldbusLink, ChecksumMismatchIsAReadFailure) {
  plant_cycle();
  // Corrupt one payload word behind the seqlock's back (the seqlock itself cannot see this).
  auto& word = driver_->image().feedback.data[14];
  word.store(word.load() ^ 0x10U);
  EXPECT_EQ(driver_->read(state_), DriverResult::kReadFailed);
  EXPECT_EQ(driver_->link_stats().checksum_errors, 1U);
  EXPECT_EQ(state_.seq, 0U) << "out must be unchanged on error";
}

TEST_F(FieldbusLink, RoundTripIsMeasuredFromTheEcho) {
  plant_cycle();  // the plant runs before the server has written anything
  ASSERT_EQ(driver_->read(state_), DriverResult::kOk);
  for (int k = 0; k < 5; ++k) {
    server_write();
    plant_cycle();
    ASSERT_EQ(driver_->read(state_), DriverResult::kOk);
  }
  const auto s = driver_->link_stats();
  EXPECT_EQ(s.round_trip_cycles[0], 5U) << "every echo was of our latest command";
  EXPECT_EQ(driver_->latency().round_trip.count(), 5U);
  EXPECT_EQ(driver_->latency().plant_step.count(), 5U);
  const auto step = driver_->latency().plant_step.snapshot();
  EXPECT_EQ(step.min_ns, 1000U);  // stamp - read time written by plant_cycle()
}

TEST_F(FieldbusLink, AnEchoOfAnOlderCommandCountsAsALongerRoundTrip) {
  server_write();
  plant_cycle();
  server_write();  // the plant misses this one before the server reads
  ASSERT_EQ(driver_->read(state_), DriverResult::kOk);
  EXPECT_EQ(driver_->link_stats().round_trip_cycles[1], 1U);
}

TEST_F(FieldbusLink, PlantBrakingOnOurCommandsIsADeviceFault) {
  server_write();
  plant_cycle(rcs::fieldbus::kStatusBraking | rcs::fieldbus::kStatusServerTimeout);
  EXPECT_EQ(driver_->read(state_), DriverResult::kDeviceFault);
  EXPECT_EQ(driver_->link_stats().device_fault_reads, 1U);
}

TEST_F(FieldbusLink, PlantBrakingBeforeItHasSeenUsIsNotAFault) {
  // At start-up the plant brakes because no server was there; its echo is not ours.
  const CommandInput in = plant_cycle();
  EXPECT_FALSE(in.apply);
  EXPECT_EQ(in.reason, rcs::fieldbus::kStatusServerTimeout);
  EXPECT_EQ(driver_->read(state_), DriverResult::kOk);
}

TEST_F(FieldbusLink, SimulationFaultIsADeviceFault) {
  plant_cycle(rcs::fieldbus::kStatusSimFault);
  EXPECT_EQ(driver_->read(state_), DriverResult::kDeviceFault);
}

TEST_F(FieldbusLink, PlantBrakesUntilTheFirstCommandThenFollows) {
  CommandInput in = plant_cycle();
  EXPECT_FALSE(in.apply);
  EXPECT_EQ(in.reason, rcs::fieldbus::kStatusServerTimeout);
  server_write(0.5);
  in = plant_cycle();
  EXPECT_TRUE(in.apply);
  EXPECT_TRUE(in.fresh);
  EXPECT_DOUBLE_EQ(in.cmd.qd[0], 0.5);
  EXPECT_TRUE(plant_->stats().server_link);
}

TEST_F(FieldbusLink, PlantBridgesOneMissedCommandThenBrakes) {
  server_write(0.5);
  ASSERT_TRUE(plant_cycle().apply);
  // The server stops writing. Plant cycle 1: apply the previous command again.
  CommandInput in = plant_cycle();
  EXPECT_TRUE(in.apply);
  EXPECT_FALSE(in.fresh);
  EXPECT_EQ(in.stale_cycles, 1U);
  // Plant cycle 2: server timeout -> brake.
  in = plant_cycle();
  EXPECT_FALSE(in.apply);
  EXPECT_EQ(in.reason, rcs::fieldbus::kStatusServerTimeout);
  EXPECT_EQ(plant_->stats().server_timeouts, 1U);
  EXPECT_FALSE(plant_->stats().server_link);
  // The server comes back: the plant follows again.
  server_write(0.25);
  in = plant_cycle();
  EXPECT_TRUE(in.apply);
  EXPECT_DOUBLE_EQ(in.cmd.qd[0], 0.25);
}

TEST_F(FieldbusLink, DestroyingTheDriverDisablesThePlantImmediately) {
  server_write(0.5);
  ASSERT_TRUE(plant_cycle().apply);
  driver_.reset();  // clean server shutdown
  const CommandInput in = plant_cycle();
  EXPECT_FALSE(in.apply);
  EXPECT_EQ(in.reason, rcs::fieldbus::kStatusDisabled);
  EXPECT_TRUE(in.fresh) << "the disable command is a fresh command";
}

TEST_F(FieldbusLink, ANewServerSessionIsFreshEvenWithTheSameHeartbeat) {
  server_write();
  ASSERT_TRUE(plant_cycle().fresh);
  // Server crash (no destructor): emulate by building a second driver while the first is gone.
  driver_.reset();
  ASSERT_TRUE(plant_cycle().fresh);  // the disable message
  ShmDriverConfig dc;
  dc.shm_name = guard_.name();
  dc.writer_check = 0ms;
  driver_ = std::make_unique<ShmDriver>(dc);
  server_write();  // heartbeat 1 again, new session
  const CommandInput in = plant_cycle();
  EXPECT_TRUE(in.fresh);
  EXPECT_TRUE(in.apply);
  EXPECT_EQ(plant_->stats().server_sessions, 2U);
}

TEST_F(FieldbusLink, LeftoverFeedbackFromADeadPlantIsNotFresh) {
  plant_cycle();
  // The plant dies; a server that attaches now must not take its last message as live data.
  plant_.reset();
  ShmDriverConfig dc;
  dc.shm_name = guard_.name();
  dc.writer_check = 0ms;
  driver_ = std::make_unique<ShmDriver>(dc);
  EXPECT_EQ(driver_->read(state_), DriverResult::kNotConnected);
}

TEST_F(FieldbusLink, ASecondServerIsRefusedWhileTheFirstIsWriting) {
  std::atomic<bool> stop{false};
  std::thread first([&] {
    while (!stop.load()) {
      static_cast<void>(server_write());
      std::this_thread::sleep_for(1ms);
    }
  });
  while (driver_->image().command.version() == 0) {
    std::this_thread::sleep_for(1ms);
  }
  ShmDriverConfig dc;
  dc.shm_name = guard_.name();
  dc.writer_check = 50ms;
  EXPECT_THROW(ShmDriver second(dc), std::runtime_error);
  stop.store(true);
  first.join();
}

TEST_F(FieldbusLink, ASecondPlantIsRefusedWhileTheFirstIsWriting) {
  std::atomic<bool> stop{false};
  std::thread first([&] {
    while (!stop.load()) {
      plant_cycle();
      std::this_thread::sleep_for(1ms);
    }
  });
  while (plant_->image().feedback.version() == 0) {
    std::this_thread::sleep_for(1ms);
  }
  PlantLinkConfig pc;
  pc.shm_name = guard_.name();
  pc.writer_check = 50ms;
  EXPECT_THROW(PlantLink second(pc), std::runtime_error);
  stop.store(true);
  first.join();
}

TEST_F(FieldbusLink, ServerFailsToAttachWithoutAPlant) {
  ShmDriverConfig dc;
  dc.shm_name = unique_shm_name("noplant");
  dc.attach_timeout = 5ms;
  EXPECT_THROW(ShmDriver d(dc), std::runtime_error);
}

TEST_F(FieldbusLink, ConfigValidation) {
  ShmDriverConfig dc;
  dc.shm_name = "bad";
  EXPECT_THROW(dc.validate(), std::invalid_argument);
  dc.shm_name = "/ok";
  dc.read_attempts = 0;
  EXPECT_THROW(dc.validate(), std::invalid_argument);
  PlantLinkConfig pc;
  pc.read_attempts = 0;
  EXPECT_THROW(pc.validate(), std::invalid_argument);
}

TEST_F(FieldbusLink, TheCyclePathDoesNotAllocate) {
  // In guard builds any allocation on a thread flagged RT aborts the test.
  server_write();
  plant_cycle();
  {
    const rcs::rt::ScopedRtFlag rt;
    for (int i = 0; i < 100; ++i) {
      static_cast<void>(driver_->write(JointCommand{}));
      const CommandInput in = plant_->read_command();
      FeedbackMsg fb{};
      fb.heartbeat = ++plant_heartbeat_;
      fb.cmd_heartbeat = in.cmd.heartbeat;
      fb.cmd_session = in.cmd.session;
      plant_->write_feedback(fb);
      static_cast<void>(driver_->read(state_));
    }
  }
  EXPECT_EQ(driver_->link_stats().fresh_samples, 100U);
}

}  // namespace
