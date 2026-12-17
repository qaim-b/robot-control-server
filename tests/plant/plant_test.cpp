// The MuJoCo plant behind the fieldbus, driven from the server side through a real ShmDriver.
//
// PlantSim.*      cycle by cycle on simulated time (plant.step and the server's read/write
//                 interleaved by hand): exact cycle counts, no timing dependence.
// PlantRealTime.* both sides on their own 1 kHz RtThreads in one process (the cross-thread
//                 variant that TSan can check; rcs_fieldbus_faults does it with processes).
#include "rcs/plant/plant.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>

#include "rcs/control/control_cycle.hpp"
#include "rcs/fieldbus/shm_driver.hpp"
#include "rcs/obs/metrics.hpp"
#include "rcs/rt/clock.hpp"
#include "rcs/rt/rt_thread.hpp"
#include "shm_test_util.hpp"

namespace {

using namespace std::chrono_literals;
using rcs::driver::CommandMode;
using rcs::driver::DriverResult;
using rcs::driver::JointCommand;
using rcs::driver::JointState;
using rcs::driver::JointVector;
using rcs::fieldbus::ShmDriver;
using rcs::fieldbus::ShmDriverConfig;
using rcs::plant::Plant;
using rcs::plant::PlantOptions;
using rcs::testing::ShmNameGuard;
using rcs::testing::unique_shm_name;

constexpr std::int64_t kPeriod = 1'000'000;

double max_abs_diff(const JointVector& a, const JointVector& b) {
  double m = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    m = std::max(m, std::abs(a[i] - b[i]));
  }
  return m;
}

double max_abs(const JointVector& v) {
  double m = 0.0;
  for (const double x : v) {
    m = std::max(m, std::abs(x));
  }
  return m;
}

class PlantSim : public ::testing::Test {
 protected:
  PlantSim() {
    PlantOptions options;
    options.shm_name = guard_.name();
    options.boxes = 0;  // the bare cell: same arm, faster model
    plant_ = std::make_unique<Plant>(options);
    ShmDriverConfig dc;
    dc.shm_name = guard_.name();
    dc.writer_check = 0ms;
    driver_ = std::make_unique<ShmDriver>(dc);
  }

  void plant_step() {
    const std::int64_t t = rcs::rt::now_ns();
    plant_->step(rcs::rt::CycleInfo{k_++, t, t, kPeriod, false});
  }

  JointCommand velocity(std::size_t joint, double qd) const {
    JointCommand cmd;
    cmd.mode = CommandMode::kVelocity;
    cmd.qd[joint] = qd;
    cmd.tau_limit = plant_->drive().tau_max;
    return cmd;
  }

  /// One server cycle (read, then write `cmd`) followed by one plant cycle.
  DriverResult cycle(const JointCommand& cmd) {
    const DriverResult r = driver_->read(state_);
    static_cast<void>(driver_->write(cmd));
    plant_step();
    return r;
  }

  ShmNameGuard guard_{unique_shm_name("plant")};
  std::unique_ptr<Plant> plant_;
  std::unique_ptr<ShmDriver> driver_;
  JointState state_{};
  std::uint64_t k_{0};
};

TEST_F(PlantSim, HoldsTheArmAtHomeWithoutAServer) {
  const JointVector home = plant_->home();
  for (int i = 0; i < 1000; ++i) {
    plant_step();
  }
  const auto fb = plant_->last_feedback();
  EXPECT_TRUE((fb.status & rcs::fieldbus::kStatusBraking) != 0);
  EXPECT_TRUE((fb.status & rcs::fieldbus::kStatusServerTimeout) != 0);
  EXPECT_EQ(plant_->stats().brake_engagements, 1U);
  EXPECT_EQ(fb.brake_since_heartbeat, 1U) << "brakes from the very first cycle";
  const double drift = max_abs_diff(fb.q, home);
  RecordProperty("hold_drift_rad_after_1s", std::to_string(drift));
  EXPECT_LT(drift, 1e-3) << "gravity compensation + zero-velocity loop must hold the arm";
  EXPECT_NEAR(fb.sim_time_s, 1.0, 1e-9);
}

TEST_F(PlantSim, FollowsAVelocityCommand) {
  for (int i = 0; i < 500; ++i) {
    cycle(velocity(0, 0.3));
  }
  ASSERT_EQ(driver_->read(state_), DriverResult::kOk);
  EXPECT_NEAR(state_.qd[0], 0.3, 0.01);
  for (std::size_t j = 1; j < 6; ++j) {
    EXPECT_LT(std::abs(state_.qd[j]), 0.02) << "joint " << j;
  }
  EXPECT_TRUE(plant_->stats().link.server_link);
  EXPECT_FALSE(plant_->stats().braking);
  const auto s = driver_->link_stats();
  EXPECT_EQ(s.checksum_errors, 0U);
  EXPECT_EQ(s.round_trip_cycles[0], 500U) << "the plant applied every command once";
}

TEST_F(PlantSim, BrakesOnTheSecondCycleWithoutCommandsAndComesToRest) {
  for (int i = 0; i < 500; ++i) {
    cycle(velocity(0, 0.5));
  }
  const auto before = plant_->last_feedback();
  ASSERT_FALSE((before.status & rcs::fieldbus::kStatusBraking) != 0);
  const std::uint64_t last_fresh = before.heartbeat;  // the plant's cycle that read our last cmd
  // The server dies: no more writes. Plant cycle +1 bridges, +2 brakes.
  plant_step();
  EXPECT_FALSE((plant_->last_feedback().status & rcs::fieldbus::kStatusBraking) != 0);
  plant_step();
  const auto braked = plant_->last_feedback();
  ASSERT_TRUE((braked.status & rcs::fieldbus::kStatusBraking) != 0);
  EXPECT_TRUE((braked.status & rcs::fieldbus::kStatusServerTimeout) != 0);
  EXPECT_EQ(braked.brake_since_heartbeat, last_fresh + 2);

  // Decelerate with at most the brake torque, then hold.
  const JointVector q0 = braked.q;
  int cycles = 0;
  while (max_abs(plant_->last_feedback().qd) > 0.01 && cycles < 2000) {
    plant_step();
    ++cycles;
  }
  const auto rest = plant_->last_feedback();
  RecordProperty("brake_stop_cycles", std::to_string(cycles));
  RecordProperty("brake_stop_distance_rad", std::to_string(max_abs_diff(rest.q, q0)));
  EXPECT_LT(cycles, 200) << "0.5 rad/s should stop well within 0.2 s";
  for (std::size_t j = 0; j < 6; ++j) {
    EXPECT_LE(std::abs(rest.tau[j]), plant_->drive().brake_tau_limit[j] + 1e-9);
  }
}

TEST_F(PlantSim, TorqueModeIsClampedAndReported) {
  JointCommand cmd;
  cmd.mode = CommandMode::kTorque;
  cmd.tau[5] = 100.0;
  cmd.tau_limit = plant_->drive().tau_max;  // wrist: 28 N m
  cycle(cmd);
  const auto fb = plant_->last_feedback();
  EXPECT_DOUBLE_EQ(fb.tau[5], 28.0);
  EXPECT_TRUE((fb.status & rcs::fieldbus::kStatusTorqueSaturated) != 0);
}

TEST_F(PlantSim, AnInvalidCommandBrakesAndIsReportedToTheServer) {
  JointCommand cmd = velocity(0, std::numeric_limits<double>::quiet_NaN());
  cycle(cmd);
  const auto fb = plant_->last_feedback();
  EXPECT_TRUE((fb.status & rcs::fieldbus::kStatusBadCommand) != 0);
  EXPECT_TRUE((fb.status & rcs::fieldbus::kStatusBraking) != 0);
  EXPECT_EQ(driver_->read(state_), DriverResult::kDeviceFault);
  EXPECT_EQ(plant_->stats().bad_commands, 1U);
}

// M5: the kitchen's items reach the server through the scene channel, with the suction state.
TEST(PlantScene, PublishesEveryItemAndTheSuctionState) {
  const ShmNameGuard guard(unique_shm_name("plant_scene"));
  PlantOptions options;
  options.shm_name = guard.name();
  options.boxes = 8;
  Plant plant(options);
  ShmDriverConfig dc;
  dc.shm_name = guard.name();
  dc.writer_check = 0ms;
  ShmDriver driver(dc);
  std::uint64_t k = 0;
  JointState state;
  auto cycle = [&](std::uint8_t tool) {
    static_cast<void>(driver.read(state));
    JointCommand cmd;
    cmd.mode = CommandMode::kVelocity;
    cmd.tau_limit = plant.drive().tau_max;
    cmd.tool = tool;
    static_cast<void>(driver.write(cmd));
    const std::int64_t t = rcs::rt::now_ns();
    plant.step(rcs::rt::CycleInfo{k++, t, t, kPeriod, false});
  };
  cycle(0);
  rcs::fieldbus::SceneMsg first{};
  ASSERT_TRUE(driver.read_scene(first));
  for (int i = 0; i < 100; ++i) {
    cycle(0);
  }
  rcs::fieldbus::SceneMsg scene{};
  ASSERT_TRUE(driver.read_scene(scene));
  EXPECT_GT(scene.heartbeat, first.heartbeat);
  EXPECT_EQ(scene.num_items, 8U);
  EXPECT_EQ(scene.held_item, -1);
  EXPECT_EQ(scene.tool, 0U);
  for (std::size_t i = 0; i < 8; ++i) {
    const auto& p = scene.poses[i];
    const double qn = std::sqrt(p[3] * p[3] + p[4] * p[4] + p[5] * p[5] + p[6] * p[6]);
    EXPECT_NEAR(qn, 1.0, 1e-9) << "item " << i << ": unit quaternion (w, x, y, z)";
    EXPECT_GT(p[2], 0.0) << "item " << i;
    const auto& p0 = first.poses[i];
    const double moved =
        std::sqrt((p[0] - p0[0]) * (p[0] - p0[0]) + (p[1] - p0[1]) * (p[1] - p0[1]) +
                  (p[2] - p0[2]) * (p[2] - p0[2]));
    EXPECT_LT(moved, 0.002) << "item " << i << " rests where it was placed";
  }
  for (std::size_t i = 8; i < rcs::fieldbus::kMaxSceneItems; ++i) {
    EXPECT_EQ(scene.poses[i][3], 0.0) << "unused slots stay zero";
  }

  // Suction on at home: nothing under the cup.
  cycle(1);
  ASSERT_TRUE(driver.read_scene(scene));
  EXPECT_EQ(scene.tool, 1U);
  EXPECT_EQ(scene.held_item, -1);
  EXPECT_EQ(plant.stats().grasps, 0U);
  EXPECT_EQ(plant.stats().empty_grasps, 1U);
  cycle(1);
  EXPECT_EQ(plant.stats().empty_grasps, 1U) << "counted when the vacuum switches on, once";
  cycle(0);
  ASSERT_TRUE(driver.read_scene(scene));
  EXPECT_EQ(scene.tool, 0U);
}

// M6's ControlCycle over the shared-memory driver: the server-side fault when the plant dies.
TEST_F(PlantSim, ControlCycleFaultsTwoCyclesAfterThePlantStops) {
  rcs::obs::MetricsRegistry registry;
  rcs::control::ControlConfig config;
  rcs::control::ControlCycle control(config, *driver_, registry);
  std::uint64_t c = 0;
  auto server_cycle = [&] {
    // Simulated time: the plant advances exactly one 1 ms physics step per cycle, so the
    // controller must see 1 ms per cycle too (wall time here runs faster or slower).
    const std::int64_t t = 1'000'000'000'000 + static_cast<std::int64_t>(c) * kPeriod;
    control.heartbeat_at(t);
    control.step(rcs::rt::CycleInfo{c++, t, t, kPeriod, false});
  };
  for (int i = 0; i < 200; ++i) {
    plant_step();
    server_cycle();
  }
  ASSERT_EQ(control.state(), rcs::safety::State::kIdle);

  rcs::control::ControlRequest move;
  move.kind = rcs::control::RequestKind::kMove;
  move.id = 1;
  move.jog.velocity[0] = 0.3;
  move.jog.cruise_s = 10.0;
  ASSERT_TRUE(control.submit(move));
  for (int i = 0; i < 500; ++i) {
    plant_step();
    server_cycle();
  }
  ASSERT_EQ(control.state(), rcs::safety::State::kMoving);
  EXPECT_NEAR(control.snapshot().qd[0], 0.3, 0.02) << "the plant follows the controller";

  // The plant stops (SIGKILL in the real system). Count server cycles until Fault.
  int cycles = 0;
  while (control.state() != rcs::safety::State::kFault && cycles < 10) {
    server_cycle();
    ++cycles;
  }
  EXPECT_EQ(cycles, 2) << "1 bridged missed cycle, then plant lost";
  EXPECT_EQ(control.snapshot().fault, rcs::control::FaultCode::kDriverRead);
  EXPECT_FALSE(driver_->status().connected);
  EXPECT_EQ(driver_->status().last_read, DriverResult::kNotConnected);
}

// Both sides on real 1 kHz RtThreads, in one process.
TEST(PlantRealTime, LinkRunsAndEachSideDetectsTheOtherStopping) {
  const ShmNameGuard guard(unique_shm_name("plant_rt"));
  PlantOptions options;
  options.shm_name = guard.name();
  options.boxes = 0;
  Plant plant(options);
  ShmDriverConfig dc;
  dc.shm_name = guard.name();
  dc.writer_check = 0ms;
  ShmDriver driver(dc);

  rcs::rt::RtConfig rt;
  rt.priority = 0;  // SCHED_OTHER: the test must not depend on RT privileges
  rt.lock_memory = false;
  rt.name = "plant_rt";
  auto plant_thread = std::make_unique<rcs::rt::RtThread>(
      rt, [&plant](const rcs::rt::CycleInfo& info) { return plant.step(info); });
  rt.name = "server_rt";
  JointState state{};
  auto server_thread = std::make_unique<rcs::rt::RtThread>(rt, [&](const rcs::rt::CycleInfo&) {
    static_cast<void>(driver.read(state));
    JointCommand cmd;
    cmd.mode = CommandMode::kVelocity;
    cmd.tau_limit = plant.drive().tau_max;
    static_cast<void>(driver.write(cmd));
    return rcs::rt::CycleResult::kContinue;
  });
  plant_thread->start();
  server_thread->start();

  // Linked, measured, clean. Wait for it instead of sleeping a fixed time: SCHED_OTHER threads on
  // a loaded VM, or under a sanitizer, run fewer than 1000 cycles per second, and a scheduling
  // stall can put the (non-latching) plant brake on for a few cycles at any moment.
  auto linked = [&] {
    return driver.link_stats().fresh_samples > 500U && driver.latency().round_trip.count() > 500U &&
           plant.stats().link.server_link && !plant.stats().braking;
  };
  const auto linked_deadline = std::chrono::steady_clock::now() + 30s;
  bool was_linked = linked();
  while (!was_linked && std::chrono::steady_clock::now() < linked_deadline) {
    std::this_thread::sleep_for(5ms);
    was_linked = linked();
  }
  EXPECT_TRUE(was_linked) << "fresh " << driver.link_stats().fresh_samples << ", round trips "
                          << driver.latency().round_trip.count();
  EXPECT_EQ(driver.link_stats().checksum_errors, 0U);

  // The server stops writing (its loop ends; the driver object stays, so no disable message):
  // the plant must brake on its own. Wait for a brake in a cycle that has already received the
  // server's last command: a brake that a stall put on before that (non-latching) would be
  // released when the plant reads the last command, so it does not show the timeout.
  server_thread.reset();
  const std::uint64_t last_command = driver.link_stats().commands_written;
  auto braked_after_last_command = [&] {
    const auto f = plant.last_feedback();
    return f.cmd_heartbeat == last_command && (f.status & rcs::fieldbus::kStatusBraking) != 0;
  };
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!braked_after_last_command() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_TRUE(braked_after_last_command());
  ASSERT_TRUE(plant.stats().braking);
  const auto fb = plant.last_feedback();
  EXPECT_TRUE((fb.status & rcs::fieldbus::kStatusServerTimeout) != 0);
  // >= 1: the stop above, plus any jitter timeouts while linked (SCHED_OTHER on a loaded VM).
  EXPECT_GE(plant.stats().link.server_timeouts, 1U);
  RecordProperty("plant_server_timeouts", std::to_string(plant.stats().link.server_timeouts));

  // The plant stops too. The server's next read finds the plant's last sample: fresh, but the
  // plant reports it is braking instead of following this server -> device fault. Then one
  // bridged missed cycle, then plant lost.
  plant_thread.reset();
  JointState s{};
  EXPECT_EQ(driver.read(s), DriverResult::kDeviceFault);
  EXPECT_EQ(driver.read(s), DriverResult::kOk);
  EXPECT_EQ(driver.read(s), DriverResult::kNotConnected);
  EXPECT_FALSE(driver.status().connected);
  EXPECT_EQ(plant.stats().link.checksum_errors, 0U);
}

}  // namespace
