// The job pipeline with arm-motion-control (M5): the computed-torque tracker on amc's UR5e model,
// and the planner thread feeding a real 1 kHz RT loop (ControlCycle + FakeDriver).
//
// The JobPlannerLoop tests run in wall-clock time (an RtThread, a planner thread, a heartbeat
// thread): they are labelled `timing`. The FakeDriver's joints are double integrators, so the
// loop runs in velocity mode, without the tracker: these tests check the pipeline (queue,
// planning, stream, events, report, cancel), not the dynamics. The plant run in
// bench/jobs covers the rest.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <thread>

#include "rcs/control/control_cycle.hpp"
#include "rcs/driver/fake_driver.hpp"
#include "rcs/jobs/computed_torque_tracker.hpp"
#include "rcs/jobs/job_planner.hpp"
#include "rcs/obs/metrics.hpp"
#include "rcs/rt/alloc_guard.hpp"
#include "rcs/rt/rt_thread.hpp"

namespace {

using rcs::control::ControlConfig;
using rcs::control::ControlCycle;
using rcs::driver::JointVector;
using rcs::driver::kNumJoints;
using rcs::jobs::ComputedTorqueTracker;
using rcs::jobs::JobPlanner;
using rcs::jobs::JobSpec;
using rcs::jobs::PlannerConfig;
using rcs::motion::PayloadSpec;
using rcs::motion::Setpoint;
using rcs::safety::State;

bool contains(const std::string& text, const std::string& needle) {
  return text.find(needle) != std::string::npos;
}

// A planner on a cycle that never runs: for what does not need the loop.
struct Offline {
  Offline() : driver(fake_config()), cycle(stream_config(), driver, registry) {}
  static rcs::driver::FakeDriverConfig fake_config() {
    rcs::driver::FakeDriverConfig c;
    c.q0 = rcs::jobs::kitchen_home();
    return c;
  }
  static ControlConfig stream_config() {
    ControlConfig c;
    c.stream_chunks = 16;
    return c;
  }
  rcs::obs::MetricsRegistry registry;
  rcs::driver::FakeDriver driver;
  ControlCycle cycle;
};

TEST(JobPlanner, BuildsTheSeedZeroKitchen) {
  Offline o;
  PlannerConfig pc;
  JobPlanner planner(pc, o.cycle);
  ASSERT_EQ(planner.num_items(), 8);
  const auto& names = planner.item_names();
  ASSERT_EQ(names.size(), 8U);
  EXPECT_EQ(names[0], "milk_carton_00");
  EXPECT_EQ(names[7], "cracker_box_07");
  const std::vector<int> order = planner.pick_order();
  EXPECT_EQ(std::set<int>(order.begin(), order.end()), (std::set<int>{0, 1, 2, 3, 4, 5, 6, 7}));
  EXPECT_EQ(planner.running(), 0U);
  EXPECT_EQ(planner.queued(), 0U);

  const JointVector home = rcs::jobs::kitchen_home();
  double norm = 0.0;
  for (const double v : home) {
    norm += v * v;
  }
  EXPECT_GT(norm, 0.1) << "the kitchen's home is not the FakeDriver's default zero";
}

TEST(JobPlanner, RefusesAStreamlessCycleAndBadSettings) {
  rcs::obs::MetricsRegistry registry;
  rcs::driver::FakeDriver driver;
  ControlCycle no_stream(ControlConfig{}, driver, registry);
  EXPECT_THROW(JobPlanner(PlannerConfig{}, no_stream), std::invalid_argument);

  Offline o;
  PlannerConfig zero_items;
  zero_items.items = 0;
  EXPECT_THROW(JobPlanner(zero_items, o.cycle), std::invalid_argument);
}

TEST(JobPlanner, ChecksThatThePlantRunsTheSameKitchen) {
  Offline o;
  JobPlanner planner(PlannerConfig{}, o.cycle);
  rcs::fieldbus::SceneMsg scene{};
  scene.num_items = 5;
  EXPECT_TRUE(contains(planner.check_scene(scene), "5")) << planner.check_scene(scene);
  scene.num_items = 8;
  for (std::size_t i = 0; i < 8; ++i) {
    scene.poses[i] = {5.0, 5.0, 5.0, 1.0, 0.0, 0.0, 0.0};  // nowhere near the counter
  }
  EXPECT_FALSE(planner.check_scene(scene).empty());
}

TEST(JobPlanner, TheQueueIsBoundedAndCancelEmptiesIt) {
  Offline o;
  PlannerConfig pc;
  pc.queue_capacity = 2;
  JobPlanner planner(pc, o.cycle);  // not started: jobs stay queued
  JobSpec a;
  a.id = 1;
  a.items = {0};
  JobSpec b = a;
  b.id = 2;
  JobSpec c = a;
  c.id = 3;
  EXPECT_TRUE(planner.enqueue(a));
  EXPECT_TRUE(planner.enqueue(b));
  EXPECT_FALSE(planner.enqueue(c));
  EXPECT_EQ(planner.queued(), 2U);
  planner.cancel_all();
  EXPECT_EQ(planner.queued(), 0U);
  EXPECT_TRUE(planner.enqueue(c));
}

// ---- ComputedTorqueTracker --------------------------------------------------------------------

struct TrackerFixture : ::testing::Test {
  Offline o;
  JobPlanner planner{PlannerConfig{}, o.cycle};  // for amc's robot model
  JointVector home = rcs::jobs::kitchen_home();

  JointVector torque(ComputedTorqueTracker& t, const JointVector& q_ref) {
    Setpoint ref;
    ref.q = q_ref;
    rcs::driver::JointState state;
    state.q = home;
    JointVector tau{};
    t.compute(ref, state, tau);
    return tau;
  }
};

TEST_F(TrackerFixture, OnTheReferenceAtRestItHoldsGravityWhateverTheGains) {
  ComputedTorqueTracker stiff(planner.robot(), 80.0, 1.0);
  ComputedTorqueTracker soft(planner.robot(), 20.0, 0.7);
  const JointVector a = torque(stiff, home);
  const JointVector b = torque(soft, home);
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    EXPECT_NEAR(a[j], b[j], 1e-9) << "joint " << j;
  }
  EXPECT_GT(std::abs(a[1]), 1.0) << "the shoulder carries the arm";
  EXPECT_NEAR(a[0], 0.0, 1e-6) << "gravity does not load the base joint";
}

TEST_F(TrackerFixture, APositionErrorPushesTowardsTheReference) {
  ComputedTorqueTracker t(planner.robot());
  const JointVector rest = torque(t, home);
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    JointVector ahead = home;
    ahead[j] += 0.01;
    const JointVector tau = torque(t, ahead);
    EXPECT_GT(tau[j] - rest[j], 0.0) << "joint " << j;
  }
}

TEST_F(TrackerFixture, ThePayloadLoadsTheArmUntilItIsCleared) {
  ComputedTorqueTracker t(planner.robot());
  const JointVector bare = torque(t, home);
  PayloadSpec item;
  item.mass = 2.0;
  item.com[2] = 0.05;
  item.inertia_com[0] = item.inertia_com[4] = item.inertia_com[8] = 1e-3;
  t.set_payload(item);
  EXPECT_DOUBLE_EQ(t.payload_mass(), 2.0);
  const JointVector loaded = torque(t, home);
  EXPECT_GT(std::abs(loaded[1]), std::abs(bare[1]) + 1.0) << "2 kg at the tool";
  t.set_payload(PayloadSpec{});
  EXPECT_DOUBLE_EQ(t.payload_mass(), 0.0);
  const JointVector again = torque(t, home);
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    EXPECT_NEAR(again[j], bare[j], 1e-9) << "joint " << j;
  }
}

TEST_F(TrackerFixture, ComputeAndSetPayloadDoNotAllocate) {
  if (!rcs::rt::alloc_guard_compiled_in()) {
    GTEST_SKIP() << "the alloc guard is not compiled in (release/sanitizer builds)";
  }
  ComputedTorqueTracker t(planner.robot());
  PayloadSpec item;
  item.mass = 0.8;
  item.inertia_com[0] = item.inertia_com[4] = item.inertia_com[8] = 1e-3;
  Setpoint ref;
  ref.q = home;
  ref.qd[2] = 0.3;
  ref.qdd[3] = -1.0;
  rcs::driver::JointState state;
  state.q = home;
  JointVector tau{};
  {
    const rcs::rt::ScopedRtFlag rt;  // any heap allocation now aborts the test binary
    for (int i = 0; i < 100; ++i) {
      t.set_payload(i % 2 == 0 ? item : PayloadSpec{});
      t.compute(ref, state, tau);
    }
  }
  EXPECT_TRUE(std::isfinite(tau[0]));
}

TEST_F(TrackerFixture, RejectsBadGains) {
  EXPECT_THROW(ComputedTorqueTracker(planner.robot(), 0.0, 1.0), std::invalid_argument);
  EXPECT_THROW(ComputedTorqueTracker(planner.robot(), 80.0, -1.0), std::invalid_argument);
}

// ---- The planner thread on a running loop (wall clock: timing) --------------------------------

class Loop {
 public:
  explicit Loop(PlannerConfig pc) : driver_(fake_config()), cycle_(config(), driver_, registry_) {
    rcs::rt::RtConfig rt;
    rt.priority = 0;
    rt.lock_memory = false;
    rt.name = "test_rt";
    rt_ = std::make_unique<rcs::rt::RtThread>(
        rt, [this](const rcs::rt::CycleInfo& info) { return cycle_.step(info); });
    planner_ = std::make_unique<JobPlanner>(std::move(pc), cycle_);
    static_cast<void>(rt_->start());
    planner_->start();
    beat_ = std::thread([this] {
      while (!stop_.load()) {
        cycle_.heartbeat();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    });
  }
  ~Loop() {
    stop_.store(true);
    beat_.join();
    planner_->stop();
    rt_->request_stop();
    rt_->join();
  }
  Loop(const Loop&) = delete;
  Loop& operator=(const Loop&) = delete;
  Loop(Loop&&) = delete;
  Loop& operator=(Loop&&) = delete;

  JobPlanner& planner() { return *planner_; }
  ControlCycle& cycle() { return cycle_; }

  bool wait_for(const std::function<bool()>& done, double seconds) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      if (done()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return done();
  }

 private:
  static rcs::driver::FakeDriverConfig fake_config() {
    rcs::driver::FakeDriverConfig c;
    c.clock = rcs::driver::PlantClock::kMonotonic;
    c.q0 = rcs::jobs::kitchen_home();
    return c;
  }
  static ControlConfig config() {
    ControlConfig c;
    c.stream_chunks = 128;
    c.overrun_fault_limit = 0;  // a loaded test machine must not fault the loop mid-test
    return c;
  }

  rcs::obs::MetricsRegistry registry_;
  rcs::driver::FakeDriver driver_;
  ControlCycle cycle_;
  std::unique_ptr<rcs::rt::RtThread> rt_;
  std::unique_ptr<JobPlanner> planner_;
  std::atomic<bool> stop_{false};
  std::thread beat_;
};

std::string read_file(const std::string& path) {
  std::ifstream in(path);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

JobSpec move_j(std::uint64_t id, double base_offset, double speed) {
  JobSpec j;
  j.kind = JobSpec::Kind::kMoveJ;
  j.id = id;
  j.target = rcs::jobs::kitchen_home();
  j.target[0] += base_offset;
  j.speed_scale = speed;
  return j;
}

TEST(JobPlannerLoop, AMoveJPlaysToItsTargetAndIsReported) {
  const std::string report = ::testing::TempDir() + "rcs_jobs_movej.jsonl";
  std::remove(report.c_str());
  PlannerConfig pc;
  pc.report_path = report;
  Loop loop(pc);
  ASSERT_TRUE(loop.planner().enqueue(move_j(1, 0.4, 0.5)));
  const auto ended = [&] {
    const auto c = loop.planner().counters();
    return c.done + c.failed + c.aborted + c.rejected > 0;
  };
  ASSERT_TRUE(loop.wait_for(ended, 120.0))
      << "state " << rcs::safety::to_string(loop.cycle().state());
  ASSERT_EQ(loop.planner().counters().done, 1U) << read_file(report);
  ASSERT_TRUE(loop.wait_for([&] { return loop.cycle().state() == State::kIdle; }, 5.0));

  const auto snap = loop.cycle().snapshot();
  const JointVector target = move_j(1, 0.4, 0.5).target;
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    EXPECT_NEAR(snap.q[j], target[j], 1e-3) << "joint " << j;
  }
  EXPECT_EQ(snap.job_id, 0U);
  const std::string line = read_file(report);
  EXPECT_TRUE(contains(line, "\"job_id\":1,")) << line;
  EXPECT_TRUE(contains(line, "\"kind\":\"movej\"")) << line;
  EXPECT_TRUE(contains(line, "\"outcome\":\"done\"")) << line;
  EXPECT_TRUE(contains(line, "\"motions\":1,")) << line;
  EXPECT_FALSE(contains(line, "\"command_to_first_motion_s\":null")) << line;
}

TEST(JobPlannerLoop, CancelAbortsTheRunningJobAndTheNextOneStillRuns) {
  Loop loop(PlannerConfig{});
  ASSERT_TRUE(loop.planner().enqueue(move_j(1, 0.8, 0.1)));  // slow: several seconds
  ASSERT_TRUE(loop.wait_for([&] { return loop.cycle().state() == State::kMoving; }, 120.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  // What ServerBackend::stop() does: cancel the jobs, then a Stop request to the loop.
  loop.planner().cancel_all();
  rcs::control::ControlRequest stop;
  stop.kind = rcs::control::RequestKind::kStop;
  stop.id = 1;
  ASSERT_TRUE(loop.cycle().submit(stop));
  ASSERT_TRUE(loop.wait_for([&] { return loop.planner().counters().aborted == 1; }, 10.0));
  ASSERT_TRUE(loop.wait_for([&] { return loop.cycle().state() == State::kIdle; }, 10.0));
  const double base_at_stop = loop.cycle().snapshot().q[0];
  EXPECT_LT(base_at_stop, rcs::jobs::kitchen_home()[0] + 0.8 - 0.05) << "it did not finish";

  ASSERT_TRUE(loop.planner().enqueue(move_j(2, 0.2, 1.0)));
  ASSERT_TRUE(loop.wait_for(
      [&] {
        const auto c = loop.planner().counters();
        return c.done + c.failed > 0;
      },
      120.0));
  ASSERT_EQ(loop.planner().counters().done, 1U);
  EXPECT_NEAR(loop.cycle().snapshot().q[0], rcs::jobs::kitchen_home()[0] + 0.2, 1e-3);
  EXPECT_EQ(loop.planner().counters().failed, 0U);
}

TEST(JobPlannerLoop, AnUnplannableJobFailsAndTheArmStaysIdle) {
  const std::string report = ::testing::TempDir() + "rcs_jobs_failed.jsonl";
  std::remove(report.c_str());
  PlannerConfig pc;
  pc.report_path = report;
  Loop loop(pc);
  JobSpec bad = move_j(1, 0.0, 1.0);
  bad.target[0] = 10.0;  // outside the joint limits (the API would refuse it; the planner too)
  ASSERT_TRUE(loop.planner().enqueue(bad));
  ASSERT_TRUE(loop.wait_for(
      [&] {
        const auto c = loop.planner().counters();
        return c.done + c.failed + c.aborted > 0;
      },
      120.0));
  EXPECT_EQ(loop.planner().counters().failed, 1U);
  ASSERT_TRUE(loop.wait_for([&] { return loop.cycle().state() == State::kIdle; }, 5.0));
  EXPECT_EQ(loop.cycle().snapshot().job_id, 0U);
  const std::string line = read_file(report);
  EXPECT_TRUE(contains(line, "\"outcome\":\"failed\"")) << line;
  EXPECT_TRUE(contains(line, "no collision-free path")) << line;
  EXPECT_TRUE(contains(line, "\"motions\":0,")) << line;
  // The next job runs.
  ASSERT_TRUE(loop.planner().enqueue(move_j(2, 0.2, 1.0)));
  ASSERT_TRUE(loop.wait_for([&] { return loop.planner().counters().done == 1; }, 120.0));
}

}  // namespace
