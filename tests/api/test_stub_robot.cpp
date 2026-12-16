// The demo backend: bounded queue, EStop latch, interpolation.
#include <gtest/gtest.h>

#include <thread>

#include "fakes.hpp"
#include "rcs/api/stub_robot.hpp"

namespace rcs::api {
namespace {

TEST(StubRobot, QueueFillsThenReportsBusy) {
  StubRobot::Config cfg;
  cfg.queue_capacity = 3;
  cfg.task_seconds = 10.0;  // nothing finishes during the test
  StubRobot robot(cfg);
  for (std::uint32_t i = 0; i < 3; ++i) {
    const auto r = robot.submit(PickPlace{i});
    EXPECT_EQ(r.kind, SubmitResult::Kind::kAccepted);
    EXPECT_EQ(r.job_id, i + 1);
  }
  EXPECT_EQ(robot.submit(PickPlace{4}).kind, SubmitResult::Kind::kBusy);
  EXPECT_EQ(robot.snapshot().mode, RobotMode::kMoving);
  EXPECT_EQ(robot.snapshot().job_id, 1U);
  robot.stop();
  EXPECT_EQ(robot.snapshot().mode, RobotMode::kIdle);
  EXPECT_EQ(robot.submit(PickPlace{4}).kind, SubmitResult::Kind::kAccepted);
}

TEST(StubRobot, EStopLatchesUntilReset) {
  StubRobot robot;
  robot.estop();
  EXPECT_EQ(robot.snapshot().mode, RobotMode::kEStop);
  EXPECT_EQ(robot.submit(test::valid_movej()).kind, SubmitResult::Kind::kInvalid);
  EXPECT_EQ(robot.set_payload({1.0, Eigen::Vector3d::Zero()}).kind, SubmitResult::Kind::kInvalid);
  robot.reset();
  EXPECT_EQ(robot.snapshot().mode, RobotMode::kIdle);
  EXPECT_EQ(robot.submit(test::valid_movej()).kind, SubmitResult::Kind::kAccepted);
}

TEST(StubRobot, InstantModeNeverFillsAndReachesTargets) {
  StubRobot::Config cfg;
  cfg.instant = true;
  cfg.queue_capacity = 1;
  StubRobot robot(cfg);
  for (int i = 0; i < 100; ++i) {
    ASSERT_EQ(robot.submit(test::valid_movej()).kind, SubmitResult::Kind::kAccepted);
  }
  const auto s = robot.snapshot();
  EXPECT_EQ(s.mode, RobotMode::kIdle);
  EXPECT_DOUBLE_EQ(s.q[1], -1.2);
}

TEST(StubRobot, MoveJInterpolatesTowardsTheTarget) {
  StubRobot::Config cfg;
  cfg.joint_speed = 2.0;
  StubRobot robot(cfg);
  const auto start = robot.snapshot();
  MoveJ m;
  for (std::size_t i = 0; i < kNumJoints; ++i) m.q[static_cast<Eigen::Index>(i)] = start.q[i];
  m.q[0] = start.q[0] + 0.2;  // 0.1 s at 2 rad/s
  m.speed_scale = 1.0;
  ASSERT_EQ(robot.submit(m).kind, SubmitResult::Kind::kAccepted);
  const auto mid = robot.snapshot();
  EXPECT_GE(mid.q[0], start.q[0]);
  EXPECT_GT(mid.qd[0], 0.0);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const auto end = robot.snapshot();
  EXPECT_DOUBLE_EQ(end.q[0], start.q[0] + 0.2);
  EXPECT_EQ(end.mode, RobotMode::kIdle);
  EXPECT_GT(end.sequence, start.sequence);
}

TEST(StubRobot, SequenceCountsSamplesEvenWithinOneMillisecond) {
  // Back-to-back calls, many per millisecond: a clock-derived sequence would repeat here.
  StubRobot robot;
  std::uint64_t last = robot.snapshot().sequence;
  EXPECT_EQ(last, 1U);
  for (int i = 0; i < 1000; ++i) {
    const std::uint64_t seq = robot.snapshot().sequence;
    ASSERT_EQ(seq, last + 1);
    last = seq;
  }
}

}  // namespace
}  // namespace rcs::api
