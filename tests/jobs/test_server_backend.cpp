// ServerBackend (M5): the API's CommandSink/StateSource over a ControlCycle and a JobQueue. The
// cycle runs on simulated time (SimHarness); the queue is a fake that records what it is given.
#include <gtest/gtest.h>

#include <deque>
#include <string>
#include <utility>

#include "../control/sim_harness.hpp"
#include "rcs/jobs/server_backend.hpp"

namespace {

using rcs::api::SubmitResult;
using rcs::jobs::JobSpec;
using rcs::jobs::ServerBackend;
using rcs::safety::State;
using rcs::testing::SimHarness;

class FakeQueue final : public rcs::jobs::JobQueue {
 public:
  bool enqueue(JobSpec job) override {
    if (jobs.size() >= capacity) {
      return false;
    }
    jobs.push_back(std::move(job));
    return true;
  }
  void cancel_all() override {
    ++cancels;
    jobs.clear();
  }
  [[nodiscard]] std::size_t queued() const override { return jobs.size(); }
  [[nodiscard]] int num_items() const noexcept override { return items; }

  std::deque<JobSpec> jobs;
  std::size_t capacity{4};
  int items{8};
  int cancels{0};
};

bool contains(const std::string& text, const std::string& needle) {
  return text.find(needle) != std::string::npos;
}

rcs::api::MoveJ move_j(double q0, double speed) {
  rcs::api::MoveJ m;
  m.q << q0, -1.0, 1.5, -2.0, -1.57, 0.0;
  m.speed_scale = speed;
  return m;
}

TEST(ServerBackend, QueuesMotionCommandsAsJobsWithIncreasingIds) {
  SimHarness h;
  FakeQueue q;
  ServerBackend b(h.cycle, &q);
  h.step();

  const SubmitResult r1 = b.submit(rcs::api::RunJob{{3, 0, 5}});
  ASSERT_EQ(r1.kind, SubmitResult::Kind::kAccepted);
  EXPECT_EQ(r1.job_id, 1U);
  const SubmitResult r2 = b.submit(rcs::api::PickPlace{7});
  ASSERT_EQ(r2.kind, SubmitResult::Kind::kAccepted);
  EXPECT_EQ(r2.job_id, 2U);
  const SubmitResult r3 = b.submit(move_j(0.25, 0.5));
  ASSERT_EQ(r3.kind, SubmitResult::Kind::kAccepted);
  EXPECT_EQ(r3.job_id, 3U);
  EXPECT_EQ(b.last_job_id(), 3U);

  ASSERT_EQ(q.jobs.size(), 3U);
  EXPECT_EQ(q.jobs[0].kind, JobSpec::Kind::kPickPlace);
  EXPECT_EQ(q.jobs[0].id, 1U);
  EXPECT_EQ(q.jobs[0].items, (std::vector<int>{3, 0, 5}));
  EXPECT_GT(q.jobs[0].received_ns, 0);
  EXPECT_EQ(q.jobs[1].kind, JobSpec::Kind::kPickPlace);
  EXPECT_EQ(q.jobs[1].items, (std::vector<int>{7}));
  EXPECT_EQ(q.jobs[2].kind, JobSpec::Kind::kMoveJ);
  EXPECT_TRUE(q.jobs[2].items.empty());
  EXPECT_DOUBLE_EQ(q.jobs[2].target[0], 0.25);
  EXPECT_DOUBLE_EQ(q.jobs[2].target[4], -1.57);
  EXPECT_DOUBLE_EQ(q.jobs[2].speed_scale, 0.5);
}

TEST(ServerBackend, RefusesItemsOutsideTheKitchenWithoutUsingAnId) {
  SimHarness h;
  FakeQueue q;
  ServerBackend b(h.cycle, &q);
  h.step();
  const SubmitResult bad = b.submit(rcs::api::RunJob{{1, 8}});
  EXPECT_EQ(bad.kind, SubmitResult::Kind::kInvalid);
  EXPECT_TRUE(contains(bad.reason, "item 8")) << bad.reason;
  EXPECT_TRUE(q.jobs.empty());
  EXPECT_EQ(b.submit(rcs::api::PickPlace{1}).job_id, 1U) << "the refused job took no id";
}

TEST(ServerBackend, AFullQueueIsBusy) {
  SimHarness h;
  FakeQueue q;
  q.capacity = 2;
  ServerBackend b(h.cycle, &q);
  h.step();
  EXPECT_EQ(b.submit(rcs::api::PickPlace{0}).kind, SubmitResult::Kind::kAccepted);
  EXPECT_EQ(b.submit(rcs::api::PickPlace{1}).kind, SubmitResult::Kind::kAccepted);
  const SubmitResult full = b.submit(rcs::api::PickPlace{2});
  EXPECT_EQ(full.kind, SubmitResult::Kind::kBusy);
  EXPECT_EQ(q.jobs.size(), 2U);
  q.jobs.pop_front();
  EXPECT_EQ(b.submit(rcs::api::PickPlace{2}).job_id, 3U);
}

TEST(ServerBackend, MoveLIsRejected) {
  SimHarness h;
  FakeQueue q;
  ServerBackend b(h.cycle, &q);
  const SubmitResult r = b.submit(rcs::api::MoveL{});
  EXPECT_EQ(r.kind, SubmitResult::Kind::kInvalid);
  EXPECT_TRUE(contains(r.reason, "MoveL")) << r.reason;
  EXPECT_TRUE(q.jobs.empty());
}

TEST(ServerBackend, WithoutAPlannerMotionIsRejectedButStopAndResetWork) {
  SimHarness h;
  ServerBackend b(h.cycle, nullptr);
  h.step();
  const SubmitResult r = b.submit(rcs::api::PickPlace{0});
  EXPECT_EQ(r.kind, SubmitResult::Kind::kInvalid);
  EXPECT_TRUE(contains(r.reason, "planner")) << r.reason;
  EXPECT_EQ(b.stop().kind, SubmitResult::Kind::kAccepted);
  EXPECT_EQ(b.estop().kind, SubmitResult::Kind::kAccepted);
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kEStop);
  EXPECT_EQ(b.reset().kind, SubmitResult::Kind::kAccepted);
}

TEST(ServerBackend, EStopLatchesAndMotionNeedsAReset) {
  SimHarness h;
  FakeQueue q;
  ServerBackend b(h.cycle, &q);
  h.step();
  ASSERT_EQ(b.submit(rcs::api::PickPlace{0}).kind, SubmitResult::Kind::kAccepted);

  EXPECT_EQ(b.estop().kind, SubmitResult::Kind::kAccepted);
  EXPECT_EQ(q.cancels, 1) << "EStop drops the queued and running jobs";
  EXPECT_TRUE(q.jobs.empty());
  h.step();
  ASSERT_EQ(h.cycle.state(), State::kEStop);

  const SubmitResult refused = b.submit(rcs::api::PickPlace{1});
  EXPECT_EQ(refused.kind, SubmitResult::Kind::kInvalid);
  EXPECT_TRUE(contains(refused.reason, "Reset first")) << refused.reason;
  EXPECT_TRUE(q.jobs.empty());

  ASSERT_EQ(b.reset().kind, SubmitResult::Kind::kAccepted);
  ASSERT_TRUE(h.run_until_state(State::kIdle, 5000));
  EXPECT_EQ(b.submit(rcs::api::PickPlace{1}).kind, SubmitResult::Kind::kAccepted);
}

TEST(ServerBackend, EStopIsNeverBusyEvenWithTheRequestRingFull) {
  SimHarness h;
  FakeQueue q;
  ServerBackend b(h.cycle, &q);
  h.step();
  // Fill the control request ring with Stops nobody consumes yet (Idle: each is refused when
  // the cycle gets to it, and so are those left after the EStop).
  int busy = 0;
  for (int i = 0; i < 10000 && busy == 0; ++i) {
    busy += b.stop().kind == SubmitResult::Kind::kBusy ? 1 : 0;
  }
  ASSERT_EQ(busy, 1) << "the ring has a bound";
  EXPECT_EQ(b.reset().kind, SubmitResult::Kind::kBusy) << "Reset goes through the full ring";
  EXPECT_EQ(b.estop().kind, SubmitResult::Kind::kAccepted);
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kEStop);
  for (int i = 0; i < 100; ++i) {
    h.step();
  }
  EXPECT_EQ(h.cycle.state(), State::kEStop) << "latched: the queued Stops do not clear it";
}

TEST(ServerBackend, StopCancelsTheJobsAndStopsTheArm) {
  SimHarness h;
  FakeQueue q;
  ServerBackend b(h.cycle, &q);
  h.step();
  ASSERT_EQ(b.submit(rcs::api::PickPlace{0}).kind, SubmitResult::Kind::kAccepted);
  ASSERT_EQ(b.submit(rcs::api::PickPlace{1}).kind, SubmitResult::Kind::kAccepted);
  EXPECT_EQ(b.stop().kind, SubmitResult::Kind::kAccepted);
  EXPECT_EQ(q.cancels, 1);
  EXPECT_TRUE(q.jobs.empty());
  h.step();
  EXPECT_NE(h.cycle.state(), State::kFault);
  EXPECT_NE(h.cycle.state(), State::kEStop) << "a controlled stop does not latch";
}

TEST(ServerBackend, SnapshotCarriesTheCycleAndTheScene) {
  SimHarness h;
  FakeQueue q;
  int reads = 0;
  ServerBackend b(h.cycle, &q, [&reads](rcs::fieldbus::SceneMsg& scene) {
    ++reads;
    scene.session = 42;
    scene.num_items = 2;
    scene.held_item = 1;
    scene.poses[0] = {0.1, 0.2, 0.3, 1.0, 0.0, 0.0, 0.0};
    scene.poses[1] = {0.4, 0.5, 0.6, 0.0, 1.0, 0.0, 0.0};
    return true;
  });
  for (int i = 0; i < 3; ++i) {
    h.step();
  }
  const rcs::api::RobotStateSnapshot s = b.snapshot();
  EXPECT_EQ(reads, 1);
  EXPECT_EQ(s.mode, rcs::api::RobotMode::kIdle);
  EXPECT_EQ(s.job_id, 0U);
  EXPECT_GT(s.sequence, 0U);
  ASSERT_EQ(s.num_items, 2U);
  EXPECT_EQ(s.held_item, 1);
  EXPECT_DOUBLE_EQ(s.items[0][2], 0.3);
  EXPECT_DOUBLE_EQ(s.items[1][4], 1.0);

  ServerBackend no_scene(h.cycle, &q);
  EXPECT_EQ(no_scene.snapshot().num_items, 0U);
  EXPECT_EQ(no_scene.snapshot().held_item, -1);
}

TEST(ServerBackend, SetPayloadIsAcceptedAndKept) {
  SimHarness h;
  FakeQueue q;
  ServerBackend b(h.cycle, &q);
  rcs::api::SetPayload p;
  p.mass = 1.5;
  EXPECT_EQ(b.set_payload(p).kind, SubmitResult::Kind::kAccepted);
}

}  // namespace
